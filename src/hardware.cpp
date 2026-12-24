#include "rclcpp/rclcpp.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fmt/format.h>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#ifdef ZEBRA_ZERO_BUILD_REAL_HARDWARE
#include "real-hardware.h"
#endif
#include "mock-hardware.h"
#include "hardware.h"
#include "servo.h"

namespace zebra_zero
{
int velocity_list[] = {
  100000,
  100000,
  100000,
  100000,
  200000,
  100000,
};

int acceleration_list[] = {
  10000,
  10000,
  10000,
  10000,
  20000,
  10000,
};

RobotSystem::~RobotSystem()
{
  cleanup_bus();
}

CallbackReturn RobotSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  if (info_.joints.size() != 6) {
    RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"), "Expected exactly six joints");
    return CallbackReturn::ERROR;
  }
  // TODO: This is hacky, find a better way to get this information in from a launch file
  const char * mock = std::getenv("MOCK_ZEBRA_ZERO");
  if (mock && strcmp(mock, "true") == 0) {
    zebra_zero::HardwareAbstractionLayer::set_instance(
      new zebra_zero::MockHardwareAbstractionLayer());
  } else {
#ifdef ZEBRA_ZERO_BUILD_REAL_HARDWARE
    zebra_zero::HardwareAbstractionLayer::set_instance(
      new zebra_zero::RealHardwareAbstractionLayer());
#else
    RCLCPP_ERROR(
      rclcpp::get_logger("ZebraZeroHardware"),
      "Serial hardware support is disabled. Use mock_components or set "
      "MOCK_ZEBRA_ZERO=true, or rebuild with ZEBRA_ZERO_BUILD_REAL_HARDWARE=ON");
    return CallbackReturn::ERROR;
#endif
  }
  modules_ = 0;
  position_active_ = false;
  velocity_active_ = false;
  effort_active_ = false;

  home_position_.assign(6, 0);
  home_position_[1] = M_PI / 2;
  home_position_[2] = -M_PI / 2;
  home_position_[4] = -M_PI / 2;

  minimum_values_.assign(6, 0);
  maximum_values_.assign(6, 0);
  torque_models_.assign(6, TorqueModel{});
  encoder_velocity_.clear();
  for (size_t i = 0; i < 3; ++i) {
    torque_models_[i].encoder_counts_per_revolution = 8000.0;
  }
  for (size_t i = 0; i < 2; ++i) {
    torque_models_[i].torque_constant = 0.0654;
    torque_models_[i].back_emf_constant = 0.0654;
    torque_models_[i].resistance = 1.38;
    torque_models_[i].continuous_torque = 14.0 * 0.00706155183333;
  }

  const auto parse_limit = [](const std::string & text, double & value) {
      char * end = nullptr;
      errno = 0;
      value = std::strtod(text.c_str(), &end);
      return end != text.c_str() && end == text.c_str() + text.size() &&
             errno != ERANGE && std::isfinite(value);
    };

  int joint_ix = 0;
  for (const auto & joint : info_.joints) {
    auto & model = torque_models_[joint_ix];
    for (const auto & parameter : {
        std::pair<const char *, double *>{"motor_torque_constant", &model.torque_constant},
        {"motor_back_emf_constant", &model.back_emf_constant},
        {"motor_resistance", &model.resistance},
        {"motor_continuous_torque", &model.continuous_torque},
        {"motor_encoder_counts_per_revolution", &model.encoder_counts_per_revolution}})
    {
      const auto configured = joint.parameters.find(parameter.first);
      if (configured != joint.parameters.end() &&
        (!parse_limit(configured->second, *parameter.second) || *parameter.second <= 0.0))
      {
        RCLCPP_ERROR(
          rclcpp::get_logger("ZebraZeroHardware"), "Joint %s has invalid %s",
          joint.name.c_str(), parameter.first);
        return CallbackReturn::ERROR;
      }
    }
    for (const auto * name : {"position", "velocity"}) {
      const auto has_interface = [name](const auto & interface) {return interface.name == name;};
      if (std::none_of(
          joint.state_interfaces.begin(), joint.state_interfaces.end(),
          has_interface))
      {
        RCLCPP_ERROR(
          rclcpp::get_logger("ZebraZeroHardware"),
          "Joint %s is missing state interface %s", joint.name.c_str(), name);
        return CallbackReturn::ERROR;
      }
    }
    for (const auto * name : {"position", "velocity", "effort"}) {
      const auto has_interface = [name](const auto & interface) {return interface.name == name;};
      if (std::none_of(
          joint.command_interfaces.begin(), joint.command_interfaces.end(),
          has_interface))
      {
        RCLCPP_ERROR(
          rclcpp::get_logger("ZebraZeroHardware"),
          "Joint %s is missing command interface %s", joint.name.c_str(), name);
        return CallbackReturn::ERROR;
      }
    }
    for (const auto & interface : joint.command_interfaces) {
      if (interface.name == "position") {
        double min, max;
        if (!parse_limit(interface.min, min) || !parse_limit(interface.max, max) || min > max) {
          RCLCPP_ERROR(
            rclcpp::get_logger("ZebraZeroHardware"),
            "Joint %s has missing or invalid position limits", joint.name.c_str());
          return CallbackReturn::ERROR;
        }
        minimum_values_[joint_ix] = min;
        maximum_values_[joint_ix] = max;
      }
    }
    joint_ix++;
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotSystem::on_configure(const rclcpp_lifecycle::State & previous_state)
{
  const auto result = hardware_interface::SystemInterface::on_configure(previous_state);
  if (result != CallbackReturn::SUCCESS) {
    return result;
  }
  if (nmc != nullptr) {
    RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"), "NMC bus is already configured");
    return CallbackReturn::ERROR;
  }

  const auto serial_device = info_.hardware_parameters.find("serial_device");
  const std::string device_path = serial_device == info_.hardware_parameters.end() ?
    "/dev/ttyARM" : serial_device->second;
  if (device_path.empty()) {
    RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"), "Serial device path must not be empty.");
    return CallbackReturn::ERROR;
  }
  nmc = new NmcBus(device_path.c_str(), 230400);
  modules_ = static_cast<int>(nmc->init());
  if (modules_ == 0 || modules_ > 6 ||
    nmc->modules().size() != static_cast<unsigned int>(modules_))
  {
    RCLCPP_ERROR(
      rclcpp::get_logger("ZebraZeroHardware"),
      "Failed to initialize all detected NMC modules");
    cleanup_bus();
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Found: %d modules", modules_);
  encoder_velocity_.clear();
  RCLCPP_WARN(
    rclcpp::get_logger("ZebraZeroHardware"),
    "Effort uses an open-loop 24 V motor model, not torque control. "
    "GM14603 electrical defaults are provisional; verify motor and encoder parameters.");

  for (int i = 0; i < modules_; i++) {
    Servo * servo = (Servo *)nmc->module(i);
    if (!servo->zero()) {
      RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"), "Failed to zero module %d", i);
      cleanup_bus();
      return CallbackReturn::ERROR;
    }
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotSystem::on_activate(const rclcpp_lifecycle::State & previous_state)
{
  if (hardware_interface::SystemInterface::on_activate(previous_state) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotSystem::on_deactivate(const rclcpp_lifecycle::State & previous_state)
{
  const auto result = hardware_interface::SystemInterface::on_deactivate(previous_state);
  if (result != CallbackReturn::SUCCESS) {
    return result;
  }
  RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Deactivating!");

  position_active_ = false;
  velocity_active_ = false;
  effort_active_ = false;
  stop_required_ = nmc != nullptr && !stop_servos();
  return stop_required_ ? CallbackReturn::ERROR : result;
}

bool RobotSystem::stop_servos(bool deactivate)
{
  if (nmc == nullptr) {
    RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"), "Cannot stop: NMC bus is not configured");
    return false;
  }
  bool stopped = true;
  for (auto * module : nmc->modules()) {
    if (module->type() == ModuleType::SERVO) {
      auto * servo = static_cast<Servo *>(module);
      const bool module_stopped = deactivate ?
        servo->deactivate() : servo->stop(false);
      if (!module_stopped) {
        stopped = false;
        RCLCPP_ERROR(
          rclcpp::get_logger("ZebraZeroHardware"),
          "Failed to stop%s module %d", deactivate ? " and deactivate" : "", module->index());
      }
    }
  }
  return stopped;
}

void RobotSystem::cleanup_bus()
{
  if (nmc == nullptr) {
    return;
  }
  delete nmc;
  nmc = nullptr;
  modules_ = 0;
  encoder_velocity_.clear();
  position_active_ = false;
  velocity_active_ = false;
  effort_active_ = false;
  stop_required_ = false;
}

CallbackReturn RobotSystem::on_cleanup(const rclcpp_lifecycle::State & previous_state)
{
  const auto result = hardware_interface::SystemInterface::on_cleanup(previous_state);
  cleanup_bus();
  return result;
}

return_type RobotSystem::read(
  __attribute__((unused)) const rclcpp::Time & time,
  __attribute__((unused)) const rclcpp::Duration & period)
{
  // TODO: move this into the constructor
  std::vector<int> encoders;
  std::vector<int> encoder_velocity;
  std::vector<double> zeros;
  encoders.assign(6, 0);
  encoder_velocity.assign(6, 0);
  zeros.assign(6, 0);

  for (int i = 0; i < modules_; i++) {
    int pos, vel;
    Servo * servo = (Servo *)nmc->module(i);
    servo->read(&pos, &vel);
    encoders[i] = pos;
    encoder_velocity[i] = vel;
  }
  RCLCPP_DEBUG(
    rclcpp::get_logger("ZebraZeroHardware"), "encoders: %d %d %d", encoders[3],
    encoders[4], encoders[5]);

  std::vector<double> position(6), velocity(6);
  RobotSystem::encoders_to_angles(encoders, position, home_position_);
  RobotSystem::encoders_to_angles(encoder_velocity, velocity, zeros);
  encoder_velocity_.assign(encoder_velocity.begin(), encoder_velocity.end());
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    set_state(info_.joints[i].name + "/position", position[i]);
    set_state(info_.joints[i].name + "/velocity", velocity[i]);
  }

  return return_type::OK;
}

return_type RobotSystem::write(
  __attribute__((unused)) const rclcpp::Time & time,
  __attribute__((unused)) const rclcpp::Duration & period)
{
  if (nmc == nullptr) {
    RCLCPP_ERROR(
      rclcpp::get_logger("ZebraZeroHardware"),
      "Cannot write commands: NMC bus is not configured");
    return return_type::ERROR;
  }

  std::vector<double> position(6);
  for (size_t i = 0; i < info_.joints.size(); i++) {
    position[i] = get_state(info_.joints[i].name + "/position");
    if (!std::isfinite(position[i]) ||
      position[i] < minimum_values_[i] || position[i] > maximum_values_[i])
    {
      RCLCPP_ERROR_STREAM(
        rclcpp::get_logger("ZebraZeroHardware"),
        "Hardware beyond limits: " << (i + 1) << " ( " << position[i] << ")");
      position_active_ = velocity_active_ = effort_active_ = false;
      stop_required_ = !stop_servos(true);
      return return_type::ERROR;
    }
  }

  const char * mode =
    position_active_ ? "position" : velocity_active_ ? "velocity" : effort_active_ ? "effort" :
    nullptr;
  bool moving = false;
  //  for (auto module : nmc->modules()) {
  //    moving = static_cast<Servo *>(module)->moving() || moving;
  //  }
  if (stop_required_) {
    stop_required_ = !stop_servos();
    return return_type::OK;
  }
  if (moving || mode == nullptr) {
    for (auto module : nmc->modules()) {
      static_cast<Servo *>(module)->noop();
    }
    return return_type::OK;
  }

  std::vector<double> command(6);
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    command[i] = get_command(info_.joints[i].name + "/" + mode);
    if (position_active_ && (!std::isfinite(command[i]) ||
      command[i] < minimum_values_[i] || command[i] > maximum_values_[i]))
    {
      RCLCPP_ERROR_STREAM(
        rclcpp::get_logger("ZebraZeroHardware"),
        "Position command beyond limits: " << info_.joints[i].name << " (" << command[i] << ")");
      position_active_ = velocity_active_ = effort_active_ = false;
      stop_required_ = !stop_servos(true);
      return return_type::ERROR;
    }
  }
  bool success;
  if (position_active_) {
    success = move_direct(command);
  } else if (velocity_active_) {
    success = move_velocity(command);
  } else {
    success = move_effort(command);
  }
  if (!success) {
    position_active_ = velocity_active_ = effort_active_ = false;
    stop_required_ = !stop_servos();
    return return_type::ERROR;
  }

  return return_type::OK;
}

hardware_interface::CallbackReturn RobotSystem::on_shutdown(
  const rclcpp_lifecycle::State & previous_state)
{
  RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Shutting down Zebra Zero");
  const auto result = hardware_interface::SystemInterface::on_shutdown(previous_state);
  if (result != CallbackReturn::SUCCESS) {
    return result;
  }
  cleanup_bus();
  return result;
}

void RobotSystem::encoders_to_angles(
  const std::vector<int> & encoders,
  std::vector<double> & angles, const std::vector<double> & home)
{
  for (int i = 0; i < 3; i++) {
    angles[i] = (encoders[i] / 30557.75) + home[i];
  }
  double ec3 = encoders[3];       // * 17.33 / 24.0;
  double ec4 = encoders[4];       // * 17.33 / 24.0;
  double ec5 = encoders[5];       // * 17.33 / 24.0;

  angles[3] = ec3 / 11034.53 - encoders[2] / 20371.83 + home[3];
  angles[4] = ec5 / 22069.06 + ec4 / 44138.12 + encoders[2] / 27162.44 + home[4];
  angles[5] = ec5 / 11034.53 - ec4 / 22069.06 + ec3 / 11034.53 - encoders[2] / 40743.68 + home[5];

  // invert angles[0] because the motor is upside down
  angles[0] = -angles[0];
}

void RobotSystem::angles_to_encoders(
  const std::vector<double> & angles,
  std::vector<int> & encoders, const std::vector<double> & home)
{
  for (int i = 0; i < 3; i++) {
    encoders[i] = (angles[i] - home[i]) * 30557.75;
  }

  double temp3 = 16551.79 * (angles[2] - home[2]);
  double temp4 = 11034.53 * (angles[3] - home[3]);

  encoders[3] = temp3 + temp4;
  encoders[4] = -temp3 + temp4 + 22069.06 * (angles[4] - home[4]) - 11034.53 *
    (angles[5] - home[5]);
  encoders[5] = -temp3 + 11034.53 * (angles[4] - home[4]) + 5517.265 *
    (home[3] - angles[3] + angles[5] - home[5]);

  // invert encoders[0] because the motor is upside down
  encoders[0] = -encoders[0];
}

bool RobotSystem::move_effort(const std::vector<double> & command)
{
  RCLCPP_DEBUG(
    rclcpp::get_logger("ZebraZeroHardware"),
    "Setting joint effort to %g %g %g %g %g %g",
    command[0], command[1], command[2], command[3], command[4], command[5]);

  if (encoder_velocity_.size() != 6 ||
    std::any_of(command.begin(), command.end(), [](double value) {return !std::isfinite(value);}))
  {
    RCLCPP_ERROR(
      rclcpp::get_logger("ZebraZeroHardware"),
      "Effort requires finite N m commands and an encoder velocity read");
    return false;
  }

  std::vector<int> pwm(6);
  const std::vector<double> zeros(6, 0.0);
  for (int i = 0; i < modules_; ++i) {
    std::vector<int> basis(6, 0);
    basis[i] = 1;
    std::vector<double> joint_per_count(6);
    encoders_to_angles(basis, joint_per_count, zeros);
    double torque_per_count = 0.0;
    for (size_t j = 0; j < command.size(); ++j) {
      torque_per_count += joint_per_count[j] * command[j];
    }
    // Virtual work: motor torque = transpose(d joint / d motor) * joint torque.
    const auto & model = torque_models_[i];
    const double motor_torque = torque_per_count *
      model.encoder_counts_per_revolution / (2.0 * M_PI);
    bool limited = false;
    if (!model.to_pwm(motor_torque, encoder_velocity_[i], pwm[i], limited)) {
      RCLCPP_ERROR(
        rclcpp::get_logger("ZebraZeroHardware"), "Invalid torque model result for motor %d", i + 1);
      return false;
    }
    if (limited) {
      static rclcpp::Clock warning_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(
        rclcpp::get_logger("ZebraZeroHardware"), warning_clock, 5000,
        "Motor %d effort estimate limited by continuous motor torque or 24 V supply", i + 1);
    }
  }
  for (int i = 0; i < modules_; ++i) {
    auto * servo = static_cast<Servo *>(nmc->modules()[i]);
    if (!servo->pwm(pwm[i])) {
      RCLCPP_ERROR(
        rclcpp::get_logger("ZebraZeroHardware"), "Failed to send torque-derived PWM for module %d",
        servo->index());
      return false;
    }
  }
  return true;
}

bool RobotSystem::move_velocity(const std::vector<double> & command)
{
  std::vector<int> encoder;
  encoder.assign(6, 0);

  std::vector<double> zeros;
  zeros.assign(6, 0);

  RCLCPP_DEBUG(
    rclcpp::get_logger("ZebraZeroHardware"),
    "Setting joint velocity to %g %g %g %g %g %g",
    command[0], command[1], command[2], command[3], command[4], command[5]);

  RobotSystem::angles_to_encoders(command, encoder, zeros);
  RCLCPP_DEBUG(
    rclcpp::get_logger("ZebraZeroHardware"),
    "Setting encoder velocity to %d %d %d %d %d %d", encoder[0], encoder[1], encoder[2], encoder[3],
    encoder[4], encoder[5]);

  for (int i = 0; i < modules_; i++) {
    auto * servo = (Servo *)nmc->module(i);
    if (!servo->velocity(encoder[i], encoder[i])) {
      RCLCPP_ERROR(
        rclcpp::get_logger("ZebraZeroHardware"), "Failed to set velocity for module %d",
        servo->index());
      return false;
    }
  }
  return true;
}

bool RobotSystem::move_direct(const std::vector<double> & command)
{
  std::vector<int> encoder;
  encoder.assign(6, 0);

  RobotSystem::angles_to_encoders(command, encoder, home_position_);

  for (int i = 0; i < modules_; i++) {
    auto * servo = (Servo *)nmc->module(i);
    if (!servo->write(encoder[i], velocity_list[i], acceleration_list[i])) {
      RCLCPP_ERROR(
        rclcpp::get_logger("ZebraZeroHardware"), "Failed to set position for module %d",
        servo->index());
      return false;
    }
  }
  return true;
}

void RobotSystem::move_path(
  int point_count, const std::vector<double> & command,
  const std::vector<double> & position)
{
  if (nmc->moving()) {
    RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Already moving.");
    return;
  }
  std::vector<int> encoder;
  encoder.assign(6, 0);

  std::vector<double> point;
  point.assign(6, 0);

  std::vector<long> paths[6];

  nmc->initPath();
  for (int joint = 0; joint < modules_; joint++) {
    paths[joint].assign(point_count, 0);
  }

  for (int p = 0; p < point_count; p++) {
    for (int joint = 0; joint < modules_; joint++) {
      double delta = command[joint] - position[joint];
      point[joint] = position[joint] + (delta * (p + 1)) / point_count;
    }
    RobotSystem::angles_to_encoders(point, encoder, home_position_);
    for (int joint = 0; joint < modules_; joint++) {
      paths[joint][p] = encoder[joint];
    }
  }

  for (int joint = 0; joint < modules_; joint++) {
    ((Servo *)nmc->module(joint))->setPath(paths[joint]);
  }
  nmc->startPath();
}

hardware_interface::return_type RobotSystem::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  start_mode_.clear();
  stop_mode_.clear();
  auto validate_interfaces = [this](
    const std::vector<std::string> & interfaces, const char * action, std::string & mode)
    {
      std::unordered_set<std::string> joints;
      for (const auto & interface : interfaces) {
        const auto slash = interface.find('/');
        const auto joint_name = interface.substr(0, slash);
        const auto type = slash == std::string::npos ? "" : interface.substr(slash + 1);
        const auto joint = std::find_if(
          info_.joints.begin(), info_.joints.end(),
          [&joint_name](const auto & candidate) {return candidate.name == joint_name;});
        if (joint == info_.joints.end()) {
          RCLCPP_ERROR(
            rclcpp::get_logger("ZebraZeroHardware"),
            "Unknown joint '%s' in command interface to %s: %s",
            joint_name.c_str(), action, interface.c_str());
          return false;
        }
        if (type != "position" && type != "velocity" && type != "effort") {
          RCLCPP_ERROR(
            rclcpp::get_logger("ZebraZeroHardware"),
            "Unsupported command mode '%s' for joint '%s' to %s",
            type.c_str(), joint_name.c_str(), action);
          return false;
        }
        if (!mode.empty() && type != mode) {
          RCLCPP_ERROR(
            rclcpp::get_logger("ZebraZeroHardware"),
            "Conflicting command mode '%s' for joint '%s' to %s; expected '%s'",
            type.c_str(), joint_name.c_str(), action, mode.c_str());
          return false;
        }
        if (!joints.insert(joint_name).second) {
          RCLCPP_ERROR(
            rclcpp::get_logger("ZebraZeroHardware"),
            "Duplicate command interface for joint '%s' to %s", joint_name.c_str(), action);
          return false;
        }
        if (mode.empty()) {
          mode = type;
        }
      }
      if (!interfaces.empty() && joints.size() != info_.joints.size()) {
        RCLCPP_ERROR(
          rclcpp::get_logger("ZebraZeroHardware"),
          "Expected interfaces for all %zu joints to %s, got %zu",
          info_.joints.size(), action, joints.size());
        return false;
      }
      return true;
    };

  std::string start_mode;
  std::string stop_mode;
  if (!validate_interfaces(start_interfaces, "start", start_mode) ||
    !validate_interfaces(stop_interfaces, "stop", stop_mode))
  {
    return hardware_interface::return_type::ERROR;
  }
  start_mode_ = start_mode;
  stop_mode_ = stop_mode;
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RobotSystem::perform_command_mode_switch(
  __attribute__((unused)) const std::vector<std::string> & start_interfaces,
  __attribute__((unused)) const std::vector<std::string> & stop_interfaces)
{
  const auto start_mode = start_mode_;
  const auto stop_mode = stop_mode_;
  start_mode_.clear();
  stop_mode_.clear();

  const bool changing_active_mode =
    (!start_mode.empty() &&
    ((position_active_ && start_mode != "position") ||
    (velocity_active_ && start_mode != "velocity") ||
    (effort_active_ && start_mode != "effort")));
  if (!stop_mode.empty() || changing_active_mode) {
    position_active_ = velocity_active_ = effort_active_ = false;
    stop_required_ = true;
    if (!stop_mode.empty()) {
      RCLCPP_INFO(
        rclcpp::get_logger("ZebraZeroHardware"), "%s mode deactivated.", stop_mode.c_str());
    }
  }

  if (start_mode == "position") {
    for (const auto & joint : info_.joints) {
      const auto name = joint.name + "/position";
      set_command(name, get_state(name));
    }
    position_active_ = true;
    effort_active_ = velocity_active_ = false;
    RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Position mode activated.");
  } else if (start_mode == "velocity") {
    for (const auto & joint : info_.joints) {
      set_command(joint.name + "/velocity", 0.0);
    }
    velocity_active_ = true;
    effort_active_ = position_active_ = false;
    RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Velocity mode activated.");
  } else if (start_mode == "effort") {
    for (const auto & joint : info_.joints) {
      set_command(joint.name + "/effort", 0.0);
    }
    effort_active_ = true;
    position_active_ = velocity_active_ = false;
    RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Effort mode activated.");
  }
  return hardware_interface::return_type::OK;
}
}

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(zebra_zero::RobotSystem, hardware_interface::SystemInterface)
