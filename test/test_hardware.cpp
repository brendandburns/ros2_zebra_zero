#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "constants.h"
#include "hardware.h"
#include "mock-hardware.h"
#include "servo.h"
#include "stepper.h"

namespace
{
class FailingTrajectoryHal : public zebra_zero::MockHardwareAbstractionLayer
{
public:
  uint8_t failing_address = 0;
  std::vector<uint8_t> trajectory_addresses;
  std::vector<int> signed_pwm;
  std::vector<int> encoder_velocity = std::vector<int>(6, 0);

  void GetPosAndVel(uint8_t addr, int * pos, int * vel) override
  {
    MockHardwareAbstractionLayer::GetPosAndVel(addr, pos, vel);
    *vel = encoder_velocity[addr - 1];
  }

  bool LoadTraj(
    uint8_t addr, uint8_t flags, int32_t position, uint32_t velocity,
    uint32_t acceleration, uint8_t pwm) override
  {
    trajectory_addresses.push_back(addr);
    signed_pwm.push_back(flags & REVERSE ? -static_cast<int>(pwm) : pwm);
    if (addr == failing_address) {
      return false;
    }
    return MockHardwareAbstractionLayer::LoadTraj(
      addr, flags, position, velocity, acceleration, pwm);
  }
};

hardware_interface::HardwareComponentInterfaceParams make_params()
{
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info.name = "zebra_zero_hardware";
  params.hardware_info.type = "system";
  for (int i = 0; i < 6; ++i) {
    hardware_interface::ComponentInfo joint;
    joint.name = "joint" + std::to_string(i);
    joint.type = "joint";
    for (const auto * name : {"position", "velocity"}) {
      hardware_interface::InterfaceInfo interface{};
      interface.name = name;
      interface.initial_value = "0.0";
      joint.state_interfaces.push_back(interface);
    }
    for (const auto * name : {"position", "velocity", "effort"}) {
      hardware_interface::InterfaceInfo interface{};
      interface.name = name;
      interface.min = "-3.14";
      interface.max = "3.14";
      joint.command_interfaces.push_back(interface);
    }
    params.hardware_info.joints.push_back(joint);
  }
  return params;
}

std::vector<std::string> interfaces(const std::string & mode)
{
  std::vector<std::string> names;
  for (int i = 0; i < 6; ++i) {
    names.push_back("joint" + std::to_string(i) + "/" + mode);
  }
  return names;
}

TEST(RobotSystem, RejectsInvalidMotorParameters)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  for (const auto * parameter : {
      "motor_torque_constant", "motor_back_emf_constant", "motor_resistance",
      "motor_continuous_torque", "motor_encoder_counts_per_revolution"})
  {
    for (const auto * value : {"0", "-1", "nan", "inf", "bad", "2tail"}) {
      SCOPED_TRACE(parameter);
      SCOPED_TRACE(value);
      auto params = make_params();
      params.hardware_info.joints[5].parameters[parameter] = value;
      zebra_zero::RobotSystem robot;
      EXPECT_EQ(robot.on_init(params), zebra_zero::CallbackReturn::ERROR);
    }
  }
  unsetenv("MOCK_ZEBRA_ZERO");
}

TEST(RobotSystem, EffortConvertsJointTorqueThroughCouplingAndUsesRawMotorSpeed)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  zebra_zero::RobotSystem robot;
  const auto result = robot.on_init(make_params());
  unsetenv("MOCK_ZEBRA_ZERO");
  ASSERT_EQ(result, zebra_zero::CallbackReturn::SUCCESS);
  auto * hal = new FailingTrajectoryHal();
  zebra_zero::HardwareAbstractionLayer::set_instance(hal);
  robot.on_export_state_interfaces();
  robot.on_export_command_interfaces();
  ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
  const rclcpp::Time time(0);
  const auto period = rclcpp::Duration::from_seconds(0.02);
  ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);
  ASSERT_EQ(robot.prepare_command_mode_switch(interfaces("effort"), {}),
    hardware_interface::return_type::OK);
  ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
  robot.set_command("joint0/effort", 0.5);
  robot.set_command("joint3/effort", 0.5);
  ASSERT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
  EXPECT_EQ(hal->signed_pwm, (std::vector<int>{-5, 0, -27, 25, 0, 0}));

  hal->signed_pwm.clear();
  robot.set_command("joint0/effort", 0.0);
  robot.set_command("joint3/effort", 0.0);
  robot.set_command("joint4/effort", 0.2);
  robot.set_command("joint5/effort", 0.2);
  ASSERT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
  EXPECT_EQ(hal->signed_pwm, (std::vector<int>{0, 0, 3, 10, -2, 15}));

  hal->signed_pwm.clear();
  robot.set_command("joint4/effort", 0.0);
  robot.set_command("joint5/effort", 0.0);
  hal->encoder_velocity[3] = 63662;
  ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);
  ASSERT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
  EXPECT_EQ(hal->signed_pwm, (std::vector<int>{0, 0, 0, 39, 0, 0}));
}

TEST(RobotSystem, EffortRequiresEncoderRead)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  zebra_zero::RobotSystem robot;
  const auto result = robot.on_init(make_params());
  unsetenv("MOCK_ZEBRA_ZERO");
  ASSERT_EQ(result, zebra_zero::CallbackReturn::SUCCESS);
  auto * hal = new FailingTrajectoryHal();
  zebra_zero::HardwareAbstractionLayer::set_instance(hal);
  robot.on_export_state_interfaces();
  robot.on_export_command_interfaces();
  ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
  ASSERT_EQ(robot.prepare_command_mode_switch(interfaces("effort"), {}),
    hardware_interface::return_type::OK);
  ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
  EXPECT_EQ(robot.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.02)),
    hardware_interface::return_type::ERROR);
  EXPECT_TRUE(hal->signed_pwm.empty());
}

TEST(RobotSystem, InvalidEffortStopsBeforeSendingAnyPwm)
{
  for (const double invalid : {
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()})
  {
    ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
    zebra_zero::RobotSystem robot;
    const auto result = robot.on_init(make_params());
    unsetenv("MOCK_ZEBRA_ZERO");
    ASSERT_EQ(result, zebra_zero::CallbackReturn::SUCCESS);
    auto * hal = new FailingTrajectoryHal();
    zebra_zero::HardwareAbstractionLayer::set_instance(hal);
    robot.on_export_state_interfaces();
    robot.on_export_command_interfaces();
    ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
    const rclcpp::Time time(0);
    const auto period = rclcpp::Duration::from_seconds(0.02);
    ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);
    ASSERT_EQ(robot.prepare_command_mode_switch(interfaces("effort"), {}),
      hardware_interface::return_type::OK);
    ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
    robot.set_command("joint5/effort", invalid);
    EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::ERROR);
    EXPECT_TRUE(hal->signed_pwm.empty());
    for (uint8_t addr = 1; addr <= 6; ++addr) {
      EXPECT_EQ(hal->StopCount(addr), 3u);
    }
  }
}

TEST(Servo, RejectsOutOfRangePwm)
{
  auto * hal = new FailingTrajectoryHal();
  zebra_zero::HardwareAbstractionLayer::set_instance(hal);
  Servo servo(1);
  EXPECT_FALSE(servo.pwm(256));
  EXPECT_FALSE(servo.pwm(-256));
  EXPECT_FALSE(servo.pwm(std::numeric_limits<int>::min()));
  EXPECT_TRUE(hal->signed_pwm.empty());
  EXPECT_TRUE(servo.pwm(255));
  EXPECT_TRUE(servo.pwm(-255));
  EXPECT_EQ(hal->signed_pwm, (std::vector<int>{255, -255}));
}

TEST(Module, DeactivateReturnsStatus)
{
  zebra_zero::HardwareAbstractionLayer::set_instance(
    new zebra_zero::MockHardwareAbstractionLayer());
  auto hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
    zebra_zero::HardwareAbstractionLayer::instance());
  ASSERT_NE(hal, nullptr);
  char path[] = "/dev/mock";
  ASSERT_EQ(hal->Init(path, 230400), 6);

  Servo servo(1);
  Module & module = servo;
  const auto stops = hal->StopCount(1);
  EXPECT_TRUE(module.deactivate());
  EXPECT_EQ(hal->StopCount(1), stops + 2);
  EXPECT_EQ(hal->StopFlags(1), MOTOR_OFF);

  Servo failing_servo(2);
  Module & failing_module = failing_servo;
  hal->SetFailingStop(2);
  const auto failed_stops = hal->StopCount(2);
  EXPECT_FALSE(failing_module.deactivate());
  EXPECT_EQ(hal->StopCount(2), failed_stops + 2);
  EXPECT_EQ(hal->StopFlags(2), MOTOR_OFF);
  hal->SetFailingStop(0);

  Stepper stepper(3);
  Module & stepper_module = stepper;
  EXPECT_TRUE(stepper_module.deactivate());
  hal->Shutdown();
}

TEST(RobotSystem, RejectsInvalidJointInterfaces)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  auto params = make_params();
  params.hardware_info.joints[0].state_interfaces.pop_back();
  zebra_zero::RobotSystem robot;
  EXPECT_EQ(robot.on_init(params), zebra_zero::CallbackReturn::ERROR);

  params = make_params();
  params.hardware_info.joints[0].command_interfaces.pop_back();
  EXPECT_EQ(robot.on_init(params), zebra_zero::CallbackReturn::ERROR);

  params = make_params();
  params.hardware_info.joints.pop_back();
  EXPECT_EQ(robot.on_init(params), zebra_zero::CallbackReturn::ERROR);
  unsetenv("MOCK_ZEBRA_ZERO");
}

TEST(RobotSystem, RejectsInvalidPositionLimits)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  for (const auto & limits : {
      std::pair<const char *, const char *>{"", "1"},
      {"-1", ""}, {"bad", "1"}, {"-1", "1tail"}, {"1e9999", "2"},
      {"-1", "1e-9999"}, {" ", "1"}, {"-1", "1 "},
      {"nan", "1"}, {"-1", "inf"}, {"2", "1"}})
  {
    SCOPED_TRACE(std::string(limits.first) + ", " + limits.second);
    auto params = make_params();
    params.hardware_info.joints[5].command_interfaces[0].min = limits.first;
    params.hardware_info.joints[5].command_interfaces[0].max = limits.second;
    zebra_zero::RobotSystem robot;
    EXPECT_EQ(robot.on_init(params), zebra_zero::CallbackReturn::ERROR);
  }
  auto params = make_params();
  params.hardware_info.joints[5].command_interfaces[0].min = std::string("-1\0junk", 7);
  zebra_zero::RobotSystem robot;
  EXPECT_EQ(robot.on_init(params), zebra_zero::CallbackReturn::ERROR);
  unsetenv("MOCK_ZEBRA_ZERO");
}

TEST(RobotSystem, AcceptsValidPositionLimits)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  auto params = make_params();
  params.hardware_info.joints[0].command_interfaces[0].min = " -1e0";
  params.hardware_info.joints[0].command_interfaces[0].max = "+1.0";
  params.hardware_info.joints[1].command_interfaces[0].min = "0";
  params.hardware_info.joints[1].command_interfaces[0].max = "0";
  zebra_zero::RobotSystem robot;
  EXPECT_EQ(robot.on_init(params), zebra_zero::CallbackReturn::SUCCESS);
  unsetenv("MOCK_ZEBRA_ZERO");
}

TEST(RobotSystem, PositionCommandsMustBeFiniteAndWithinLimits)
{
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  const auto inf = std::numeric_limits<double>::infinity();
  for (double invalid : {-3.141, 3.141, nan, inf, -inf}) {
    SCOPED_TRACE(invalid);
    ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
    zebra_zero::RobotSystem robot;
    const auto init_result = robot.on_init(make_params());
    unsetenv("MOCK_ZEBRA_ZERO");
    ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);
    robot.on_export_state_interfaces();
    robot.on_export_command_interfaces();
    ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
    auto hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
      zebra_zero::HardwareAbstractionLayer::instance());
    ASSERT_NE(hal, nullptr);
    const rclcpp::Time time(0);
    const auto period = rclcpp::Duration::from_seconds(0.01);
    ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);
    ASSERT_EQ(robot.prepare_command_mode_switch(interfaces("position"), {}),
      hardware_interface::return_type::OK);
    ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);

    for (double boundary : {-3.14, 3.14}) {
      robot.set_command("joint5/position", boundary);
      ASSERT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
    }
    const auto trajectories = hal->TrajectoryCount();
    const auto stops = hal->StopCount(1);
    robot.set_command("joint5/position", invalid);
    EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::ERROR);
    EXPECT_EQ(hal->TrajectoryCount(), trajectories);
    for (uint8_t addr = 1; addr <= 6; ++addr) {
      EXPECT_EQ(hal->StopCount(addr), stops + 2);
      EXPECT_EQ(hal->StopFlags(addr), MOTOR_OFF);
    }
    robot.set_command("joint5/position", 0.0);
    EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
    EXPECT_EQ(hal->TrajectoryCount(), trajectories);
  }
}

TEST(RobotSystem, InvalidPositionCommandRetriesFailedStopWithoutMoving)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  zebra_zero::RobotSystem robot;
  const auto init_result = robot.on_init(make_params());
  unsetenv("MOCK_ZEBRA_ZERO");
  ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);
  robot.on_export_state_interfaces();
  robot.on_export_command_interfaces();
  ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
  auto hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
    zebra_zero::HardwareAbstractionLayer::instance());
  ASSERT_NE(hal, nullptr);
  const rclcpp::Time time(0);
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);
  ASSERT_EQ(robot.prepare_command_mode_switch(interfaces("position"), {}),
    hardware_interface::return_type::OK);
  ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
  hal->SetFailingStop(3);
  robot.set_command("joint0/position", 4.0);
  EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::ERROR);
  const auto stops = hal->StopCount(1);
  robot.set_command("joint0/position", 0.0);
  EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
  EXPECT_EQ(hal->StopCount(1), stops + 1);
  EXPECT_EQ(hal->TrajectoryCount(), 0u);
  hal->SetFailingStop(0);
  EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
  EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
  EXPECT_EQ(hal->TrajectoryCount(), 0u);
}

TEST(RobotSystem, InvalidMeasuredPositionStopsInOtherModes)
{
  for (double invalid : {4.0, std::numeric_limits<double>::quiet_NaN()}) {
    SCOPED_TRACE(invalid);
    ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
    zebra_zero::RobotSystem robot;
    const auto init_result = robot.on_init(make_params());
    unsetenv("MOCK_ZEBRA_ZERO");
    ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);
    robot.on_export_state_interfaces();
    robot.on_export_command_interfaces();
    ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
    auto hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
      zebra_zero::HardwareAbstractionLayer::instance());
    ASSERT_NE(hal, nullptr);
    const rclcpp::Time time(0);
    const auto period = rclcpp::Duration::from_seconds(0.01);
    ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);
    ASSERT_EQ(robot.prepare_command_mode_switch(interfaces("velocity"), {}),
      hardware_interface::return_type::OK);
    ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
    robot.set_state("joint5/position", invalid);
    const auto stops = hal->StopCount(1);
    EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::ERROR);
    EXPECT_EQ(hal->TrajectoryCount(), 0u);
    for (uint8_t addr = 1; addr <= 6; ++addr) {
      EXPECT_EQ(hal->StopCount(addr), stops + 2);
      EXPECT_EQ(hal->StopFlags(addr), MOTOR_OFF);
    }
  }
}

TEST(RobotSystem, ValidatesCommandModeSwitchInterfaces)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  zebra_zero::RobotSystem robot;
  const auto init_result = robot.on_init(make_params());
  unsetenv("MOCK_ZEBRA_ZERO");
  ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);
  robot.on_export_state_interfaces();
  robot.on_export_command_interfaces();

  auto conflict = interfaces("position");
  const auto velocity = interfaces("velocity");
  conflict.insert(conflict.end(), velocity.begin(), velocity.end());
  auto duplicate = interfaces("position");
  duplicate.back() = duplicate.front();
  auto partial = interfaces("position");
  partial.pop_back();
  auto foreign = interfaces("position");
  foreign.back() = "other_joint/position";
  auto foreign_set = interfaces("position");
  for (auto & name : foreign_set) {
    name = "other_" + name;
  }
  auto unsupported = interfaces("position");
  unsupported.back() = "joint5/acceleration";
  auto malformed = interfaces("position");
  malformed.back() = "joint5/position/extra";
  auto missing_type = interfaces("position");
  missing_type.back() = "joint5/";
  auto missing_slash = interfaces("position");
  missing_slash.back() = "joint5";
  auto missing_joint = interfaces("position");
  missing_joint.back() = "/position";

  std::vector<std::vector<std::string>> invalid_requests = {
    conflict, duplicate, partial, foreign, foreign_set, unsupported, malformed, missing_type,
    missing_slash, missing_joint, {""}, {"position"}};
  for (const auto * first_mode : {"position", "velocity", "effort"}) {
    for (const auto * other_mode : {"position", "velocity", "effort"}) {
      if (std::string(first_mode) == other_mode) {
        continue;
      }
      for (size_t joint = 0; joint < 6; ++joint) {
        auto mixed = interfaces(first_mode);
        mixed[joint] = "joint" + std::to_string(joint) + "/" + other_mode;
        invalid_requests.push_back(mixed);
      }
    }
  }
  for (const auto & invalid : invalid_requests) {
    for (const bool invalid_start : {true, false}) {
      SCOPED_TRACE(::testing::PrintToString(invalid));
      SCOPED_TRACE(invalid_start);
      ASSERT_EQ(
        robot.prepare_command_mode_switch(interfaces("velocity"), interfaces("position")),
        hardware_interface::return_type::OK);
      EXPECT_EQ(
        robot.prepare_command_mode_switch(
          invalid_start ? invalid : interfaces("position"),
          invalid_start ? interfaces("position") : invalid),
        hardware_interface::return_type::ERROR);
      robot.set_command("joint0/velocity", 1.0);
      robot.set_command("joint0/position", 1.0);
      EXPECT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
      EXPECT_DOUBLE_EQ(robot.get_command("joint0/velocity"), 1.0);
      EXPECT_DOUBLE_EQ(robot.get_command("joint0/position"), 1.0);
    }
  }

  EXPECT_EQ(robot.prepare_command_mode_switch({}, {}), hardware_interface::return_type::OK);
  for (const auto * start_mode : {"position", "velocity", "effort"}) {
    auto reordered = interfaces(start_mode);
    std::reverse(reordered.begin(), reordered.end());
    for (const auto * stop_mode : {"position", "velocity", "effort"}) {
      EXPECT_EQ(
        robot.prepare_command_mode_switch(reordered, interfaces(stop_mode)),
        hardware_interface::return_type::OK);
    }
  }
}

TEST(RobotSystem, InvalidModeSwitchDoesNotStopActiveMode)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  zebra_zero::RobotSystem robot;
  const auto init_result = robot.on_init(make_params());
  unsetenv("MOCK_ZEBRA_ZERO");
  ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);
  robot.on_export_state_interfaces();
  robot.on_export_command_interfaces();
  ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
  auto hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
    zebra_zero::HardwareAbstractionLayer::instance());
  ASSERT_NE(hal, nullptr);
  const rclcpp::Time time(0);
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);
  ASSERT_EQ(
    robot.prepare_command_mode_switch(interfaces("velocity"), {}),
    hardware_interface::return_type::OK);
  ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);

  auto invalid = interfaces("position");
  invalid.back() = "joint5/velocity";
  for (const bool invalid_start : {true, false}) {
    ASSERT_EQ(
      robot.prepare_command_mode_switch(interfaces("position"), interfaces("velocity")),
      hardware_interface::return_type::OK);
    EXPECT_EQ(
      robot.prepare_command_mode_switch(
        invalid_start ? invalid : interfaces("position"),
        invalid_start ? interfaces("velocity") : invalid),
      hardware_interface::return_type::ERROR);
    const auto stops = hal->StopCount(1);
    const auto trajectories = hal->TrajectoryCount();
    ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
    ASSERT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
    EXPECT_EQ(hal->StopCount(1), stops);
    EXPECT_EQ(hal->TrajectoryCount(), trajectories + 6);
  }
}

TEST(RobotSystem, WriteRequiresConfiguredBus)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  zebra_zero::RobotSystem robot;
  const auto init_result = robot.on_init(make_params());
  unsetenv("MOCK_ZEBRA_ZERO");
  ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);

  EXPECT_EQ(
    robot.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    hardware_interface::return_type::ERROR);
}

TEST(RobotSystem, NoopsWithoutCommandModeAndWritesWhileMoving)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  zebra_zero::RobotSystem robot;
  const auto init_result = robot.on_init(make_params());
  unsetenv("MOCK_ZEBRA_ZERO");
  ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);
  robot.on_export_state_interfaces();
  robot.on_export_command_interfaces();
  ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);

  auto mock_hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
    zebra_zero::HardwareAbstractionLayer::instance());
  ASSERT_NE(mock_hal, nullptr);

  const rclcpp::Time time(0);
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);
  ASSERT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
  EXPECT_EQ(mock_hal->NoOpCount(), 6u);

  ASSERT_EQ(
    robot.prepare_command_mode_switch(interfaces("position"), {}),
    hardware_interface::return_type::OK);
  ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
  mock_hal->SetMoving(4, true);
  ASSERT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
  EXPECT_EQ(mock_hal->NoOpCount(), 6u);
  EXPECT_EQ(mock_hal->TrajectoryCount(), 6u);
}

TEST(Servo, PositionWriteReportsFailureAndInactiveState)
{
  auto * hal = new FailingTrajectoryHal();
  zebra_zero::HardwareAbstractionLayer::set_instance(hal);
  Servo servo(1);
  EXPECT_TRUE(servo.write(100, 200, 300));
  hal->failing_address = 1;
  EXPECT_FALSE(servo.write(100, 200, 300));
  servo.deactivate();
  EXPECT_FALSE(servo.write(100, 200, 300));
  EXPECT_EQ(hal->trajectory_addresses.size(), 2u);
}

TEST(Servo, VelocityAndPwmReportFailuresAndInactiveState)
{
  for (const auto * mode : {"velocity", "effort"}) {
    SCOPED_TRACE(mode);
    auto * hal = new FailingTrajectoryHal();
    zebra_zero::HardwareAbstractionLayer::set_instance(hal);
    Servo servo(1);
    const auto write = [&]() {
        return std::string(mode) == "velocity" ? servo.velocity(10, 10) : servo.pwm(10);
      };

    EXPECT_TRUE(write());
    hal->failing_address = 1;
    EXPECT_FALSE(write());
    hal->failing_address = 0;
    hal->SetMoving(1, true);
    hal->SetFailingStop(1);
    EXPECT_FALSE(write());
    EXPECT_EQ(hal->trajectory_addresses.size(), 2u);
    hal->SetFailingStop(0);
    EXPECT_TRUE(write());
    servo.deactivate();
    EXPECT_FALSE(write());
    EXPECT_EQ(hal->trajectory_addresses.size(), 3u);
  }
}

TEST(RobotSystem, FailedCommandStopsAllServosAndDisablesCommands)
{
  for (const auto & test : {
      std::pair<const char *, uint8_t>{"position", 1}, {"position", 3}, {"position", 6},
      {"velocity", 1}, {"velocity", 3}, {"velocity", 6},
      {"effort", 1}, {"effort", 3}, {"effort", 6}})
  {
    const auto * mode = test.first;
    const uint8_t failed_address = test.second;
    SCOPED_TRACE(mode);
    SCOPED_TRACE(static_cast<int>(failed_address));
    ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
    zebra_zero::RobotSystem robot;
    const auto init_result = robot.on_init(make_params());
    unsetenv("MOCK_ZEBRA_ZERO");
    ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);
    auto * hal = new FailingTrajectoryHal();
    zebra_zero::HardwareAbstractionLayer::set_instance(hal);
    robot.on_export_state_interfaces();
    robot.on_export_command_interfaces();
    ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);

    const rclcpp::Time time(0);
    const auto period = rclcpp::Duration::from_seconds(0.01);
    ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);
    ASSERT_EQ(robot.prepare_command_mode_switch(interfaces(mode), {}),
      hardware_interface::return_type::OK);
    ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
    hal->failing_address = failed_address;
    if (failed_address == 3) {
      hal->SetFailingStop(3);
    }

    EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::ERROR);
    ASSERT_EQ(hal->trajectory_addresses.size(), failed_address);
    for (uint8_t addr = 1; addr <= failed_address; ++addr) {
      EXPECT_EQ(hal->trajectory_addresses[addr - 1], addr);
    }
    for (uint8_t addr = 1; addr <= 6; ++addr) {
      EXPECT_EQ(hal->StopCount(addr), 3u);
      EXPECT_EQ(hal->StopFlags(addr), AMP_ENABLE | ADV_FEATURE | STOP_ABRUPT);
    }
    EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
    EXPECT_EQ(hal->trajectory_addresses.size(), failed_address);
    if (failed_address == 3) {
      for (uint8_t addr = 1; addr <= 6; ++addr) {
        EXPECT_EQ(hal->StopCount(addr), 4u);
      }
      hal->SetFailingStop(0);
      EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
    }
    EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
    EXPECT_EQ(hal->trajectory_addresses.size(), failed_address);

    hal->failing_address = 0;
    ASSERT_EQ(robot.prepare_command_mode_switch(interfaces(mode), {}),
      hardware_interface::return_type::OK);
    ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
    EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
    EXPECT_EQ(hal->trajectory_addresses.size(), failed_address + 6u);
  }
}

TEST(RobotSystem, FailedPreCommandStopBlocksVelocityAndPwm)
{
  for (const auto * mode : {"velocity", "effort"}) {
    SCOPED_TRACE(mode);
    ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
    zebra_zero::RobotSystem robot;
    const auto init_result = robot.on_init(make_params());
    unsetenv("MOCK_ZEBRA_ZERO");
    ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);
    auto * hal = new FailingTrajectoryHal();
    zebra_zero::HardwareAbstractionLayer::set_instance(hal);
    robot.on_export_state_interfaces();
    robot.on_export_command_interfaces();
    ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
    const rclcpp::Time time(0);
    const auto period = rclcpp::Duration::from_seconds(0.01);
    ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);
    ASSERT_EQ(robot.prepare_command_mode_switch(interfaces(mode), {}),
      hardware_interface::return_type::OK);
    ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
    hal->SetMoving(3, true);
    hal->SetFailingStop(3);

    EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::ERROR);
    EXPECT_EQ(hal->trajectory_addresses, (std::vector<uint8_t>{1, 2}));
    for (uint8_t addr = 1; addr <= 6; ++addr) {
      EXPECT_EQ(hal->StopCount(addr), addr == 3 ? 4u : 3u);
    }
    EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
    EXPECT_EQ(hal->trajectory_addresses.size(), 2u);
    hal->SetFailingStop(0);
    EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
    EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
    EXPECT_EQ(hal->trajectory_addresses.size(), 2u);
  }
}

TEST(RobotSystem, StoppingAnyModeStopsEveryServoAndDisablesCommands)
{
  for (const auto * mode : {"position", "velocity", "effort"}) {
    ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
    zebra_zero::RobotSystem robot;
    const auto init_result = robot.on_init(make_params());
    unsetenv("MOCK_ZEBRA_ZERO");
    ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);
    robot.on_export_state_interfaces();
    robot.on_export_command_interfaces();
    ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
    auto hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
      zebra_zero::HardwareAbstractionLayer::instance());
    ASSERT_NE(hal, nullptr);
    ASSERT_EQ(robot.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      hardware_interface::return_type::OK);
    ASSERT_EQ(robot.prepare_command_mode_switch(interfaces(mode), {}),
      hardware_interface::return_type::OK);
    ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
    robot.set_command(std::string("joint0/") + mode, 0.5);
    ASSERT_EQ(robot.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      hardware_interface::return_type::OK);
    const auto trajectories = hal->TrajectoryCount();
    for (uint8_t addr = 1; addr <= 6; ++addr) {
      hal->SetMoving(addr, true);
    }

    ASSERT_EQ(robot.prepare_command_mode_switch({}, interfaces(mode)),
      hardware_interface::return_type::OK);
    ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
    for (uint8_t addr = 1; addr <= 6; ++addr) {
      EXPECT_EQ(hal->StopCount(addr), 2u);
    }
    ASSERT_EQ(robot.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      hardware_interface::return_type::OK);
    for (uint8_t addr = 1; addr <= 6; ++addr) {
      EXPECT_EQ(hal->StopCount(addr), 3u);
      EXPECT_EQ(hal->StopFlags(addr), AMP_ENABLE | ADV_FEATURE | STOP_ABRUPT);
      EXPECT_FALSE(hal->Moving(addr));
    }
    ASSERT_EQ(robot.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      hardware_interface::return_type::OK);
    EXPECT_EQ(hal->TrajectoryCount(), trajectories);
  }
}

TEST(RobotSystem, StopsBeforeSwitchingOrRestartingModes)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  zebra_zero::RobotSystem robot;
  const auto init_result = robot.on_init(make_params());
  unsetenv("MOCK_ZEBRA_ZERO");
  ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);
  robot.on_export_state_interfaces();
  robot.on_export_command_interfaces();
  ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
  auto hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
    zebra_zero::HardwareAbstractionLayer::instance());
  ASSERT_NE(hal, nullptr);
  ASSERT_EQ(robot.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    hardware_interface::return_type::OK);
  ASSERT_EQ(robot.prepare_command_mode_switch(interfaces("velocity"), {}),
    hardware_interface::return_type::OK);
  ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);

  for (const auto & transition : {
      std::pair<const char *, const char *>{"position", "velocity"},
      {"position", "position"}, {"effort", ""}})
  {
    const auto stops = hal->StopCount(1);
    const auto stopped_interfaces = *transition.second ? interfaces(transition.second) :
      std::vector<std::string>{};
    ASSERT_EQ(robot.prepare_command_mode_switch(interfaces(transition.first), stopped_interfaces),
      hardware_interface::return_type::OK);
    ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
    for (uint8_t addr = 1; addr <= 6; ++addr) {
      EXPECT_EQ(hal->StopCount(addr), stops);
    }
    const auto trajectories = hal->TrajectoryCount();
    ASSERT_EQ(robot.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      hardware_interface::return_type::OK);
    for (uint8_t addr = 1; addr <= 6; ++addr) {
      EXPECT_EQ(hal->StopCount(addr), stops + 1);
    }
    EXPECT_EQ(hal->TrajectoryCount(), trajectories);
    ASSERT_EQ(robot.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      hardware_interface::return_type::OK);
    EXPECT_EQ(hal->TrajectoryCount(), trajectories + 6);
  }
}

TEST(RobotSystem, FailedStopBlocksCommandsAndRetriesInWrite)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  zebra_zero::RobotSystem robot;
  const auto init_result = robot.on_init(make_params());
  unsetenv("MOCK_ZEBRA_ZERO");
  ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);
  robot.on_export_state_interfaces();
  robot.on_export_command_interfaces();
  ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
  auto hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
    zebra_zero::HardwareAbstractionLayer::instance());
  ASSERT_NE(hal, nullptr);
  ASSERT_EQ(robot.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    hardware_interface::return_type::OK);
  ASSERT_EQ(robot.prepare_command_mode_switch(interfaces("velocity"), {}),
    hardware_interface::return_type::OK);
  ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
  hal->SetFailingStop(3);

  ASSERT_EQ(robot.prepare_command_mode_switch(interfaces("position"), interfaces("velocity")),
    hardware_interface::return_type::OK);
  EXPECT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
  for (uint8_t addr = 1; addr <= 6; ++addr) {
    EXPECT_EQ(hal->StopCount(addr), 2u);
  }
  const auto trajectories = hal->TrajectoryCount();
  EXPECT_EQ(robot.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    hardware_interface::return_type::OK);
  for (uint8_t addr = 1; addr <= 6; ++addr) {
    EXPECT_EQ(hal->StopCount(addr), 3u);
  }
  EXPECT_EQ(hal->TrajectoryCount(), trajectories);
  EXPECT_EQ(robot.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    hardware_interface::return_type::OK);
  for (uint8_t addr = 1; addr <= 6; ++addr) {
    EXPECT_EQ(hal->StopCount(addr), 4u);
  }
  EXPECT_EQ(hal->TrajectoryCount(), trajectories);
  hal->SetFailingStop(0);
  ASSERT_EQ(robot.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    hardware_interface::return_type::OK);
  for (uint8_t addr = 1; addr <= 6; ++addr) {
    EXPECT_EQ(hal->StopCount(addr), 5u);
  }
  EXPECT_EQ(hal->TrajectoryCount(), trajectories);
  ASSERT_EQ(robot.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    hardware_interface::return_type::OK);
  EXPECT_EQ(hal->TrajectoryCount(), trajectories + 6);
}

#ifdef ZEBRA_ZERO_SIMULATION_ONLY
TEST(RobotSystem, RejectsRealHardwareInSimulationBuild)
{
  ASSERT_EQ(unsetenv("MOCK_ZEBRA_ZERO"), 0);
  zebra_zero::RobotSystem robot;
  EXPECT_EQ(robot.on_init(make_params()), zebra_zero::CallbackReturn::ERROR);
}
#endif

TEST(RobotSystem, FrameworkInterfacesCarryStatesAndCommands)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  zebra_zero::RobotSystem robot;
  const auto init_result = robot.on_init(make_params());
  unsetenv("MOCK_ZEBRA_ZERO");
  ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);
  const auto states = robot.on_export_state_interfaces();
  const auto commands = robot.on_export_command_interfaces();
  ASSERT_EQ(states.size(), 12u);
  ASSERT_EQ(commands.size(), 18u);
  ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);

  const rclcpp::Time time(0);
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);
  EXPECT_NEAR(robot.get_state("joint1/position"), M_PI / 2, 1e-6);
  EXPECT_DOUBLE_EQ(robot.get_state("joint0/velocity"), 0.0);
  const auto state = std::find_if(
    states.begin(), states.end(), [](const auto & handle) {
      return handle->get_name() == "joint1/position";
    });
  ASSERT_NE(state, states.end());
  ASSERT_TRUE((*state)->get_optional().has_value());
  EXPECT_NEAR(*(*state)->get_optional(), M_PI / 2, 1e-6);

  ASSERT_EQ(
    robot.prepare_command_mode_switch(interfaces("position"), {}),
    hardware_interface::return_type::OK);
  ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
  EXPECT_NEAR(robot.get_command("joint1/position"), M_PI / 2, 1e-6);
  const auto command = std::find_if(
    commands.begin(), commands.end(), [](const auto & handle) {
      return handle->get_name() == "joint0/position";
    });
  ASSERT_NE(command, commands.end());
  ASSERT_TRUE((*command)->set_value(0.3, true));
  ASSERT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
  ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);
  EXPECT_NEAR(robot.get_state("joint0/position"), 0.3, 0.0001);

  for (const auto * mode : {"velocity", "effort"}) {
    for (const auto & name : interfaces(mode)) {
      robot.set_command(name, 0.5);
    }
    ASSERT_EQ(
      robot.prepare_command_mode_switch(interfaces(mode), {}),
      hardware_interface::return_type::OK);
    ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
    ASSERT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
    for (const auto & name : interfaces(mode)) {
      EXPECT_DOUBLE_EQ(robot.get_command(name), 0.0);
    }
    EXPECT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
  }
}

TEST(RobotSystem, CommandModeSwitchKeepsStartedModeActive)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  zebra_zero::RobotSystem robot;
  const auto init_result = robot.on_init(make_params());
  unsetenv("MOCK_ZEBRA_ZERO");
  ASSERT_EQ(init_result, zebra_zero::CallbackReturn::SUCCESS);
  const auto states = robot.on_export_state_interfaces();
  const auto commands = robot.on_export_command_interfaces();
  ASSERT_EQ(states.size(), 12u);
  ASSERT_EQ(commands.size(), 18u);
  ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);

  auto mock_hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
    zebra_zero::HardwareAbstractionLayer::instance());
  ASSERT_NE(mock_hal, nullptr);
  const rclcpp::Time time(0);
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);

  for (const auto * old_mode : {"position", "velocity", "effort"}) {
    for (const auto * new_mode : {"position", "velocity", "effort"}) {
      SCOPED_TRACE(std::string(old_mode) + " -> " + new_mode);
      ASSERT_EQ(
        robot.prepare_command_mode_switch(interfaces(old_mode), {}),
        hardware_interface::return_type::OK);
      ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
      ASSERT_EQ(
        robot.prepare_command_mode_switch(interfaces(new_mode), interfaces(old_mode)),
        hardware_interface::return_type::OK);
      ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);

      const auto noop_count = mock_hal->NoOpCount();
      ASSERT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
      EXPECT_EQ(mock_hal->NoOpCount(), noop_count);
      if (std::string(new_mode) == "position") {
        robot.set_command("joint0/position", 0.3);
      }
      ASSERT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
      EXPECT_EQ(mock_hal->NoOpCount(), noop_count);
      if (std::string(new_mode) == "position") {
        ASSERT_EQ(robot.read(time, period), hardware_interface::return_type::OK);
        EXPECT_NEAR(robot.get_state("joint0/position"), 0.3, 0.0001);
      }

      ASSERT_EQ(
        robot.prepare_command_mode_switch({}, interfaces(new_mode)),
        hardware_interface::return_type::OK);
      ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
      ASSERT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
      ASSERT_EQ(robot.write(time, period), hardware_interface::return_type::OK);
      EXPECT_EQ(mock_hal->NoOpCount(), noop_count + 6u);
    }
  }
}
}
