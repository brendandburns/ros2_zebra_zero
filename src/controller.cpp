#include "controller.h"

#include <algorithm>
#include <cmath>
#include <unordered_set>

#include <kdl_parser/kdl_parser.hpp>

using config_type = controller_interface::interface_configuration_type;

namespace zebra_zero
{
RobotController::RobotController()
: controller_interface::ControllerInterface() {}

controller_interface::CallbackReturn RobotController::on_init()
{
  joint_names_ = auto_declare<std::vector<std::string>>("joints", joint_names_);
  command_interface_types_ =
    auto_declare<std::vector<std::string>>("command_interfaces", command_interface_types_);
  state_interface_types_ =
    auto_declare<std::vector<std::string>>("state_interfaces", state_interface_types_);
  auto_declare<std::string>("base_link", "base_link");
  auto_declare<std::string>("tip_link", "dh_end_link");
  auto_declare<std::vector<double>>("gravity", {0.0, 0.0, -9.81});
  auto_declare<bool>("model_and_effort_interface_validated", false);

  const std::unordered_set<std::string> unique_joints(joint_names_.begin(), joint_names_.end());
  if (joint_names_.size() != 6 || unique_joints.size() != joint_names_.size() ||
    unique_joints.count("") != 0)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Expected six distinct, nonempty joint names");
    return CallbackReturn::ERROR;
  }
  if (command_interface_types_ != std::vector<std::string>{"effort"} ||
    state_interface_types_ != std::vector<std::string>{"position"})
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Expected only effort command and position state interfaces");
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration RobotController::command_interface_configuration()
const
{
  controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};

  conf.names.reserve(joint_names_.size() * command_interface_types_.size());
  for (const auto & joint_name : joint_names_) {
    for (const auto & interface_type : command_interface_types_) {
      conf.names.push_back(joint_name + "/" + interface_type);
    }
  }
  return conf;
}

controller_interface::InterfaceConfiguration RobotController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};
  conf.names.reserve(joint_names_.size() * state_interface_types_.size());
  for (const auto & joint_name : joint_names_) {
    for (const auto & interface_type : state_interface_types_) {
      conf.names.push_back(joint_name + "/" + interface_type);
    }
  }
  return conf;
}

controller_interface::CallbackReturn RobotController::on_configure(const rclcpp_lifecycle::State &)
{
  dynamics_.reset();
  chain_joint_indices_.clear();
  KDL::Tree tree;
  const auto base = get_node()->get_parameter("base_link").as_string();
  const auto tip = get_node()->get_parameter("tip_link").as_string();
  const auto gravity = get_node()->get_parameter("gravity").as_double_array();
  if (gravity.size() != 3 ||
    !std::all_of(gravity.begin(), gravity.end(), [](double value) {return std::isfinite(value);}))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "gravity must contain three finite values");
    return CallbackReturn::ERROR;
  }
  if (!kdl_parser::treeFromString(get_robot_description(), tree) ||
    !tree.getChain(base, tip, chain_))
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Could not extract KDL chain from '%s' to '%s'",
      base.c_str(), tip.c_str());
    return CallbackReturn::ERROR;
  }
  for (const auto & segment : chain_.segments) {
    const auto & joint = segment.getJoint();
    if (joint.getType() == KDL::Joint::None) {
      continue;
    }
    const auto it = std::find(joint_names_.begin(), joint_names_.end(), joint.getName());
    if (it == joint_names_.end()) {
      RCLCPP_ERROR(
        get_node()->get_logger(), "Unconfigured chain joint: %s", joint.getName().c_str());
      return CallbackReturn::ERROR;
    }
    chain_joint_indices_.push_back(static_cast<size_t>(it - joint_names_.begin()));
  }
  if (chain_joint_indices_.size() != joint_names_.size()) {
    RCLCPP_ERROR(get_node()->get_logger(), "KDL chain does not contain all configured joints");
    return CallbackReturn::ERROR;
  }
  positions_.resize(chain_.getNrOfJoints());
  gravity_torques_.resize(chain_.getNrOfJoints());
  dynamics_ = std::make_unique<KDL::ChainDynParam>(
    chain_, KDL::Vector(gravity[0], gravity[1], gravity[2]));
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RobotController::on_activate(const rclcpp_lifecycle::State &)
{
  if (!dynamics_ ||
    !get_node()->get_parameter("model_and_effort_interface_validated").as_bool())
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Cannot activate: validate the inertial model, gravity frame, "
      "and torque-capable effort interfaces before enabling this controller");
    return CallbackReturn::ERROR;
  }
  // clear out vectors in case of restart
  joint_effort_command_interface_.clear();
  joint_position_state_interface_.clear();

  if (joint_names_.size() != 6) {
    RCLCPP_ERROR(get_node()->get_logger(), "Expected six configured joint names");
    return CallbackReturn::ERROR;
  }

  auto map_interfaces = [this](auto & interfaces, auto & interface_map,
    const std::string & type) -> bool
    {
      if (interfaces.size() != joint_names_.size()) {
        RCLCPP_ERROR(
        get_node()->get_logger(), "Expected %zu %s interfaces, got %zu",
        joint_names_.size(), type.c_str(), interfaces.size());
        return false;
      }
      for (auto & interface : interfaces) {
        const auto entry = interface_map.find(interface.get_interface_name());
        if (entry == interface_map.end() || entry->second == nullptr ||
          interface.get_interface_name() != type)
        {
          RCLCPP_ERROR(
          get_node()->get_logger(), "Unexpected interface: %s",
          interface.get_name().c_str());
          return false;
        }
      }
      for (const auto & joint : joint_names_) {
        const auto name = joint + "/" + type;
        const auto interface = std::find_if(
        interfaces.begin(), interfaces.end(),
          [&name](const auto & candidate) {return candidate.get_name() == name;});
        if (interface == interfaces.end()) {
          RCLCPP_ERROR(get_node()->get_logger(), "Missing interface: %s", name.c_str());
          return false;
        }
        interface_map.find(type)->second->push_back(*interface);
      }
      return true;
    };

  if (!map_interfaces(command_interfaces_, command_interface_map_, "effort") ||
    !map_interfaces(state_interfaces_, state_interface_map_, "position"))
  {
    joint_effort_command_interface_.clear();
    joint_position_state_interface_.clear();
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type RobotController::update(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (joint_position_state_interface_.size() != joint_names_.size() ||
    joint_effort_command_interface_.size() != joint_names_.size() ||
    joint_names_.size() != 6)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Required joint interfaces are not available");
    return controller_interface::return_type::ERROR;
  }
  if (!dynamics_ || chain_joint_indices_.size() != joint_names_.size()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Gravity model is not configured");
    return controller_interface::return_type::ERROR;
  }
  for (size_t i = 0; i < chain_joint_indices_.size(); ++i) {
    const auto position =
      joint_position_state_interface_[chain_joint_indices_[i]].get().get_optional();
    if (!position || !std::isfinite(*position)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Invalid joint position");
      return controller_interface::return_type::ERROR;
    }
    positions_(i) = *position;
  }
  if (dynamics_->JntToGravity(positions_, gravity_torques_) < 0) {
    RCLCPP_ERROR(get_node()->get_logger(), "KDL gravity calculation failed");
    return controller_interface::return_type::ERROR;
  }
  for (size_t i = 0; i < chain_joint_indices_.size(); ++i) {
    if (!std::isfinite(gravity_torques_(i))) {
      RCLCPP_ERROR(get_node()->get_logger(), "KDL returned a non-finite torque");
      return controller_interface::return_type::ERROR;
    }
  }
  bool ok = true;
  for (size_t i = 0; i < chain_joint_indices_.size(); ++i) {
    ok &= joint_effort_command_interface_[chain_joint_indices_[i]].get().set_value(
      gravity_torques_(i));
  }
  if (ok) {
    return controller_interface::return_type::OK;
  }
  RCLCPP_WARN(get_node()->get_logger(), "Failed to set command interface values");
  return controller_interface::return_type::ERROR;
}

controller_interface::CallbackReturn RobotController::on_deactivate(const rclcpp_lifecycle::State &)
{
  joint_effort_command_interface_.clear();
  joint_position_state_interface_.clear();
  release_interfaces();

  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RobotController::on_cleanup(const rclcpp_lifecycle::State &)
{
  dynamics_.reset();
  chain_joint_indices_.clear();
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RobotController::on_error(const rclcpp_lifecycle::State &)
{
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RobotController::on_shutdown(const rclcpp_lifecycle::State &)
{
  return CallbackReturn::SUCCESS;
}

} // namespace zebra_zero

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  zebra_zero::RobotController, controller_interface::ControllerInterface)
