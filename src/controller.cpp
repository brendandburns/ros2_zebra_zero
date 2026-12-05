#include "controller.h"

#include <algorithm>
#include <unordered_set>

using config_type = controller_interface::interface_configuration_type;

namespace zebra_zero
{
    RobotController::RobotController() : controller_interface::ControllerInterface() {}

    controller_interface::CallbackReturn RobotController::on_init()
    {
        // TODO consider using this instead:
        // #include <rbdl/addons/urdfreader/urdfreader.h>

        joint_names_ = auto_declare<std::vector<std::string>>("joints", joint_names_);
        command_interface_types_ =
            auto_declare<std::vector<std::string>>("command_interfaces", command_interface_types_);
        state_interface_types_ =
            auto_declare<std::vector<std::string>>("state_interfaces", state_interface_types_);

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
            RCLCPP_ERROR(get_node()->get_logger(),
                         "Expected only effort command and position state interfaces");
            return CallbackReturn::ERROR;
        }

        point_interp_.positions.assign(joint_names_.size(), 0);
        point_interp_.velocities.assign(joint_names_.size(), 0);
        return CallbackReturn::SUCCESS;
    }

    controller_interface::InterfaceConfiguration RobotController::command_interface_configuration()
        const
    {
        controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};

        conf.names.reserve(joint_names_.size() * command_interface_types_.size());
        for (const auto &joint_name : joint_names_)
        {
            for (const auto &interface_type : command_interface_types_)
            {
                conf.names.push_back(joint_name + "/" + interface_type);
            }
        }
        return conf;
    }

    controller_interface::InterfaceConfiguration RobotController::state_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};
        conf.names.reserve(joint_names_.size() * state_interface_types_.size());
        for (const auto &joint_name : joint_names_)
        {
            for (const auto &interface_type : state_interface_types_)
            {
                conf.names.push_back(joint_name + "/" + interface_type);
            }
        }
        return conf;
    }

    controller_interface::CallbackReturn RobotController::on_configure(const rclcpp_lifecycle::State &)
    {
/*
          auto callback =
            [this](const std::shared_ptr<trajectory_msgs::msg::JointTrajectory> traj_msg) -> void
          {
            traj_msg_external_point_ptr_.writeFromNonRT(traj_msg);
            new_msg_ = true;
          };

          joint_command_subscriber_ =
            get_node()->create_subscription<trajectory_msgs::msg::JointTrajectory>(
              "~/joint_trajectory", rclcpp::SystemDefaultsQoS(), callback);
*/
        return CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn RobotController::on_activate(const rclcpp_lifecycle::State &)
    {
          // clear out vectors in case of restart
          joint_effort_command_interface_.clear();
          joint_position_state_interface_.clear();

          if (joint_names_.size() != 6)
          {
            RCLCPP_ERROR(get_node()->get_logger(), "Expected six configured joint names");
            return CallbackReturn::ERROR;
          }

          auto map_interfaces = [this](auto & interfaces, auto & interface_map,
                                       const std::string & type) -> bool
          {
            if (interfaces.size() != joint_names_.size())
            {
              RCLCPP_ERROR(get_node()->get_logger(), "Expected %zu %s interfaces, got %zu",
                           joint_names_.size(), type.c_str(), interfaces.size());
              return false;
            }
            for (auto & interface : interfaces)
            {
              const auto entry = interface_map.find(interface.get_interface_name());
              if (entry == interface_map.end() || entry->second == nullptr ||
                  interface.get_interface_name() != type)
              {
                RCLCPP_ERROR(get_node()->get_logger(), "Unexpected interface: %s",
                             interface.get_name().c_str());
                return false;
              }
            }
            for (const auto & joint : joint_names_)
            {
              const auto name = joint + "/" + type;
              const auto interface = std::find_if(
                interfaces.begin(), interfaces.end(),
                [&name](const auto & candidate) { return candidate.get_name() == name; });
              if (interface == interfaces.end())
              {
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
        const rclcpp::Time &/*time*/, const rclcpp::Duration & /*period*/)
    {
        if (joint_position_state_interface_.size() != joint_names_.size() ||
            joint_effort_command_interface_.size() != joint_names_.size() ||
            joint_names_.size() != 6)
        {
            RCLCPP_ERROR(get_node()->get_logger(), "Required joint interfaces are not available");
            return controller_interface::return_type::ERROR;
        }
        auto shoulder_opt = joint_position_state_interface_[1].get().get_optional();
        auto elbow_opt = joint_position_state_interface_[2].get().get_optional();
	if (!shoulder_opt || !elbow_opt)
	{
	  RCLCPP_WARN(get_node()->get_logger(), "Failed to get shoulder or elbow position!");
	  return controller_interface::return_type::ERROR;
	}
	auto shoulder = *shoulder_opt;
	auto elbow = *elbow_opt;
        auto elbow_actual = shoulder + -elbow;

        // calculate gravity compensation torque given shoulder and elbow angles
        // TODO: extract these constants out into controller parameters
        auto elbow_torque = sin(elbow_actual) * 6;
        auto shoulder_torque = sin(shoulder) * -6.5 - elbow_torque;

        RCLCPP_DEBUG(get_node()->get_logger(), "Shoulder Torque: %f, Elbow Torque: %f", shoulder_torque, elbow_torque);

        // Waist joint is vertical, no gravity compensation needed.
        auto ok = joint_effort_command_interface_[0].get().set_value(0.0);
        // Compensate for shoulder and elbow
        ok &= joint_effort_command_interface_[1].get().set_value(double(shoulder_torque));
        ok &= joint_effort_command_interface_[2].get().set_value(double(elbow_torque));
        // For now there's no hand, so no need to compensate in the wrist
        ok &= joint_effort_command_interface_[3].get().set_value(0.0);
        ok &= joint_effort_command_interface_[4].get().set_value(0.0);
        ok &= joint_effort_command_interface_[5].get().set_value(0.0);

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
