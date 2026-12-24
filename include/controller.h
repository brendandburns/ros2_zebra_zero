#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/jntarray.hpp>

#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace zebra_zero
{

  class RobotController: public controller_interface::ControllerInterface
  {
private:
    std::vector < std::string > joint_names_;
    std::vector < std::string > command_interface_types_;
    std::vector < std::string > state_interface_types_;

    KDL::Chain chain_;
    std::unique_ptr < KDL::ChainDynParam > dynamics_;
    KDL::JntArray positions_;
    KDL::JntArray gravity_torques_;
    std::vector < size_t > chain_joint_indices_;

    std::vector < std::reference_wrapper < hardware_interface::LoanedCommandInterface >>
    joint_effort_command_interface_;
    std::vector < std::reference_wrapper < hardware_interface::LoanedStateInterface >>
    joint_position_state_interface_;

    std::unordered_map <
    std::string,
    std::vector < std::reference_wrapper < hardware_interface::LoanedCommandInterface >> * >
    command_interface_map_ = {
      {"effort", &joint_effort_command_interface_}
    };

    std::unordered_map <
    std::string,
    std::vector < std::reference_wrapper < hardware_interface::LoanedStateInterface >> * >
    state_interface_map_ = {
      {"position", &joint_position_state_interface_},
    };

public:
    RobotController();

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::return_type update(
      const rclcpp::Time & time, const rclcpp::Duration & period) override;

    controller_interface::CallbackReturn on_init() override;

    controller_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_cleanup(
      const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_error(
      const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_shutdown(
      const rclcpp_lifecycle::State & previous_state) override;
  };
}
