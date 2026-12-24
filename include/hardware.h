#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "nmc.h"

using hardware_interface::return_type;

namespace zebra_zero
{

  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  class RobotSystem: public hardware_interface::SystemInterface
  {
private:
    std::vector < double > home_position_;

    std::vector < double > minimum_values_;
    std::vector < double > maximum_values_;
    std::vector < double > velocity_minimum_, velocity_maximum_;
    std::vector < double > effort_minimum_, effort_maximum_;


    bool position_active_;
    bool velocity_active_;
    bool effort_active_;
    std::string stop_mode_;
    std::string start_mode_;
    bool stop_required_ = false;

    NmcBus * nmc = nullptr;
    int modules_ = 0;

public:
    ~RobotSystem();

    CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams & params) override;
    CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn on_shutdown(
      const rclcpp_lifecycle::State & previous_state) override;

    return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
    return_type write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override;

    hardware_interface::return_type prepare_command_mode_switch(
      const std::vector < std::string > &start_interfaces,
      const std::vector < std::string > &stop_interfaces) override;
    hardware_interface::return_type perform_command_mode_switch(
      const std::vector < std::string > &start_interfaces,
      const std::vector < std::string > &stop_interfaces) override;

private:
    void cleanup_bus();
    bool stop_servos();

    static void encoders_to_angles(
      const std::vector < int > &encoders, std::vector < double > &angles,
      const std::vector < double > &home);
    static bool angles_to_encoders(
      const std::vector < double > &angles, std::vector < int > &encoders,
      const std::vector < double > &home, int encoder_limit);

    bool move_direct(const std::vector < double > &command);
    void move_path(
      int num_points, const std::vector < double > &command,
      const std::vector < double > &position);
    bool move_velocity(const std::vector < double > &command);
    void move_effort(const std::vector < double > &command);

  // private members
  // ...
  };
}
