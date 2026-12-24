#include <algorithm>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "controller.h"
#include "gtest/gtest.h"

namespace
{
std::string robot_description()
{
  std::string urdf = R"(<robot name="test"><link name="base_link"/>)";
  for (int i = 0; i < 6; ++i) {
    const auto index = std::to_string(i);
    urdf += "<link name=\"link" + index + "\">";
    if (i == 0) {
      urdf += R"(<inertial><origin xyz="1 0 0"/><mass value="2"/>)"
        R"(<inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>)";
    }
    urdf += "</link><joint name=\"joint" + index + "\" type=\"revolute\">";
    urdf += "<parent link=\"" + (i == 0 ? std::string("base_link") :
      "link" + std::to_string(i - 1)) + "\"/><child link=\"link" + index + "\"/>";
    urdf += R"(<axis xyz="0 1 0"/><limit lower="-3.14" upper="3.14" effort="100" velocity="1"/>)";
    urdf += "</joint>";
  }
  return urdf + "</robot>";
}

class ControllerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void initialize(const std::string & urdf = robot_description())
  {
    controller = std::make_unique<zebra_zero::RobotController>();
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "zerog_test";
    params.robot_description = urdf;
    params.node_options.parameter_overrides({
        rclcpp::Parameter("joints", std::vector<std::string>{
          "joint5", "joint4", "joint3", "joint2", "joint1", "joint0"}),
        rclcpp::Parameter("command_interfaces", std::vector<std::string>{"effort"}),
        rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position"}),
        rclcpp::Parameter("tip_link", "link5")
    });
    ASSERT_EQ(controller->init(params), controller_interface::return_type::OK);
  }

  void assign_interfaces()
  {
    std::vector<hardware_interface::LoanedCommandInterface> commands;
    std::vector<hardware_interface::LoanedStateInterface> states;
    for (int i = 0; i < 6; ++i) {
      const auto name = "joint" + std::to_string(i);
      auto command = std::make_shared<hardware_interface::CommandInterface>(name, "effort");
      auto state = std::make_shared<hardware_interface::StateInterface>(name, "position");
      ASSERT_TRUE(command->set_value(0.0));
      ASSERT_TRUE(state->set_value(0.0));
      command_handles.push_back(command);
      state_handles.push_back(state);
      commands.emplace_back(command);
      states.emplace_back(state);
    }
    controller->assign_interfaces(std::move(commands), std::move(states));
  }

  std::unique_ptr<zebra_zero::RobotController> controller;
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_handles;
  std::vector<hardware_interface::StateInterface::SharedPtr> state_handles;
};

TEST_F(ControllerTest, RejectsInvalidDescriptionAndChain)
{
  const rclcpp_lifecycle::State state;
  initialize("not a urdf");
  EXPECT_EQ(controller->on_configure(state), controller_interface::CallbackReturn::ERROR);
  initialize();
  ASSERT_TRUE(controller->get_node()->set_parameter(
      rclcpp::Parameter("tip_link", "missing")).successful);
  EXPECT_EQ(controller->on_configure(state), controller_interface::CallbackReturn::ERROR);
  ASSERT_TRUE(controller->get_node()->set_parameter(
      rclcpp::Parameter("tip_link", "link4")).successful);
  EXPECT_EQ(controller->on_configure(state), controller_interface::CallbackReturn::ERROR);
  ASSERT_TRUE(controller->get_node()->set_parameter(
      rclcpp::Parameter("gravity", std::vector<double>{0.0, 0.0})).successful);
  EXPECT_EQ(controller->on_configure(state), controller_interface::CallbackReturn::ERROR);
}

TEST_F(ControllerTest, RequiresValidationAndComputesMappedGravityTorques)
{
  const rclcpp_lifecycle::State state;
  initialize();
  ASSERT_EQ(controller->on_configure(state), controller_interface::CallbackReturn::SUCCESS);
  assign_interfaces();
  EXPECT_EQ(controller->on_activate(state), controller_interface::CallbackReturn::ERROR);
  ASSERT_TRUE(controller->get_node()->set_parameter(
      rclcpp::Parameter("model_and_effort_interface_validated", true)).successful);
  ASSERT_EQ(controller->on_activate(state), controller_interface::CallbackReturn::SUCCESS);
  const auto period = rclcpp::Duration::from_seconds(0.02);
  ASSERT_EQ(controller->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_NEAR(command_handles[0]->get_optional().value(), -19.62, 1e-6);
  for (size_t i = 1; i < command_handles.size(); ++i) {
    EXPECT_NEAR(command_handles[i]->get_optional().value(), 0.0, 1e-6);
  }
  ASSERT_TRUE(state_handles[0]->set_value(1.5707963267948966));
  ASSERT_EQ(controller->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_NEAR(command_handles[0]->get_optional().value(), 0.0, 1e-6);
  ASSERT_TRUE(state_handles[3]->set_value(std::numeric_limits<double>::quiet_NaN()));
  ASSERT_TRUE(command_handles[0]->set_value(42.0));
  EXPECT_EQ(controller->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_DOUBLE_EQ(command_handles[0]->get_optional().value(), 42.0);
  EXPECT_EQ(controller->on_deactivate(state), controller_interface::CallbackReturn::SUCCESS);
}
}  // namespace
