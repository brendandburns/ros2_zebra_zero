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

namespace
{
std::vector<std::string> interfaces(const std::string & mode);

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
      interface.min = interface.name == "position" ? "-3.14" : "-1";
      interface.max = interface.name == "position" ? "3.14" : "1";
      joint.command_interfaces.push_back(interface);
    }
    params.hardware_info.joints.push_back(joint);
  }
  return params;
}

TEST(RobotSystem, RejectsInvalidVelocityAndEffortLimits)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  for (const auto & limits : {
      std::pair<const char *, const char *>{"", "1"},
      {"nan", "1"}, {"-1", "inf"}, {"2", "1"}, {"-1x", "1"},
      {"-1", "1e999"}, {"-1e-9999", "1"}, {"-1", " "},
      {"-1", "1 "}})
  {
    for (size_t index : {1u, 2u}) {
      auto params = make_params();
      params.hardware_info.joints[3].command_interfaces[index].min = limits.first;
      params.hardware_info.joints[3].command_interfaces[index].max = limits.second;
      zebra_zero::RobotSystem robot;
      EXPECT_EQ(robot.on_init(params), zebra_zero::CallbackReturn::ERROR);
    }
  }
  auto params = make_params();
  params.hardware_info.joints[0].command_interfaces[2].max = "1.1";
  zebra_zero::RobotSystem robot;
  EXPECT_EQ(robot.on_init(params), zebra_zero::CallbackReturn::ERROR);
  params = make_params();
  params.hardware_info.joints[0].command_interfaces[1].min = std::string("-1\0x", 4);
  EXPECT_EQ(robot.on_init(params), zebra_zero::CallbackReturn::ERROR);
  unsetenv("MOCK_ZEBRA_ZERO");
}

TEST(RobotSystem, RejectsUnsafeCommandsBeforeSendingAnyTrajectory)
{
  for (const auto * mode : {"velocity", "effort", "position"}) {
    for (double value : {
        std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(), 1e100})
    {
      ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
      zebra_zero::RobotSystem robot;
      ASSERT_EQ(robot.on_init(make_params()), zebra_zero::CallbackReturn::SUCCESS);
      unsetenv("MOCK_ZEBRA_ZERO");
      robot.on_export_state_interfaces();
      robot.on_export_command_interfaces();
      ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
      auto hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
        zebra_zero::HardwareAbstractionLayer::instance());
      ASSERT_NE(hal, nullptr);
      const auto period = rclcpp::Duration::from_seconds(0.01);
      ASSERT_EQ(robot.read(rclcpp::Time(0), period), hardware_interface::return_type::OK);
      ASSERT_EQ(robot.prepare_command_mode_switch(interfaces(mode), {}),
        hardware_interface::return_type::OK);
      ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
      robot.set_command(std::string("joint5/") + mode, value);
      const auto trajectories = hal->TrajectoryCount();
      EXPECT_EQ(robot.write(rclcpp::Time(0), period), hardware_interface::return_type::ERROR);
      EXPECT_EQ(hal->TrajectoryCount(), trajectories);
      for (uint8_t addr = 1; addr <= 6; ++addr) {
        EXPECT_EQ(hal->StopCount(addr), 3u);
        EXPECT_EQ(hal->StopFlags(addr), AMP_ENABLE | ADV_FEATURE | STOP_ABRUPT);
      }
      EXPECT_EQ(robot.write(rclcpp::Time(0), period), hardware_interface::return_type::OK);
      EXPECT_EQ(hal->TrajectoryCount(), trajectories);
    }
  }
}

TEST(RobotSystem, ValidatesPerJointLimitsAndScalesPwm)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  auto params = make_params();
  params.hardware_info.joints[5].command_interfaces[1].min = "-0.25";
  params.hardware_info.joints[5].command_interfaces[1].max = "0.5";
  params.hardware_info.joints[5].command_interfaces[2].min = "-0.25";
  params.hardware_info.joints[5].command_interfaces[2].max = "0.5";
  zebra_zero::RobotSystem robot;
  ASSERT_EQ(robot.on_init(params), zebra_zero::CallbackReturn::SUCCESS);
  unsetenv("MOCK_ZEBRA_ZERO");
  robot.on_export_state_interfaces();
  robot.on_export_command_interfaces();
  ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
  auto hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
    zebra_zero::HardwareAbstractionLayer::instance());
  ASSERT_NE(hal, nullptr);
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(robot.read(rclcpp::Time(0), period), hardware_interface::return_type::OK);
  ASSERT_EQ(robot.prepare_command_mode_switch(interfaces("effort"), {}),
    hardware_interface::return_type::OK);
  ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
  robot.set_command("joint0/effort", 1.0);
  robot.set_command("joint1/effort", -1.0);
  robot.set_command("joint2/effort", 0.5);
  robot.set_command("joint3/effort", -0.5);
  robot.set_command("joint5/effort", -0.25);
  ASSERT_EQ(robot.write(rclcpp::Time(0), period), hardware_interface::return_type::OK);
  EXPECT_EQ(hal->TrajectoryPwm(1), 255);
  EXPECT_EQ(hal->TrajectoryPwm(2), 255);
  EXPECT_EQ(hal->TrajectoryPwm(3), 128);
  EXPECT_EQ(hal->TrajectoryPwm(4), 128);
  EXPECT_EQ(hal->TrajectoryPwm(5), 0);
  EXPECT_EQ(hal->TrajectoryPwm(6), 64);
  EXPECT_EQ(hal->TrajectoryFlags(1), LOAD_PWM | START_NOW);
  EXPECT_EQ(hal->TrajectoryFlags(2), LOAD_PWM | START_NOW | REVERSE);
  EXPECT_EQ(hal->TrajectoryFlags(4), LOAD_PWM | START_NOW | REVERSE);
  robot.set_command("joint5/effort", 0.5);
  ASSERT_EQ(robot.write(rclcpp::Time(0), period), hardware_interface::return_type::OK);
  EXPECT_EQ(hal->TrajectoryPwm(6), 128);
  robot.set_command("joint5/effort", 0.50001);
  const auto trajectories = hal->TrajectoryCount();
  EXPECT_EQ(robot.write(rclcpp::Time(0), period), hardware_interface::return_type::ERROR);
  EXPECT_EQ(hal->TrajectoryCount(), trajectories);
}

TEST(RobotSystem, RejectsVelocityOutsidePerJointAndEncoderLimits)
{
  for (double invalid : {-0.25001, 0.50001, 100000.0}) {
    ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
    auto params = make_params();
    auto & limit = params.hardware_info.joints[5].command_interfaces[1];
    limit.min = invalid == 100000.0 ? "-1000000" : "-0.25";
    limit.max = invalid == 100000.0 ? "1000000" : "0.5";
    zebra_zero::RobotSystem robot;
    ASSERT_EQ(robot.on_init(params), zebra_zero::CallbackReturn::SUCCESS);
    unsetenv("MOCK_ZEBRA_ZERO");
    robot.on_export_state_interfaces();
    robot.on_export_command_interfaces();
    ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
    auto hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
      zebra_zero::HardwareAbstractionLayer::instance());
    ASSERT_NE(hal, nullptr);
    const auto period = rclcpp::Duration::from_seconds(0.01);
    ASSERT_EQ(robot.read(rclcpp::Time(0), period), hardware_interface::return_type::OK);
    ASSERT_EQ(robot.prepare_command_mode_switch(interfaces("velocity"), {}),
      hardware_interface::return_type::OK);
    ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
    robot.set_command("joint5/velocity", -0.25);
    ASSERT_EQ(robot.write(rclcpp::Time(0), period), hardware_interface::return_type::OK);
    robot.set_command("joint5/velocity", 0.5);
    ASSERT_EQ(robot.write(rclcpp::Time(0), period), hardware_interface::return_type::OK);
    const auto trajectories = hal->TrajectoryCount();
    robot.set_command("joint5/velocity", invalid);
    EXPECT_EQ(robot.write(rclcpp::Time(0), period), hardware_interface::return_type::ERROR);
    EXPECT_EQ(hal->TrajectoryCount(), trajectories);
  }
}

TEST(RobotSystem, RetriesFailedStopsAfterInvalidCommand)
{
  ASSERT_EQ(setenv("MOCK_ZEBRA_ZERO", "true", 1), 0);
  zebra_zero::RobotSystem robot;
  ASSERT_EQ(robot.on_init(make_params()), zebra_zero::CallbackReturn::SUCCESS);
  unsetenv("MOCK_ZEBRA_ZERO");
  robot.on_export_state_interfaces();
  robot.on_export_command_interfaces();
  ASSERT_EQ(robot.on_configure(rclcpp_lifecycle::State()), zebra_zero::CallbackReturn::SUCCESS);
  auto hal = std::dynamic_pointer_cast<zebra_zero::MockHardwareAbstractionLayer>(
    zebra_zero::HardwareAbstractionLayer::instance());
  ASSERT_NE(hal, nullptr);
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(robot.read(rclcpp::Time(0), period), hardware_interface::return_type::OK);
  ASSERT_EQ(robot.prepare_command_mode_switch(interfaces("effort"), {}),
    hardware_interface::return_type::OK);
  ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
  hal->SetFailingStop(3);
  robot.set_command("joint5/effort", 2.0);
  EXPECT_EQ(robot.write(rclcpp::Time(0), period), hardware_interface::return_type::ERROR);
  ASSERT_EQ(robot.prepare_command_mode_switch(interfaces("effort"), {}),
    hardware_interface::return_type::OK);
  ASSERT_EQ(robot.perform_command_mode_switch({}, {}), hardware_interface::return_type::OK);
  EXPECT_EQ(robot.write(rclcpp::Time(0), period), hardware_interface::return_type::OK);
  EXPECT_EQ(hal->TrajectoryCount(), 0u);
  EXPECT_EQ(hal->StopCount(3), 4u);
  hal->SetFailingStop(0);
  EXPECT_EQ(robot.write(rclcpp::Time(0), period), hardware_interface::return_type::OK);
  EXPECT_EQ(hal->TrajectoryCount(), 0u);
  EXPECT_EQ(robot.write(rclcpp::Time(0), period), hardware_interface::return_type::OK);
  EXPECT_EQ(hal->TrajectoryCount(), 6u);
}

std::vector<std::string> interfaces(const std::string & mode)
{
  std::vector<std::string> names;
  for (int i = 0; i < 6; ++i) {
    names.push_back("joint" + std::to_string(i) + "/" + mode);
  }
  return names;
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
