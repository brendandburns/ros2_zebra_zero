#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <srdfdom/model.h>
#include <urdf/model.hpp>

namespace
{
using Pose = geometry_msgs::msg::Pose;
using Error = moveit_msgs::msg::MoveItErrorCodes;
using Joints = std::vector<double>;

class KinematicsTest : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    auto urdf = std::make_shared<urdf::Model>();
    ASSERT_TRUE(urdf->initFile(ARM_URDF));
    auto srdf = std::make_shared<srdf::Model>();
    ASSERT_TRUE(
      srdf->initString(
        *urdf,
        R"(<robot name="zebra_zero"><group name="arm">
        <chain base_link="base_link" tip_link="dh_end_link"/></group></robot>)"));
    model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    solver = loader.createSharedInstance("zebra_zero/ZebraZeroKinematicsPlugin");
    ASSERT_TRUE(solver->initialize(node, *model, "arm", "base_link", {"dh_end_link"}, 0.01));
  }

  Pose forward(const Joints & q)
  {
    std::vector<Pose> poses;
    if (!solver->getPositionFK({"dh_end_link"}, q, poses)) {
      ADD_FAILURE() << "Forward kinematics failed";
      return Pose{};
    }
    return poses.front();
  }

  void checkSolution(const Pose & target, const Joints & q)
  {
    ASSERT_EQ(q.size(), 6u);
    moveit::core::RobotState state(model);
    state.setToDefaultValues();
    state.setJointGroupPositions("arm", q);
    EXPECT_TRUE(state.satisfiesBounds());
    const auto actual = state.getGlobalLinkTransform("base_link").inverse() *
      state.getGlobalLinkTransform("dh_end_link");
    const auto & p = target.position;
    const auto & o = target.orientation;
    EXPECT_LT((actual.translation() - Eigen::Vector3d(p.x, p.y, p.z)).norm(), 1e-8);
    EXPECT_LT(Eigen::Quaterniond(actual.linear()).angularDistance(
        Eigen::Quaterniond(o.w, o.x, o.y, o.z)), 1e-8);
  }

  pluginlib::ClassLoader<kinematics::KinematicsBase> loader{
    "moveit_core", "kinematics::KinematicsBase"};
  rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("test_zebra_zero_ik");
  moveit::core::RobotModelPtr model;
  std::shared_ptr<kinematics::KinematicsBase> solver;
  Error error;
  Joints solution;
};

TEST_F(KinematicsTest, RoundTripsAcrossJointLimits)
{
  std::mt19937 rng(321);
  for (int trial = 0; trial < 100; ++trial) {
    Joints q;
    for (const auto & name : solver->getJointNames()) {
      const auto & bounds = model->getVariableBounds(name);
      q.push_back(std::uniform_real_distribution<double>(
          bounds.min_position_, bounds.max_position_)(rng));
    }
    const auto pose = forward(q);
    ASSERT_TRUE(solver->getPositionIK(pose, Joints(6, 0), solution, error));
    EXPECT_EQ(error.val, Error::SUCCESS);
    checkSolution(pose, solution);
  }
}

TEST_F(KinematicsTest, PreservesSeedAtWristAndShoulderSingularities)
{
  for (const Joints & q : {Joints{0.3, 0.8, -0.7, 2.9, 0, 1.4}, Joints{1, 0, 0, -1, 0, 0.2}}) {
    const auto pose = forward(q);
    ASSERT_TRUE(solver->searchPositionIK(pose, q, 1, Joints(6, 1e-6), solution, error));
    checkSolution(pose, solution);
    for (size_t i = 0; i < q.size(); ++i) {
      EXPECT_NEAR(solution[i], q[i], 1e-6);
    }
  }
}

TEST_F(KinematicsTest, SearchesOnAxisShoulderYawFamily)
{
  const auto pose = forward({1, 0, 0, std::acos(-1.0) - 1, 1, 0});
  ASSERT_TRUE(solver->getPositionIK(pose, Joints(6, 0), solution, error));
  EXPECT_EQ(error.val, Error::SUCCESS);
  checkSolution(pose, solution);

  const Joints consistency{0.5, 3, 3, 3.14, 3.14, 3.14};
  auto callback = [](const Pose &, const Joints & candidate, Error & status) {
      status.val = candidate[0] > 0.2 ? Error::SUCCESS : Error::GOAL_IN_COLLISION;
    };
  ASSERT_TRUE(
    solver->searchPositionIK(pose, Joints(6, 0), 1, consistency, solution, callback, error));
  EXPECT_GT(solution[0], 0.2);
  EXPECT_LE(solution[0], 0.5);
  checkSolution(pose, solution);
}

TEST_F(KinematicsTest, SearchesOtherBranchesAfterRejection)
{
  const Joints q{0.2, 0.5, -0.5, 0.5, -1.1, 0.7};
  const auto pose = forward(q);
  int calls = 0;
  auto callback = [&](const Pose &, const Joints & candidate, Error & status) {
      if (++calls == 1) {
        for (size_t i = 0; i < q.size(); ++i) {
          EXPECT_NEAR(candidate[i], q[i], 1e-8);
        }
        status.val = Error::GOAL_IN_COLLISION;
      } else {
        status.val = Error::SUCCESS;
      }
    };
  ASSERT_TRUE(solver->searchPositionIK(pose, q, 1, solution, callback, error));
  EXPECT_EQ(calls, 2);
  checkSolution(pose, solution);
  EXPECT_FALSE(solver->searchPositionIK(pose, Joints(6, 0), 1, Joints(6, 0.01), solution, error));
  EXPECT_EQ(error.val, Error::NO_IK_SOLUTION);
}

TEST_F(KinematicsTest, ReusesScratchAcrossSearches)
{
  const Joints on_axis{1, 0, 0, std::acos(-1.0) - 1, 1, 0};
  const Joints off_axis{0.2, 0.5, -0.5, 0.5, -1.1, 0.7};
  const auto on_axis_pose = forward(on_axis);
  const auto off_axis_pose = forward(off_axis);
  int calls = 0;
  auto reject = [&](const Pose &, const Joints & candidate, Error & status) {
      EXPECT_EQ(candidate.size(), 6u);
      ++calls;
      status.val = Error::GOAL_IN_COLLISION;
    };
  ASSERT_FALSE(solver->searchPositionIK(on_axis_pose, Joints(6, 0), 1, solution, reject, error));
  EXPECT_GT(calls, 0);

  ASSERT_TRUE(solver->getPositionIK(off_axis_pose, off_axis, solution, error));
  checkSolution(off_axis_pose, solution);
  for (size_t i = 0; i < off_axis.size(); ++i) {
    EXPECT_NEAR(solution[i], off_axis[i], 1e-8);
  }

  ASSERT_TRUE(solver->getPositionIK(on_axis_pose, Joints(6, 0), solution, error));
  checkSolution(on_axis_pose, solution);
  ASSERT_TRUE(solver->initialize(node, *model, "arm", "base_link", {"dh_end_link"}, 0.02));
  ASSERT_TRUE(solver->getPositionIK(off_axis_pose, off_axis, solution, error));
  checkSolution(off_axis_pose, solution);
}

TEST_F(KinematicsTest, SixthLinkOmitsFixedToolOffset)
{
  const Joints q{0.2, -0.8, 0.6, -0.4, 1.1, 0.3};
  const auto tool = forward(q);
  ASSERT_TRUE(solver->initialize(node, *model, "arm", "base_link", {"sixth_link"}, 0.01));
  std::vector<Pose> poses;
  ASSERT_TRUE(solver->getPositionFK({"sixth_link"}, q, poses));
  ASSERT_TRUE(solver->getPositionIK(poses.front(), Joints(6, 0), solution, error));
  checkSolution(tool, solution);
}

TEST_F(KinematicsTest, RejectsInvalidRequestsAndUnreachableTargets)
{
  auto pose = forward(Joints(6, 0));
  EXPECT_FALSE(solver->getPositionIK(pose, {}, solution, error));
  EXPECT_EQ(error.val, Error::INVALID_ROBOT_STATE);
  const auto beyond_shoulder_limit = forward({0, 2, 0, 0, 0, 0});
  EXPECT_FALSE(solver->getPositionIK(beyond_shoulder_limit, Joints(6, 0), solution, error));
  EXPECT_EQ(error.val, Error::NO_IK_SOLUTION);
  pose.position.x = 2;
  EXPECT_FALSE(solver->getPositionIK(pose, Joints(6, 0), solution, error));
  EXPECT_EQ(error.val, Error::NO_IK_SOLUTION);
  pose.orientation.w = pose.orientation.x = pose.orientation.y = pose.orientation.z = 0;
  EXPECT_FALSE(solver->getPositionIK(pose, Joints(6, 0), solution, error));
  EXPECT_EQ(error.val, Error::INVALID_GOAL_CONSTRAINTS);
  EXPECT_FALSE(solver->initialize(node, *model, "arm", "base_link", {"fifth_link"}, 0.01));
}
}  // namespace
