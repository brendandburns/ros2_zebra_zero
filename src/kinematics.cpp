#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/robot_model/revolute_joint_model.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace zebra_zero
{
namespace
{
using Pose = geometry_msgs::msg::Pose;
using Error = moveit_msgs::msg::MoveItErrorCodes;
using Options = kinematics::KinematicsQueryOptions;
using Joints = std::vector<double>;
using Eigen::Vector3d;
constexpr double pi = 3.14159265358979323846;
constexpr double tolerance = 1e-9;

bool validJoints(const Joints & q)
{
  return q.size() == 6 && std::all_of(q.begin(), q.end(), [](double v) {return std::isfinite(v);});
}

struct Limits
{
  double lower;
  double upper;
};
}  // namespace

class ZebraZeroKinematicsPlugin : public kinematics::KinematicsBase
{
public:
  using KinematicsBase::getPositionIK;
  using KinematicsBase::searchPositionIK;

  bool initialize(
    const rclcpp::Node::SharedPtr &, const moveit::core::RobotModel & model,
    const std::string & group_name, const std::string & base,
    const std::vector<std::string> & tips, double resolution) override
  {
    ready_ = false;
    joint_names_.clear();
    link_names_.clear();
    const auto * group = model.getJointModelGroup(group_name);
    if (!group || !group->isChain() || group->getActiveJointModels().size() != 6 ||
      tips.size() != 1)
    {
      return false;
    }
    storeValues(model, group_name, base, tips, resolution);
    const auto * parent = model.getLinkModel(getBaseFrame());
    const auto * tip = model.getLinkModel(getTipFrame());
    if (!parent || !tip) {
      return false;
    }
    const std::array<Vector3d, 6> axes = {
      Vector3d::UnitZ(), Vector3d::UnitY(), -Vector3d::UnitY(),
      Vector3d::UnitZ(), Vector3d::UnitY(), Vector3d::UnitZ()};
    std::array<double, 6> offsets{};
    for (size_t i = 0; i < axes.size(); ++i) {
      const auto * joint = group->getActiveJointModels()[i];
      if (joint->getType() != moveit::core::JointModel::REVOLUTE ||
        joint->getParentLinkModel() != parent ||
        !static_cast<const moveit::core::RevoluteJointModel *>(joint)->getAxis().isApprox(axes[i]))
      {
        return false;
      }
      const auto & bounds = joint->getVariableBounds().front();
      if (!bounds.position_bounded_ || bounds.min_position_ <= -pi || bounds.max_position_ >= pi) {
        return false;
      }
      limits_[i] = {bounds.min_position_, bounds.max_position_};
      parent = joint->getChildLinkModel();
      joint_names_.push_back(joint->getName());
      link_names_.push_back(parent->getName());
      const auto & origin = parent->getJointOriginTransform();
      if (i == 0) {
        shoulder_ = origin;
      } else if (!origin.linear().isIdentity() || !origin.translation().head<2>().isZero()) {
        return false;
      }
      offsets[i] = origin.translation().z();
    }
    shoulder_.translate(Vector3d::UnitZ() * offsets[1]);
    upper_arm_ = offsets[2];
    forearm_ = offsets[3] + offsets[4];
    if (upper_arm_ <= 0 || forearm_ <= 0) {
      return false;
    }
    wrist_to_tip_ = Eigen::Translation3d(0, 0, offsets[5]);
    if (tip != parent) {
      const auto * fixed = tip->getParentJointModel();
      if (!fixed || fixed->getType() != moveit::core::JointModel::FIXED ||
        fixed->getParentLinkModel() != parent)
      {
        return false;
      }
      wrist_to_tip_ = wrist_to_tip_ * tip->getJointOriginTransform();
      link_names_.push_back(tip->getName());
    }
    ready_ = true;
    return true;
  }

  const std::vector<std::string> & getJointNames() const override {return joint_names_;}
  const std::vector<std::string> & getLinkNames() const override {return link_names_;}

  bool getPositionFK(
    const std::vector<std::string> & names, const Joints & q,
    std::vector<Pose> & poses) const override
  {
    poses.clear();
    if (!ready_ || !validJoints(q)) {
      return false;
    }
    moveit::core::RobotState state(robot_model_);
    state.setToDefaultValues();
    state.setJointGroupPositions(getGroupName(), q);
    const auto inverse_base = state.getGlobalLinkTransform(getBaseFrame()).inverse();
    for (const auto & name : names) {
      if (std::find(link_names_.begin(), link_names_.end(), name) == link_names_.end()) {
        poses.clear();
        return false;
      }
      const auto transform = inverse_base * state.getGlobalLinkTransform(name);
      const Eigen::Quaterniond rotation(transform.linear());
      Pose pose;
      pose.position.x = transform.translation().x();
      pose.position.y = transform.translation().y();
      pose.position.z = transform.translation().z();
      pose.orientation.x = rotation.x();
      pose.orientation.y = rotation.y();
      pose.orientation.z = rotation.z();
      pose.orientation.w = rotation.w();
      poses.push_back(pose);
    }
    return true;
  }

  bool getPositionIK(
    const Pose & pose, const Joints & seed, Joints & solution, Error & error,
    const Options & options) const override
  {
    return searchPositionIK(pose, seed, 0, {}, solution, {}, error, options);
  }

  bool searchPositionIK(
    const Pose & pose, const Joints & seed, double timeout, Joints & solution,
    Error & error, const Options & options) const override
  {
    return searchPositionIK(pose, seed, timeout, {}, solution, {}, error, options);
  }

  bool searchPositionIK(
    const Pose & pose, const Joints & seed, double timeout, const Joints & consistency,
    Joints & solution, Error & error, const Options & options) const override
  {
    return searchPositionIK(pose, seed, timeout, consistency, solution, {}, error, options);
  }

  bool searchPositionIK(
    const Pose & pose, const Joints & seed, double timeout, Joints & solution,
    const IKCallbackFn & callback, Error & error, const Options & options) const override
  {
    return searchPositionIK(pose, seed, timeout, {}, solution, callback, error, options);
  }

  bool searchPositionIK(
    const Pose & pose, const Joints & seed, double timeout, const Joints & consistency,
    Joints & solution, const IKCallbackFn & callback, Error & error, const Options &) const override
  {
    const auto start = std::chrono::steady_clock::now();
    error.val = Error::INVALID_ROBOT_STATE;
    if (!ready_ || !validJoints(seed) || (!consistency.empty() && !validJoints(consistency))) {
      return false;
    }
    auto limits = limits_;
    for (size_t i = 0; i < consistency.size(); ++i) {
      if (consistency[i] < 0) {
        return false;
      }
      limits[i].lower = std::max(limits[i].lower, seed[i] - consistency[i]);
      limits[i].upper = std::min(limits[i].upper, seed[i] + consistency[i]);
      if (limits[i].lower > limits[i].upper) {
        error.val = Error::NO_IK_SOLUTION;
        return false;
      }
    }
    const auto & o = pose.orientation;
    const Eigen::Quaterniond rotation(o.w, o.x, o.y, o.z);
    const Vector3d position(pose.position.x, pose.position.y, pose.position.z);
    if (!position.allFinite() || !std::isfinite(rotation.norm()) || rotation.norm() < tolerance) {
      error.val = Error::INVALID_GOAL_CONSTRAINTS;
      return false;
    }
    const Eigen::Isometry3d target = Eigen::Translation3d(position) * rotation.normalized();
    const auto wrist = shoulder_.inverse() * target * wrist_to_tip_.inverse();
    std::vector<std::pair<double, Joints>> candidates;
    auto add = [&](Joints q) {
        double distance = 0;
        for (size_t i = 0; i < q.size(); ++i) {
          const auto & bound = limits[i];
          q[i] = std::remainder(q[i], 2 * pi);
          if (q[i] < bound.lower - tolerance || q[i] > bound.upper + tolerance) {
            return;
          }
          q[i] = std::clamp(q[i], bound.lower, bound.upper);
          distance += (q[i] - seed[i]) * (q[i] - seed[i]);
        }
        candidates.emplace_back(distance, q);
      };

    // The elbow rotates about -Y, so the forearm inclination is q2 - q3.
    const Vector3d p = wrist.translation();
    const double cosine = (p.squaredNorm() - upper_arm_ * upper_arm_ - forearm_ * forearm_) /
      (2 * upper_arm_ * forearm_);
    error.val = Error::NO_IK_SOLUTION;
    if (!std::isfinite(cosine) || std::abs(cosine) > 1 + tolerance) {
      return false;
    }
    // Avoid turning roundoff at full extension into a spurious elbow bend.
    const double elbow = cosine > 1 - 1e-14 ? 0 : std::acos(std::max(cosine, -1.0));
    const double radius = std::hypot(p.x(), p.y());
    const double yaw = radius < tolerance ?
      std::clamp(seed[0], limits[0].lower, limits[0].upper) : std::atan2(p.y(), p.x());
    for (int side : {1, -1}) {
      const double q1 = side == 1 ? yaw : yaw + pi;
      for (int bend : {1, -1}) {
        if (bend == -1 && elbow == 0) {
          continue;
        }
        const double q3 = bend * elbow;
        const double q2 = std::atan2(side * radius, p.z()) +
          std::atan2(forearm_ * std::sin(q3), upper_arm_ + forearm_ * std::cos(q3));
        const Eigen::Matrix3d r = Eigen::AngleAxisd(q3 - q2, Vector3d::UnitY()) *
          Eigen::AngleAxisd(-q1, Vector3d::UnitZ()) * wrist.linear();
        const double sine = std::hypot(r(0, 2), r(1, 2));
        if (sine > tolerance) {
          const double q4 = std::atan2(r(1, 2), r(0, 2));
          const double q5 = std::atan2(sine, r(2, 2));
          const double q6 = std::atan2(r(2, 1), -r(2, 0));
          add({q1, q2, q3, q4, q5, q6});
          add({q1, q2, q3, q4 + pi, -q5, q6 + pi});
        } else if (r(2, 2) > 0) {
          // At q5 = 0 only q4 + q6 is observable. Project the seed onto each feasible sum.
          const double angle = std::atan2(r(1, 0), r(0, 0));
          for (int turn : {-1, 0, 1}) {
            const double sum = angle + turn * 2 * pi;
            const double low = std::max(limits[3].lower, sum - limits[5].upper);
            const double high = std::min(limits[3].upper, sum - limits[5].lower);
            if (low <= high + tolerance) {
              const double q4 = std::clamp((sum + seed[3] - seed[5]) / 2, low, std::max(low, high));
              add({q1, q2, q3, q4, 0, sum - q4});
            }
          }
        }
      }
    }
    std::sort(candidates.begin(), candidates.end());
    for (const auto & candidate : candidates) {
      if (timeout > 0 && std::chrono::duration<double>(
          std::chrono::steady_clock::now() - start).count() > timeout)
      {
        error.val = Error::TIMED_OUT;
        return false;
      }
      error.val = Error::SUCCESS;
      if (callback) {
        callback(pose, candidate.second, error);
      }
      if (error.val == Error::SUCCESS) {
        solution = candidate.second;
        return true;
      }
    }
    return false;
  }

private:
  bool ready_ = false;
  std::vector<std::string> joint_names_, link_names_;
  std::array<Limits, 6> limits_;
  Eigen::Isometry3d shoulder_, wrist_to_tip_;
  double upper_arm_, forearm_;
};
}  // namespace zebra_zero

PLUGINLIB_EXPORT_CLASS(zebra_zero::ZebraZeroKinematicsPlugin, kinematics::KinematicsBase)
