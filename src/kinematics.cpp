#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <numbers>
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
using JointValues = std::array<double, 6>;
using Eigen::Vector3d;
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
    resolution_ = std::isfinite(resolution) && resolution > 0 ? resolution : 0.01;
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
      if (!bounds.position_bounded_ || !std::isfinite(bounds.min_position_) ||
        !std::isfinite(bounds.max_position_) || bounds.min_position_ > bounds.max_position_ ||
        bounds.min_position_ <= -std::numbers::pi || bounds.max_position_ >= std::numbers::pi)
      {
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
    const auto steps = static_cast<size_t>(std::ceil(std::min(
          4096.0, std::max(1.0, (limits_[0].upper - limits_[0].lower) / resolution_))));
    yaws_.reserve(steps + 2);
    shoulder_branches_.reserve(2 * (steps + 2));
    // At most two shoulder sides, two elbow branches and three wrist splits per yaw.
    candidates_.reserve(12 * (steps + 2));
    callback_joints_.resize(6);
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
    candidates_.clear();
    const auto within_joint_limit = [&](size_t joint_index, double angle) {
        const double wrapped_angle = std::remainder(angle, 2 * std::numbers::pi);
        const auto & joint_limit = limits[joint_index];
        return wrapped_angle >= joint_limit.lower - tolerance &&
               wrapped_angle <= joint_limit.upper + tolerance;
      };
    // Keep only feasible joint configurations and rank them by distance from the seed.
    auto add_candidate = [&](JointValues candidate_joint_values) {
        double squared_seed_distance = 0;
        for (size_t joint_index = 0; joint_index < candidate_joint_values.size(); ++joint_index) {
          const auto & joint_limit = limits[joint_index];
          candidate_joint_values[joint_index] =
            std::remainder(candidate_joint_values[joint_index], 2 * std::numbers::pi);
          if (!within_joint_limit(joint_index, candidate_joint_values[joint_index])) {
            return;
          }
          candidate_joint_values[joint_index] = std::clamp(
            candidate_joint_values[joint_index], joint_limit.lower, joint_limit.upper);
          const double seed_difference = candidate_joint_values[joint_index] - seed[joint_index];
          squared_seed_distance += seed_difference * seed_difference;
        }
        candidates_.emplace_back(squared_seed_distance, candidate_joint_values);
      };

    // The elbow rotates about -Y, so the forearm inclination is q2 - q3.
    const Vector3d wrist_center_position = wrist.translation();
    const double elbow_cosine = (wrist_center_position.squaredNorm() -
      upper_arm_ * upper_arm_ - forearm_ * forearm_) /
      (2 * upper_arm_ * forearm_);
    error.val = Error::NO_IK_SOLUTION;
    if (!std::isfinite(elbow_cosine) || std::abs(elbow_cosine) > 1 + tolerance) {
      return false;
    }
    // Law of Cosines: c^2 = a^2 + b^2 - 2ab*cos(pi - theta_elbow).
    // Since cos(pi - theta) = -cos(theta), cos(theta_elbow) = (c^2 - a^2 - b^2) / (2ab).
    // theta_elbow = 0 represents a fully extended (straight) arm.
    //
    //             Elbow
    //              / \   <- theta_elbow (exterior joint bend)
    //    upper_arm/   \forearm_
    //            /     \
    //   Shoulder-------Wrist (c = wrist_center_position)
    // Avoid turning roundoff at full extension into a spurious elbow bend.
    const double elbow_angle = elbow_cosine > 1 - 1e-14 ? 0 :
      std::acos(std::max(elbow_cosine, -1.0));
    // hypot gives the wrist-center distance from the shoulder's vertical axis.
    const double shoulder_radius = std::hypot(
      wrist_center_position.x(), wrist_center_position.y());
    shoulder_branches_.clear();
    if (shoulder_radius < tolerance) {
      // On-axis, shoulder yaw is free: search its permitted range as well as the seed.
      const double range = limits[0].upper - limits[0].lower;
      const auto steps = static_cast<size_t>(
        std::ceil(std::min(4096.0, std::max(1.0, range / resolution_))));
      yaws_.clear();
      yaws_.push_back(std::clamp(seed[0], limits[0].lower, limits[0].upper));
      for (size_t i = 0; i <= steps; ++i) {
        yaws_.push_back(limits[0].lower + range * static_cast<double>(i) / steps);
      }
      std::sort(yaws_.begin(), yaws_.end());
      yaws_.erase(std::unique(yaws_.begin(), yaws_.end()), yaws_.end());
      for (double yaw : yaws_) {
        shoulder_branches_.emplace_back(1, yaw);
        shoulder_branches_.emplace_back(-1, yaw);
      }
    } else {
      const double shoulder_yaw = std::atan2(wrist_center_position.y(), wrist_center_position.x());
      shoulder_branches_.emplace_back(1, shoulder_yaw);
      shoulder_branches_.emplace_back(-1, shoulder_yaw + std::numbers::pi);
    }
    for (const auto & [shoulder_side, q1] : shoulder_branches_) {
      if (timeout > 0 && std::chrono::duration<double>(
          std::chrono::steady_clock::now() - start).count() > timeout)
      {
        error.val = Error::TIMED_OUT;
        return false;
      }
      if (!within_joint_limit(0, q1)) {
        continue;
      }
      for (int elbow_branch : {1, -1}) {
        if (elbow_branch == -1 && elbow_angle == 0) {
          continue;
        }
        const double q3 = elbow_branch * elbow_angle;
        // atan2 sets q2's wrist-center inclination; the second atan2 corrects it
        // for the forearm's inclination, obtained from sin/cos of the elbow angle.
        const double q2 = std::atan2(
          shoulder_side * shoulder_radius, wrist_center_position.z()) +
          std::atan2(forearm_ * std::sin(q3), upper_arm_ + forearm_ * std::cos(q3));
        if (!within_joint_limit(1, q2) || !within_joint_limit(2, q3)) {
          continue;
        }
        // Wrist decomposition: R_wrist = R_z(q4) * R_y(q5) * R_z(q6).
        //
        //                    z
        //                    |   q4: rotate about z
        //                    o---->
        //                   /      q5: tilt about the rotated y axis
        //                  o------->
        //                 /         q6: rotate about the final z axis
        //                o
        // Remove the first three joint rotations from the target to isolate the Z-Y-Z wrist.
        const Eigen::Matrix3d wrist_rotation = Eigen::AngleAxisd(q3 - q2, Vector3d::UnitY()) *
          Eigen::AngleAxisd(-q1, Vector3d::UnitZ()) * wrist.linear();
        // For Z-Y-Z wrist rotation, (r02, r12) equals sin(q5) * (cos(q4), sin(q4)).
        // hypot gives |sin(q5)|; atan2 recovers q4 and q5 without losing quadrants.
        const double wrist_sine = std::hypot(wrist_rotation(0, 2), wrist_rotation(1, 2));
        if (wrist_sine > tolerance) {
          const double q4 = std::atan2(wrist_rotation(1, 2), wrist_rotation(0, 2));
          const double q5 = std::atan2(wrist_sine, wrist_rotation(2, 2));
          // The remaining terms are sin(q5) * (sin(q6), -cos(q6)), giving q6 via atan2.
          const double q6 = std::atan2(wrist_rotation(2, 1), -wrist_rotation(2, 0));
          if (within_joint_limit(3, q4) && within_joint_limit(4, q5) &&
            within_joint_limit(5, q6))
          {
            add_candidate({q1, q2, q3, q4, q5, q6});
          }
          // The alternate branch flips q5 and shifts q4/q6 by pi for the same rotation.
          const double alternate_q4 = q4 + std::numbers::pi;
          const double alternate_q5 = -q5;
          const double alternate_q6 = q6 + std::numbers::pi;
          if (within_joint_limit(3, alternate_q4) && within_joint_limit(4, alternate_q5) &&
            within_joint_limit(5, alternate_q6))
          {
            add_candidate({q1, q2, q3, alternate_q4, alternate_q5, alternate_q6});
          }
        } else if (wrist_rotation(2, 2) > 0) {
          // At q5 = 0 only q4 + q6 is observable. Project the seed onto each feasible sum.
          const double wrist_sum_angle = std::atan2(wrist_rotation(1, 0), wrist_rotation(0, 0));
          for (int full_turn : {-1, 0, 1}) {
            const double wrist_joint_sum = wrist_sum_angle + full_turn * 2 * std::numbers::pi;
            const double q4_lower = std::max(
              limits[3].lower, wrist_joint_sum - limits[5].upper);
            const double q4_upper = std::min(
              limits[3].upper, wrist_joint_sum - limits[5].lower);
            if (q4_lower <= q4_upper + tolerance) {
              const double q4 = std::clamp(
                (wrist_joint_sum + seed[3] - seed[5]) / 2, q4_lower, std::max(q4_lower, q4_upper));
              const double q6 = wrist_joint_sum - q4;
              if (within_joint_limit(3, q4) && within_joint_limit(4, 0) &&
                within_joint_limit(5, q6))
              {
                add_candidate({q1, q2, q3, q4, 0, q6});
              }
            }
          }
        }
      }
    }
    std::sort(candidates_.begin(), candidates_.end());
    for (const auto & candidate : candidates_) {
      if (timeout > 0 && std::chrono::duration<double>(
          std::chrono::steady_clock::now() - start).count() > timeout)
      {
        error.val = Error::TIMED_OUT;
        return false;
      }
      error.val = Error::SUCCESS;
      if (callback) {
        std::copy(candidate.second.begin(), candidate.second.end(), callback_joints_.begin());
        callback(pose, callback_joints_, error);
      }
      if (error.val == Error::SUCCESS) {
        solution.assign(candidate.second.begin(), candidate.second.end());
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
  double upper_arm_, forearm_, resolution_;
  mutable std::vector<double> yaws_;
  mutable std::vector<std::pair<int, double>> shoulder_branches_;
  mutable std::vector<std::pair<double, JointValues>> candidates_;
  mutable Joints callback_joints_;
};
}  // namespace zebra_zero

PLUGINLIB_EXPORT_CLASS(zebra_zero::ZebraZeroKinematicsPlugin, kinematics::KinematicsBase)
