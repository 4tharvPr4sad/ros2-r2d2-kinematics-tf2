#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <Eigen/Geometry>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/buffer_core.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

#include "r2d2_kinematics/fk_solver.hpp"

namespace
{

// Helper to build a TransformStamped from translation (x,y,z) and Z-axis yaw (rad)
geometry_msgs::msg::TransformStamped makeTransform(
  const std::string & parent,
  const std::string & child,
  double x, double y, double z, double yaw_rad)
{
  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.frame_id = parent;
  tf_msg.child_frame_id = child;

  tf_msg.transform.translation.x = x;
  tf_msg.transform.translation.y = y;
  tf_msg.transform.translation.z = z;

  Eigen::Quaterniond q(Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()));
  tf_msg.transform.rotation.x = q.x();
  tf_msg.transform.rotation.y = q.y();
  tf_msg.transform.rotation.z = q.z();
  tf_msg.transform.rotation.w = q.w();

  return tf_msg;
}

}  // namespace

// Test 1: Analytical check at zero pose (theta = 0, d = 0)
// Expected: x = 0.18 + 0.20 = 0.38, y = 0.0, z = 0.45 + 0.25 = 0.70
TEST(FkSolverTest, ZeroConfiguration)
{
  r2d2_kinematics::FkSolver solver;
  const Eigen::Isometry3d T = solver.computeTipPose(0.0, 0.0);

  EXPECT_NEAR(T.translation().x(), 0.38, 1e-6);
  EXPECT_NEAR(T.translation().y(), 0.00, 1e-6);
  EXPECT_NEAR(T.translation().z(), 0.70, 1e-6);

  const Eigen::Quaterniond q(T.linear());
  EXPECT_NEAR(q.angularDistance(Eigen::Quaterniond::Identity()), 0.0, 1e-6);
}

// Test 2: Dome rotated +90 deg (+pi/2) and arm fully extended (d = 0.30 m)
// Expected: arm points straight along +Y -> x = 0.0, y = 0.38 + 0.30 = 0.68, z = 0.70
TEST(FkSolverTest, NinetyDegMaxExtension)
{
  r2d2_kinematics::FkSolver solver;
  const Eigen::Isometry3d T = solver.computeTipPose(M_PI / 2.0, 0.30);

  EXPECT_NEAR(T.translation().x(), 0.00, 1e-6);
  EXPECT_NEAR(T.translation().y(), 0.68, 1e-6);
  EXPECT_NEAR(T.translation().z(), 0.70, 1e-6);
}

// Test 3: Verify Eigen3 FK directly against TF2 BufferCore lookups across multiple poses
TEST(FkSolverTest, MatchesTf2BufferLookups)
{
  r2d2_kinematics::FkSolver solver;

  const std::vector<double> test_angles = {-M_PI, -M_PI / 2.0, -0.75, 0.0, 0.6, M_PI / 2.0, 2.3};
  const std::vector<double> test_extensions = {0.0, 0.10, 0.22, 0.30};

  for (double theta : test_angles) {
    for (double ext : test_extensions) {
      // Build a fresh TF2 tree matching the exact URDF links
      tf2::BufferCore tf_buffer;
      tf_buffer.setTransform(
        makeTransform("base_footprint", "base_link", 0.0, 0.0, 0.45, 0.0), "test", true);
      tf_buffer.setTransform(
        makeTransform("base_link", "dome_head", 0.0, 0.0, 0.25, theta), "test", true);
      tf_buffer.setTransform(
        makeTransform("dome_head", "utility_arm", 0.18 + ext, 0.0, 0.0, 0.0), "test", true);
      tf_buffer.setTransform(
        makeTransform("utility_arm", "arm_tip", 0.20, 0.0, 0.0, 0.0), "test", true);

      // Ask TF2 to chain the transforms and return base_footprint -> arm_tip
      const geometry_msgs::msg::TransformStamped tf_result =
        tf_buffer.lookupTransform("base_footprint", "arm_tip", tf2::TimePointZero);

      const Eigen::Isometry3d T_tf = tf2::transformToEigen(tf_result);
      const Eigen::Isometry3d T_fk = solver.computeTipPose(theta, ext);

      const double pos_err = (T_fk.translation() - T_tf.translation()).norm();
      const double rot_err =
        Eigen::Quaterniond(T_fk.linear()).angularDistance(Eigen::Quaterniond(T_tf.linear()));

      EXPECT_LT(pos_err, 1e-6) << "Failed at theta=" << theta << ", ext=" << ext;
      EXPECT_LT(rot_err, 1e-6) << "Failed at theta=" << theta << ", ext=" << ext;
    }
  }
}
