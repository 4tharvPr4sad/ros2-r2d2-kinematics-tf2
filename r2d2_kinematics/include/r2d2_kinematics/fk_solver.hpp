#ifndef R2D2_KINEMATICS__FK_SOLVER_HPP_
#define R2D2_KINEMATICS__FK_SOLVER_HPP_

#include <Eigen/Geometry>

namespace r2d2_kinematics
{

// Exact geometric constants matching r2d2_description/urdf/*.xacro (in meters)
struct RobotDimensions
{
  double base_height = 0.45;       // base_footprint -> base_link (Z)
  double head_z_offset = 0.25;     // base_link -> dome_head (Z = body_length / 2)
  double arm_mount_x = 0.18;       // dome_head -> utility_arm origin (X)
  double arm_length = 0.20;        // utility_arm -> arm_tip (X)
};

class FkSolver
{
public:
  explicit FkSolver(const RobotDimensions & dims = RobotDimensions{})
  : dims_(dims)
  {}

  /**
   * @brief Computes the 3D homogeneous transform from base_footprint to arm_tip.
   * @param head_angle_rad  Revolute angle of head_swivel_joint (radians)
   * @param arm_extension_m Prismatic extension of arm_extension_joint (meters)
   * @return Eigen::Isometry3d representing T_base_footprint_to_arm_tip in SE(3)
   */
  Eigen::Isometry3d computeTipPose(double head_angle_rad, double arm_extension_m) const
  {
    // 1. base_footprint -> base_link (pure translation in Z)
    Eigen::Isometry3d T_fp_base = Eigen::Isometry3d::Identity();
    T_fp_base.translate(Eigen::Vector3d(0.0, 0.0, dims_.base_height));

    // 2. base_link -> dome_head (translate up to top of torso, then rotate around Z)
    Eigen::Isometry3d T_base_head = Eigen::Isometry3d::Identity();
    T_base_head.translate(Eigen::Vector3d(0.0, 0.0, dims_.head_z_offset));
    T_base_head.rotate(Eigen::AngleAxisd(head_angle_rad, Eigen::Vector3d::UnitZ()));

    // 3. dome_head -> utility_arm (mount offset + prismatic displacement along local +X)
    Eigen::Isometry3d T_head_arm = Eigen::Isometry3d::Identity();
    T_head_arm.translate(Eigen::Vector3d(dims_.arm_mount_x + arm_extension_m, 0.0, 0.0));

    // 4. utility_arm -> arm_tip (fixed offset to the end of the rod)
    Eigen::Isometry3d T_arm_tip = Eigen::Isometry3d::Identity();
    T_arm_tip.translate(Eigen::Vector3d(dims_.arm_length, 0.0, 0.0));

    // Chain all four SE(3) transforms from root to tip
    return T_fp_base * T_base_head * T_head_arm * T_arm_tip;
  }

private:
  RobotDimensions dims_;
};

}  // namespace r2d2_kinematics

#endif  // R2D2_KINEMATICS__FK_SOLVER_HPP_
