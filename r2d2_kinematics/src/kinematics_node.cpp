#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_eigen/tf2_eigen.hpp"

#include "r2d2_kinematics/fk_solver.hpp"

using namespace std::chrono_literals;

class R2D2KinematicsNode : public rclcpp::Node
{
public:
  R2D2KinematicsNode()
  : Node("r2d2_kinematics_node"),
    start_time_(this->now())
  {
    // 1. Publisher for /joint_states (consumed by robot_state_publisher)
    joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

    // 2. TF2 Buffer (stores recent transforms) & Listener (subscribes to /tf and /tf_static)
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 3. Control loop timer at 50 Hz (every 20 ms)
    timer_ = this->create_wall_timer(
      20ms, std::bind(&R2D2KinematicsNode::controlLoop, this));

    RCLCPP_INFO(this->get_logger(), "R2D2 Kinematics Node started (50 Hz).");
  }

private:
  void controlLoop()
  {
    const rclcpp::Time now = this->now();
    const double t = (now - start_time_).seconds();

    // Smooth sinusoidal trajectories within URDF joint limits:
    //   head_swivel_joint:   [-1.5, +1.5] rad (limits are [-pi, +pi])
    //   arm_extension_joint: [0.0,  0.30] m   (limits are [0.0, 0.30])
    const double head_angle = 1.5 * std::sin(0.8 * t);
    const double arm_ext = 0.15 * (1.0 - std::cos(1.2 * t));
    const double wheel_angle = 1.0 * t;  // Slow continuous wheel rotation

    // Publish all 4 non-fixed joints so robot_state_publisher builds the complete TF tree
    sensor_msgs::msg::JointState js;
    js.header.stamp = now;
    js.name = {
      "head_swivel_joint",
      "arm_extension_joint",
      "left_wheel_joint",
      "right_wheel_joint"
    };
    js.position = {head_angle, arm_ext, wheel_angle, wheel_angle};
    joint_pub_->publish(js);

    // Compute analytical Forward Kinematics using Eigen3
    const Eigen::Isometry3d T_fk = fk_solver_.computeTipPose(head_angle, arm_ext);

    // Query TF2 for the latest transform from base_footprint -> arm_tip
    try {
      const geometry_msgs::msg::TransformStamped tf_msg =
        tf_buffer_->lookupTransform("base_footprint", "arm_tip", tf2::TimePointZero);

      const Eigen::Isometry3d T_tf = tf2::transformToEigen(tf_msg);

      // Compute position and orientation discrepancy
      const Eigen::Vector3d p_tf = T_tf.translation();
      const Eigen::Quaterniond q_tf(T_tf.linear());
      const Eigen::Quaterniond q_fk(T_fk.linear());

      const double pos_err = (T_fk.translation() - p_tf).norm();
      const double rot_err = q_fk.angularDistance(q_tf);

      // Log at 2 Hz (every 500 ms) so the terminal stays readable
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 500,
        "Tip [base_footprint -> arm_tip] Pos: (%.3f, %.3f, %.3f) m | "
        "Quat: (%.3f, %.3f, %.3f, %.3f) | FK vs TF2 err: %.4f m, %.4f rad",
        p_tf.x(), p_tf.y(), p_tf.z(),
        q_tf.x(), q_tf.y(), q_tf.z(), q_tf.w(),
        pos_err, rot_err);
    } catch (const tf2::TransformException & ex) {
      // Expected on the first 1-2 ticks before robot_state_publisher broadcasts its first TF
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Waiting for TF base_footprint -> arm_tip: %s", ex.what());
    }
  }

  rclcpp::Time start_time_;
  r2d2_kinematics::FkSolver fk_solver_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<R2D2KinematicsNode>());
  rclcpp::shutdown();
  return 0;
}
