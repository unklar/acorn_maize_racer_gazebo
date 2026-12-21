#include <algorithm>
#include <chrono>
#include <cmath>
#include <cfloat>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

namespace acorn
{

class AcornDriveNode : public rclcpp::Node
{
public:
  AcornDriveNode()
  : Node("acorn_drive_node")
  {
    const double rate = this->declare_parameter("rate", 25.0);
    timeout_ = this->declare_parameter("timeout", 0.5);
    const double requested_max_speed =
      this->declare_parameter("max_speed", kSpeedLimit);
    max_speed_ = std::min(requested_max_speed, kSpeedLimit);
    axis_length_ = this->declare_parameter("axis_length", 0.4);
    wheel_radius_ = this->declare_parameter("wheel_radius", 0.15);
    // Kept for launch-argument compatibility. Wheel commands and odometry are
    // already in joint space, so the gear ratio cancels out.
    (void)this->declare_parameter("gear_ratio", 1.0 / 60.0);
    turning_adaptation_ = this->declare_parameter("turning_adaptation", 0.95);
    publish_odom_ = this->declare_parameter("publish_odom", true);
    publish_tf_ = this->declare_parameter("publish_tf", false);
    odom_frame_id_ = this->declare_parameter("odom_frame_id", "odom");
    base_frame_id_ = this->declare_parameter("base_frame_id", "base_link");
    sigma_x_ = this->declare_parameter("x_stddev", 0.002);
    sigma_theta_ = this->declare_parameter("rotation_stddev", 0.017);
    cov_x_y_ = this->declare_parameter("cov_xy", 0.0);
    cov_x_theta_ = this->declare_parameter("cov_xrotation", 0.0);
    cov_y_theta_ = this->declare_parameter("cov_yrotation", 0.0);

    if (rate <= 0.0) {
      throw std::invalid_argument("rate must be positive");
    }
    if (!std::isfinite(requested_max_speed) || requested_max_speed <= 0.0) {
      throw std::invalid_argument("max_speed must be positive");
    }
    if (wheel_radius_ <= 0.0) {
      throw std::invalid_argument("wheel_radius must be positive");
    }
    if (axis_length_ <= 0.0) {
      throw std::invalid_argument("axis_length must be positive");
    }
    if (turning_adaptation_ == 0.0) {
      throw std::invalid_argument("turning_adaptation must be non-zero");
    }

    wheel_scale_ = 1.0 / wheel_radius_;
    turn_scale_ = axis_length_ * 0.5 / turning_adaptation_ * wheel_scale_;

    left_cmd_pub_ = this->create_publisher<std_msgs::msg::Float64>(
      "/acorn/wheels/left_front/cmd_vel", 10);
    left_rear_cmd_pub_ = this->create_publisher<std_msgs::msg::Float64>(
      "/acorn/wheels/left_rear/cmd_vel", 10);
    right_cmd_pub_ = this->create_publisher<std_msgs::msg::Float64>(
      "/acorn/wheels/right_front/cmd_vel", 10);
    right_rear_cmd_pub_ = this->create_publisher<std_msgs::msg::Float64>(
      "/acorn/wheels/right_rear/cmd_vel", 10);

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 1,
      std::bind(&AcornDriveNode::cmdCallback, this, std::placeholders::_1));
    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      std::bind(&AcornDriveNode::jointStateCallback, this, std::placeholders::_1));

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 1);
    odom_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    odom_msg_.header.frame_id = odom_frame_id_;
    odom_msg_.child_frame_id = base_frame_id_;
    odom_tf_.header.frame_id = odom_frame_id_;
    odom_tf_.child_frame_id = base_frame_id_;
    odom_tf_.transform.rotation.x = 0.0;
    odom_tf_.transform.rotation.y = 0.0;

    last_cmd_time_ = this->now();
    last_odom_time_ = this->now();
    period_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate));
  }

  ~AcornDriveNode() override
  {
    if (!left_cmd_pub_) {
      return;
    }
    std_msgs::msg::Float64 stop;
    stop.data = 0.0;
    left_cmd_pub_->publish(stop);
    left_rear_cmd_pub_->publish(stop);
    right_cmd_pub_->publish(stop);
    right_rear_cmd_pub_->publish(stop);
  }

private:
  static constexpr double kSpeedLimit = 3.0;  // competition hard limit (m/s)
  static constexpr int kLeftFront = 0;
  static constexpr int kRightFront = 1;
  static constexpr int kLeftRear = 2;
  static constexpr int kRightRear = 3;

  void cmdCallback(const geometry_msgs::msg::Twist::ConstSharedPtr & msg)
  {
    // Convert body velocity m/s + rad/s directly to wheel joint rad/s.
    const double requested_linear =
      std::isfinite(msg->linear.x) ? msg->linear.x : 0.0;
    const double angular =
      std::isfinite(msg->angular.z) ? msg->angular.z : 0.0;
    const double linear = std::clamp(
      requested_linear, -max_speed_, max_speed_);
    double left = linear * wheel_scale_ - angular * turn_scale_;
    double right = linear * wheel_scale_ + angular * turn_scale_;

    // Also cap each wheel's ground-equivalent linear speed so turning cannot
    // push an outer wheel beyond the 3 m/s competition limit.
    const double max_wheel_speed =
      std::max(std::abs(left), std::abs(right)) * wheel_radius_;
    if (max_wheel_speed > max_speed_) {
      const double scale = max_speed_ / max_wheel_speed;
      left *= scale;
      right *= scale;
    }
    left_wheel_velocity_ = left;
    right_wheel_velocity_ = right;
    last_cmd_time_ = this->now();
  }

  void jointStateCallback(const sensor_msgs::msg::JointState::ConstSharedPtr & msg)
  {
    static constexpr const char * kJointNames[4] = {
      "left_front_wheel_joint",
      "right_front_wheel_joint",
      "left_rear_wheel_joint",
      "right_rear_wheel_joint",
    };

    if (!joint_indices_resolved_) {
      bool all_found = true;
      for (int joint = 0; joint < 4; ++joint) {
        if (joint_indices_[joint] >= 0) {
          continue;
        }
        joint_indices_[joint] = -1;
        for (size_t i = 0; i < msg->name.size(); ++i) {
          if (msg->name[i] == kJointNames[joint]) {
            joint_indices_[joint] = static_cast<int>(i);
            break;
          }
        }
        if (joint_indices_[joint] < 0) {
          all_found = false;
        }
      }
      joint_indices_resolved_ = all_found;
    }

    const size_t velocity_count = msg->velocity.size();
    for (int joint = 0; joint < 4; ++joint) {
      const int index = joint_indices_[joint];
      if (index >= 0 && static_cast<size_t>(index) < velocity_count) {
        wheel_velocities_[joint] = msg->velocity[index];
      }
    }

    if (!started_ && joint_indices_resolved_) {
      started_ = true;
      last_odom_time_ = this->now();
      timer_ = this->create_wall_timer(
        period_, std::bind(&AcornDriveNode::controlLoop, this));
      RCLCPP_INFO(this->get_logger(), "AcornDifferentialDriver started");
    }
  }

  void controlLoop()
  {
    const rclcpp::Time now = this->now();
    if ((now - last_cmd_time_) > rclcpp::Duration::from_seconds(timeout_)) {
      left_wheel_velocity_ = 0.0;
      right_wheel_velocity_ = 0.0;
    }

    publishWheelCommands();
    if (publish_odom_ || publish_tf_) {
      updateOdometry(now);
    }
  }

  void publishWheelCommands()
  {
    left_cmd_msg_.data = left_wheel_velocity_;
    right_cmd_msg_.data = right_wheel_velocity_;
    left_cmd_pub_->publish(left_cmd_msg_);
    left_rear_cmd_pub_->publish(left_cmd_msg_);
    right_cmd_pub_->publish(right_cmd_msg_);
    right_rear_cmd_pub_->publish(right_cmd_msg_);
  }

  void updateOdometry(const rclcpp::Time & current_time)
  {
    double dt = (current_time - last_odom_time_).seconds();
    last_odom_time_ = current_time;
    if (dt < 0.0) {
      dt = 0.0;
    }

    const double v_wheels_left =
      0.5 * (wheel_velocities_[kLeftFront] + wheel_velocities_[kLeftRear]);
    const double v_wheels_right =
      0.5 * (wheel_velocities_[kRightFront] + wheel_velocities_[kRightRear]);

    const double v_left = v_wheels_left * wheel_radius_;
    const double v_right = v_wheels_right * wheel_radius_;

    const double v_x = (v_left + v_right) * 0.5;
    const double v_theta =
      (v_right - v_left) / axis_length_ * turning_adaptation_;

    const double d_pl = v_left * dt;
    const double d_pr = v_right * dt;
    const double dtheta =
      (d_pr - d_pl) / axis_length_ * turning_adaptation_;
    const double hypothenuse = 0.5 * (d_pl + d_pr);

    x_ += hypothenuse * std::cos(theta_ + dtheta * 0.5);
    y_ += hypothenuse * std::sin(theta_ + dtheta * 0.5);
    theta_ += dtheta;

    if (theta_ > M_PI) {
      theta_ -= 2.0 * M_PI;
    }
    if (theta_ < -M_PI) {
      theta_ += 2.0 * M_PI;
    }

    const double half_theta = theta_ * 0.5;
    const double qz = std::sin(half_theta);
    const double qw = std::cos(half_theta);
    const rclcpp::Time stamp = current_time;

    odom_msg_.header.stamp = stamp;
    odom_msg_.pose.pose.position.x = x_;
    odom_msg_.pose.pose.position.y = y_;
    odom_msg_.pose.pose.position.z = 0.0;
    odom_msg_.pose.pose.orientation.x = 0.0;
    odom_msg_.pose.pose.orientation.y = 0.0;
    odom_msg_.pose.pose.orientation.z = qz;
    odom_msg_.pose.pose.orientation.w = qw;
    odom_msg_.twist.twist.linear.x = v_x;
    odom_msg_.twist.twist.linear.y = 0.0;
    odom_msg_.twist.twist.angular.z = v_theta;
    populateCovariance(v_x, v_theta);

    if (publish_odom_) {
      odom_pub_->publish(odom_msg_);
    }

    if (publish_tf_) {
      odom_tf_.header.stamp = stamp;
      odom_tf_.transform.translation.x = x_;
      odom_tf_.transform.translation.y = y_;
      odom_tf_.transform.translation.z = 0.0;
      odom_tf_.transform.rotation.z = qz;
      odom_tf_.transform.rotation.w = qw;
      odom_broadcaster_->sendTransform(odom_tf_);
    }
  }

  void populateCovariance(double v_x, double v_theta)
  {
    const bool stopped = std::fabs(v_x) <= 1e-8 && std::fabs(v_theta) <= 1e-8;

    if (stopped) {
      odom_msg_.twist.covariance[0] = 1e-12;
      odom_msg_.twist.covariance[35] = 1e-12;
      odom_msg_.twist.covariance[30] = 1e-12;
      odom_msg_.twist.covariance[5] = 1e-12;
    } else {
      odom_msg_.twist.covariance[0] = sigma_x_ * sigma_x_;
      odom_msg_.twist.covariance[35] = sigma_theta_ * sigma_theta_;
      odom_msg_.twist.covariance[30] = cov_x_theta_;
      odom_msg_.twist.covariance[5] = cov_x_theta_;
    }

    odom_msg_.twist.covariance[7] = DBL_MAX;
    odom_msg_.twist.covariance[14] = DBL_MAX;
    odom_msg_.twist.covariance[21] = DBL_MAX;
    odom_msg_.twist.covariance[28] = DBL_MAX;

    odom_msg_.pose.covariance = odom_msg_.twist.covariance;

    if (stopped) {
      odom_msg_.pose.covariance[7] = 1e-12;
      odom_msg_.pose.covariance[1] = 1e-12;
      odom_msg_.pose.covariance[6] = 1e-12;
      odom_msg_.pose.covariance[31] = 1e-12;
      odom_msg_.pose.covariance[11] = 1e-12;
    } else {
      odom_msg_.pose.covariance[7] =
        sigma_x_ * sigma_x_ * sigma_theta_ * sigma_theta_;
      odom_msg_.pose.covariance[1] = cov_x_y_;
      odom_msg_.pose.covariance[6] = cov_x_y_;
      odom_msg_.pose.covariance[31] = cov_y_theta_;
      odom_msg_.pose.covariance[11] = cov_y_theta_;
    }
  }

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr left_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr left_rear_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr right_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr right_rear_cmd_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> odom_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;

  std_msgs::msg::Float64 left_cmd_msg_;
  std_msgs::msg::Float64 right_cmd_msg_;
  nav_msgs::msg::Odometry odom_msg_;
  geometry_msgs::msg::TransformStamped odom_tf_;

  double timeout_{0.5};
  double max_speed_{kSpeedLimit};
  double axis_length_{0.4};
  double wheel_radius_{0.15};
  double turning_adaptation_{0.95};
  bool publish_odom_{true};
  bool publish_tf_{false};
  std::string odom_frame_id_{"odom"};
  std::string base_frame_id_{"base_link"};
  double sigma_x_{0.002};
  double sigma_theta_{0.017};
  double cov_x_y_{0.0};
  double cov_x_theta_{0.0};
  double cov_y_theta_{0.0};

  double wheel_scale_{1.0};
  double turn_scale_{1.0};
  double left_wheel_velocity_{0.0};
  double right_wheel_velocity_{0.0};
  double wheel_velocities_[4] = {0.0, 0.0, 0.0, 0.0};
  int joint_indices_[4] = {-1, -1, -1, -1};
  bool joint_indices_resolved_{false};
  bool started_{false};
  std::chrono::nanoseconds period_{0};

  rclcpp::Time last_cmd_time_;
  rclcpp::Time last_odom_time_;
  double x_{0.0};
  double y_{0.0};
  double theta_{0.0};
};

}  // namespace acorn

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<acorn::AcornDriveNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
