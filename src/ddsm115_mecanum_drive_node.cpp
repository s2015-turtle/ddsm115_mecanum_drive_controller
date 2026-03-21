#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>

#include "ddsm115_ros2_driver/msg/ddsm115_command.hpp"
#include "ddsm115_ros2_driver/msg/ddsm115_status.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/transform_broadcaster.h"

class Ddsm115MecanumDriveNode : public rclcpp::Node
{
public:
  Ddsm115MecanumDriveNode()
  : Node("ddsm115_mecanum_drive_node")
  {
    front_left_motor_id_ = declare_parameter<int>("front_left_motor_id", 1);
    front_right_motor_id_ = declare_parameter<int>("front_right_motor_id", 2);
    rear_left_motor_id_ = declare_parameter<int>("rear_left_motor_id", 3);
    rear_right_motor_id_ = declare_parameter<int>("rear_right_motor_id", 4);

    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.05);
    wheel_base_ = declare_parameter<double>("wheel_base", 0.30);
    track_width_ = declare_parameter<double>("track_width", 0.30);

    front_left_wheel_direction_ = declare_parameter<double>("front_left_wheel_direction", 1.0);
    front_right_wheel_direction_ = declare_parameter<double>("front_right_wheel_direction", 1.0);
    rear_left_wheel_direction_ = declare_parameter<double>("rear_left_wheel_direction", 1.0);
    rear_right_wheel_direction_ = declare_parameter<double>("rear_right_wheel_direction", 1.0);

    command_publish_rate_ = declare_parameter<double>("command_publish_rate", 20.0);
    command_timeout_ = declare_parameter<double>("command_timeout", 0.5);
    brake_on_timeout_ = declare_parameter<bool>("brake_on_timeout", false);
    velocity_low_pass_time_constant_ =
      declare_parameter<double>("velocity_low_pass_time_constant", 0.1);

    validate_parameters();

    // cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    //   "cmd_vel", 10,
    //   std::bind(&Ddsm115MecanumDriveNode::cmd_vel_callback, this, std::placeholders::_1));

    cmd_vel_stamped_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "cmd_vel", 10,
      std::bind(&Ddsm115MecanumDriveNode::cmd_vel_stamped_callback, this, std::placeholders::_1));


    front_left_status_sub_ = create_subscription<ddsm115_ros2_driver::msg::Ddsm115Status>(
      motor_topic(front_left_motor_id_, "status"), 10,
      std::bind(&Ddsm115MecanumDriveNode::front_left_status_callback, this, std::placeholders::_1));
    front_right_status_sub_ = create_subscription<ddsm115_ros2_driver::msg::Ddsm115Status>(
      motor_topic(front_right_motor_id_, "status"), 10,
      std::bind(&Ddsm115MecanumDriveNode::front_right_status_callback, this, std::placeholders::_1));
    rear_left_status_sub_ = create_subscription<ddsm115_ros2_driver::msg::Ddsm115Status>(
      motor_topic(rear_left_motor_id_, "status"), 10,
      std::bind(&Ddsm115MecanumDriveNode::rear_left_status_callback, this, std::placeholders::_1));
    rear_right_status_sub_ = create_subscription<ddsm115_ros2_driver::msg::Ddsm115Status>(
      motor_topic(rear_right_motor_id_, "status"), 10,
      std::bind(&Ddsm115MecanumDriveNode::rear_right_status_callback, this, std::placeholders::_1));

    front_left_command_pub_ = create_publisher<ddsm115_ros2_driver::msg::Ddsm115Command>(
      motor_topic(front_left_motor_id_, "command"), 10);
    front_right_command_pub_ = create_publisher<ddsm115_ros2_driver::msg::Ddsm115Command>(
      motor_topic(front_right_motor_id_, "command"), 10);
    rear_left_command_pub_ = create_publisher<ddsm115_ros2_driver::msg::Ddsm115Command>(
      motor_topic(rear_left_motor_id_, "command"), 10);
    rear_right_command_pub_ = create_publisher<ddsm115_ros2_driver::msg::Ddsm115Command>(
      motor_topic(rear_right_motor_id_, "command"), 10);

    current_twist_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("current_twist", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    wheel_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("wheel_states", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    last_cmd_time_ = now();
    last_odom_update_time_ = now();
    publish_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / command_publish_rate_),
      std::bind(&Ddsm115MecanumDriveNode::publish_command_and_state, this));

    RCLCPP_INFO(
      get_logger(),
      "Started mecanum controller with motors FL=%d FR=%d RL=%d RR=%d",
      front_left_motor_id_, front_right_motor_id_, rear_left_motor_id_, rear_right_motor_id_);
  }

private:
  struct WheelState
  {
    bool received{false};
    double position_deg{0.0};
    double current_a{0.0};
    uint8_t error_code{0};
    double estimated_velocity_rad_s{0.0};
    rclcpp::Time last_position_time{0, 0, RCL_ROS_TIME};
    double last_position_deg{0.0};
    bool has_previous_position{false};
  };

  static std::string motor_topic(int motor_id, const std::string & suffix)
  {
    return "motor_" + std::to_string(motor_id) + "/" + suffix;
  }

  void validate_parameters() const
  {
    if (wheel_radius_ <= 0.0) {
      throw std::runtime_error("wheel_radius must be > 0");
    }
    if (wheel_base_ <= 0.0) {
      throw std::runtime_error("wheel_base must be > 0");
    }
    if (track_width_ <= 0.0) {
      throw std::runtime_error("track_width must be > 0");
    }
    if (command_publish_rate_ <= 0.0) {
      throw std::runtime_error("command_publish_rate must be > 0");
    }
    if (velocity_low_pass_time_constant_ < 0.0) {
      throw std::runtime_error("velocity_low_pass_time_constant must be >= 0");
    }
    if (
      front_left_wheel_direction_ == 0.0 || front_right_wheel_direction_ == 0.0 ||
      rear_left_wheel_direction_ == 0.0 || rear_right_wheel_direction_ == 0.0)
    {
      throw std::runtime_error("wheel direction parameters must be non-zero");
    }
  }

  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_command_ = *msg;
    last_cmd_time_ = now();
  }

  void cmd_vel_stamped_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
  {
    last_command_ = msg->twist;
    last_cmd_time_ = msg->header.stamp;
  }

  void front_left_status_callback(const ddsm115_ros2_driver::msg::Ddsm115Status::SharedPtr msg)
  {
    update_wheel_state(*msg, now(), front_left_wheel_direction_, front_left_wheel_state_);
  }

  void front_right_status_callback(const ddsm115_ros2_driver::msg::Ddsm115Status::SharedPtr msg)
  {
    update_wheel_state(*msg, now(), front_right_wheel_direction_, front_right_wheel_state_);
  }

  void rear_left_status_callback(const ddsm115_ros2_driver::msg::Ddsm115Status::SharedPtr msg)
  {
    update_wheel_state(*msg, now(), rear_left_wheel_direction_, rear_left_wheel_state_);
  }

  void rear_right_status_callback(const ddsm115_ros2_driver::msg::Ddsm115Status::SharedPtr msg)
  {
    update_wheel_state(*msg, now(), rear_right_wheel_direction_, rear_right_wheel_state_);
  }

  void update_wheel_state(
    const ddsm115_ros2_driver::msg::Ddsm115Status & msg,
    const rclcpp::Time & sample_time,
    double wheel_direction,
    WheelState & state)
  {
    if (state.has_previous_position) {
      const double dt = (sample_time - state.last_position_time).seconds();
      if (dt > 0.0) {
        const double delta_deg = shortest_angular_distance_deg(state.last_position_deg, msg.position);
        const double raw_velocity_rad_s = -(deg_to_rad(delta_deg)) / dt * wheel_direction;
        state.estimated_velocity_rad_s = low_pass_filter(
          raw_velocity_rad_s,
          state.estimated_velocity_rad_s,
          dt,
          velocity_low_pass_time_constant_);
      }
    }

    state.received = true;
    state.position_deg = msg.position;
    state.current_a = msg.current;
    state.error_code = msg.error_code;
    state.last_position_deg = msg.position;
    state.last_position_time = sample_time;
    state.has_previous_position = true;
  }

  void publish_command_and_state()
  {
    const auto command = command_for_current_time();
    publish_motor_commands(command);
    publish_current_state();
  }

  geometry_msgs::msg::Twist command_for_current_time() const
  {
    const auto age = (now() - last_cmd_time_).seconds();
    if (age > command_timeout_) {
      return geometry_msgs::msg::Twist();
    }
    return last_command_;
  }

  void publish_motor_commands(const geometry_msgs::msg::Twist & twist)
  {
    const double k = 0.5 * (wheel_base_ + track_width_);
    const double vx = twist.linear.x;
    const double vy = twist.linear.y;
    const double wz = twist.angular.z;

    const double front_left_rpm = linear_to_motor_rpm(vx - vy - k * wz, front_left_wheel_direction_);
    const double front_right_rpm = linear_to_motor_rpm(vx + vy + k * wz, front_right_wheel_direction_);
    const double rear_left_rpm = linear_to_motor_rpm(vx + vy - k * wz, rear_left_wheel_direction_);
    const double rear_right_rpm = linear_to_motor_rpm(vx - vy + k * wz, rear_right_wheel_direction_);

    const bool command_is_zero = twist_is_zero(twist);
    publish_motor_command(front_left_command_pub_, front_left_rpm, command_is_zero);
    publish_motor_command(front_right_command_pub_, front_right_rpm, command_is_zero);
    publish_motor_command(rear_left_command_pub_, rear_left_rpm, command_is_zero);
    publish_motor_command(rear_right_command_pub_, rear_right_rpm, command_is_zero);
  }

  void publish_motor_command(
    const rclcpp::Publisher<ddsm115_ros2_driver::msg::Ddsm115Command>::SharedPtr & publisher,
    double rpm,
    bool command_is_zero) const
  {
    ddsm115_ros2_driver::msg::Ddsm115Command msg;
    msg.mode = ddsm115_ros2_driver::msg::Ddsm115Command::MODE_VELOCITY;
    msg.value = rpm;
    msg.brake_mode =
      (command_is_zero && brake_on_timeout_) ?
      ddsm115_ros2_driver::msg::Ddsm115Command::BRAKE_LOCK :
      ddsm115_ros2_driver::msg::Ddsm115Command::BRAKE_RELEASE;
    publisher->publish(msg);
  }

  void publish_current_state()
  {
    const bool has_all_wheel_feedback =
      front_left_wheel_state_.received && front_right_wheel_state_.received &&
      rear_left_wheel_state_.received && rear_right_wheel_state_.received;

    const double front_left_rad_s =
      has_all_wheel_feedback ? front_left_wheel_state_.estimated_velocity_rad_s : 0.0;
    const double front_right_rad_s =
      has_all_wheel_feedback ? front_right_wheel_state_.estimated_velocity_rad_s : 0.0;
    const double rear_left_rad_s =
      has_all_wheel_feedback ? rear_left_wheel_state_.estimated_velocity_rad_s : 0.0;
    const double rear_right_rad_s =
      has_all_wheel_feedback ? rear_right_wheel_state_.estimated_velocity_rad_s : 0.0;

    const double k = 0.5 * (wheel_base_ + track_width_);

    geometry_msgs::msg::TwistStamped twist_msg;
    twist_msg.header.stamp = now();
    twist_msg.header.frame_id = "base_link";
    twist_msg.twist.linear.x =
      wheel_radius_ * (front_left_rad_s + front_right_rad_s + rear_left_rad_s + rear_right_rad_s) /
      4.0;
    twist_msg.twist.linear.y =
      wheel_radius_ * (-front_left_rad_s + front_right_rad_s + rear_left_rad_s - rear_right_rad_s) /
      4.0;
    twist_msg.twist.angular.z =
      wheel_radius_ * (-front_left_rad_s + front_right_rad_s - rear_left_rad_s + rear_right_rad_s) /
      (4.0 * k);
    current_twist_pub_->publish(twist_msg);
    publish_odom(twist_msg);

    if (!has_all_wheel_feedback) {
      return;
    }

    sensor_msgs::msg::JointState joint_state_msg;
    joint_state_msg.header = twist_msg.header;
    joint_state_msg.name = {"front_left_wheel", "front_right_wheel", "rear_left_wheel", "rear_right_wheel"};
    joint_state_msg.velocity = {front_left_rad_s, front_right_rad_s, rear_left_rad_s, rear_right_rad_s};
    joint_state_msg.position = {
      deg_to_rad(front_left_wheel_state_.position_deg) * front_left_wheel_direction_,
      deg_to_rad(front_right_wheel_state_.position_deg) * front_right_wheel_direction_,
      deg_to_rad(rear_left_wheel_state_.position_deg) * rear_left_wheel_direction_,
      deg_to_rad(rear_right_wheel_state_.position_deg) * rear_right_wheel_direction_
    };
    joint_state_msg.effort = {
      front_left_wheel_state_.current_a,
      front_right_wheel_state_.current_a,
      rear_left_wheel_state_.current_a,
      rear_right_wheel_state_.current_a
    };
    wheel_state_pub_->publish(joint_state_msg);
  }

  double linear_to_motor_rpm(double wheel_linear_mps, double wheel_direction) const
  {
    const double wheel_rad_s = wheel_linear_mps / wheel_radius_;
    return wheel_rad_s * wheel_direction * 60.0 / (2.0 * std::numbers::pi);
  }

  static double deg_to_rad(double degrees)
  {
    return degrees * std::numbers::pi / 180.0;
  }

  static double shortest_angular_distance_deg(double from_deg, double to_deg)
  {
    double delta_deg = std::fmod(to_deg - from_deg, 360.0);
    if (delta_deg > 180.0) {
      delta_deg -= 360.0;
    } else if (delta_deg < -180.0) {
      delta_deg += 360.0;
    }
    return delta_deg;
  }

  static double low_pass_filter(double input, double previous_output, double dt, double time_constant)
  {
    if (time_constant <= 0.0) {
      return input;
    }

    const double alpha = dt / (time_constant + dt);
    return alpha * input + (1.0 - alpha) * previous_output;
  }

  void publish_odom(const geometry_msgs::msg::TwistStamped & twist_msg)
  {
    const rclcpp::Time current_time = twist_msg.header.stamp;
    const double dt = (current_time - last_odom_update_time_).seconds();
    if (dt > 0.0) {
      const double vx = twist_msg.twist.linear.x;
      const double vy = twist_msg.twist.linear.y;
      const double wz = twist_msg.twist.angular.z;

      const double cos_yaw = std::cos(odom_yaw_);
      const double sin_yaw = std::sin(odom_yaw_);

      odom_x_ += (vx * cos_yaw - vy * sin_yaw) * dt;
      odom_y_ += (vx * sin_yaw + vy * cos_yaw) * dt;
      odom_yaw_ += wz * dt;
    }
    last_odom_update_time_ = current_time;

    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = current_time;
    odom_msg.header.frame_id = "odom";
    odom_msg.child_frame_id = "base_link";
    odom_msg.pose.pose.position.x = odom_x_;
    odom_msg.pose.pose.position.y = odom_y_;
    odom_msg.pose.pose.orientation.z = std::sin(odom_yaw_ * 0.5);
    odom_msg.pose.pose.orientation.w = std::cos(odom_yaw_ * 0.5);
    odom_msg.twist.twist = twist_msg.twist;
    odom_pub_->publish(odom_msg);

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header = odom_msg.header;
    tf_msg.child_frame_id = odom_msg.child_frame_id;
    tf_msg.transform.translation.x = odom_x_;
    tf_msg.transform.translation.y = odom_y_;
    tf_msg.transform.rotation = odom_msg.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf_msg);
  }

  static bool twist_is_zero(const geometry_msgs::msg::Twist & twist)
  {
    constexpr double epsilon = 1e-9;
    return
      std::abs(twist.linear.x) < epsilon &&
      std::abs(twist.linear.y) < epsilon &&
      std::abs(twist.angular.z) < epsilon;
  }

  int front_left_motor_id_;
  int front_right_motor_id_;
  int rear_left_motor_id_;
  int rear_right_motor_id_;
  double wheel_radius_;
  double wheel_base_;
  double track_width_;
  double front_left_wheel_direction_;
  double front_right_wheel_direction_;
  double rear_left_wheel_direction_;
  double rear_right_wheel_direction_;
  double command_publish_rate_;
  double command_timeout_;
  bool brake_on_timeout_;
  double velocity_low_pass_time_constant_;

  geometry_msgs::msg::Twist last_command_;
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_odom_update_time_{0, 0, RCL_ROS_TIME};
  double odom_x_{0.0};
  double odom_y_{0.0};
  double odom_yaw_{0.0};
  WheelState front_left_wheel_state_;
  WheelState front_right_wheel_state_;
  WheelState rear_left_wheel_state_;
  WheelState rear_right_wheel_state_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_stamped_sub_;
  rclcpp::Subscription<ddsm115_ros2_driver::msg::Ddsm115Status>::SharedPtr front_left_status_sub_;
  rclcpp::Subscription<ddsm115_ros2_driver::msg::Ddsm115Status>::SharedPtr front_right_status_sub_;
  rclcpp::Subscription<ddsm115_ros2_driver::msg::Ddsm115Status>::SharedPtr rear_left_status_sub_;
  rclcpp::Subscription<ddsm115_ros2_driver::msg::Ddsm115Status>::SharedPtr rear_right_status_sub_;
  rclcpp::Publisher<ddsm115_ros2_driver::msg::Ddsm115Command>::SharedPtr front_left_command_pub_;
  rclcpp::Publisher<ddsm115_ros2_driver::msg::Ddsm115Command>::SharedPtr front_right_command_pub_;
  rclcpp::Publisher<ddsm115_ros2_driver::msg::Ddsm115Command>::SharedPtr rear_left_command_pub_;
  rclcpp::Publisher<ddsm115_ros2_driver::msg::Ddsm115Command>::SharedPtr rear_right_command_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr current_twist_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr wheel_state_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Ddsm115MecanumDriveNode>());
  rclcpp::shutdown();
  return 0;
}
