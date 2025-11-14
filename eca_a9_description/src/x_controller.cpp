#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp>
#include <chrono>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/transform_datatypes.h>

using namespace std::chrono_literals;

class SubmarineControlNode : public rclcpp::Node
{
public:
  SubmarineControlNode() : Node("submarine_control_node")
  {
    this->declare_parameter<double>("target_pitch", 0.349);
    this->declare_parameter<double>("pitch_tolerance", 0.01);
    this->declare_parameter<double>("burst_rpm", 900.0);
    this->declare_parameter<double>("final_rpm", 700.0);
    this->declare_parameter<double>("burst_interval", 1.0);
    this->declare_parameter<double>("reference_depth", -30.0);
    this->declare_parameter<double>("depth_hold_distance", 10.0);
    this->declare_parameter<double>("depth_kp", 0.5);
    this->declare_parameter<double>("fin_limit", 0.785398);
    this->declare_parameter<double>("max_thrust", 1200.0);
    this->declare_parameter<double>("thruster_gain", 10.0);
    this->declare_parameter<double>("pitch_gain", 3.0);
    this->declare_parameter<double>("yaw_gain", 3.0);
    this->declare_parameter<double>("kp", 100.0);
    this->declare_parameter<double>("ki", 5.0);
    this->declare_parameter<double>("kd", 10.0);

    target_pitch_ = this->get_parameter("target_pitch").as_double();
    pitch_tolerance_ = this->get_parameter("pitch_tolerance").as_double();
    burst_rpm_ = this->get_parameter("burst_rpm").as_double();
    final_rpm_ = this->get_parameter("final_rpm").as_double();
    burst_interval_ = this->get_parameter("burst_interval").as_double();
    reference_depth_ = this->get_parameter("reference_depth").as_double();
    depth_hold_distance_ = this->get_parameter("depth_hold_distance").as_double();
    depth_kp_ = this->get_parameter("depth_kp").as_double();
    fin_limit_ = this->get_parameter("fin_limit").as_double();
    max_thrust_ = this->get_parameter("max_thrust").as_double();
    thruster_gain_ = this->get_parameter("thruster_gain").as_double();
    pitch_gain_ = this->get_parameter("pitch_gain").as_double();
    yaw_gain_ = this->get_parameter("yaw_gain").as_double();
    kp_ = this->get_parameter("kp").as_double();
    ki_ = this->get_parameter("ki").as_double();
    kd_ = this->get_parameter("kd").as_double();

    current_thruster_rpm_ = 400.0;

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, std::bind(&SubmarineControlNode::cmdVelCallback, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/eca_a9/odometry", 10, std::bind(&SubmarineControlNode::odomCallback, this, std::placeholders::_1));

    thruster_pub_ = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
      "/eca_sub/thrusters/id_0/input", 10);

    for (int i = 0; i < 4; ++i)
      fin_pubs_.push_back(this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
        "/eca_sub/fins/id_" + std::to_string(i) + "/input", 10));

    control_timer_ = this->create_wall_timer(100ms, std::bind(&SubmarineControlNode::controlLoop, this));
    last_burst_time_ = this->now();
  }

private:
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    target_speed_ = msg->linear.x;
    pitch_cmd_ = msg->angular.y;
    yaw_cmd_ = msg->angular.z;
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    current_speed_ = msg->twist.twist.linear.x;
    current_depth_ = msg->pose.pose.position.z;
    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    current_pitch_ = pitch;
    current_yaw_ = yaw;
    RCLCPP_INFO(this->get_logger(),"speed: %.2f depth: %.2f pitch: %.2f", current_speed_, current_depth_, current_pitch_);
  }

  void controlLoop()
  {
    if (!depth_mode_done_)
    {
      depthControlPhase();
      if (std::abs(current_depth_ - reference_depth_) <= 1.0) depth_mode_done_ = true;
    }
    else
    {
      cmdVelPhase();
    }
  }

  void depthControlPhase()
  {
    double pitch_error = target_pitch_ - current_pitch_;
    double now_sec = (this->now() - last_burst_time_).seconds();

    if (!pitch_reached_)
    {
      if (std::abs(pitch_error) > pitch_tolerance_)
      {
        if (fin_values_.empty()) fin_values_ = {0.0, 0.6, -0.6, 0.0};
        if (now_sec >= burst_interval_)
        {
          publishThruster(burst_rpm_);
          last_burst_time_ = this->now();
          current_thruster_rpm_ = burst_rpm_;
        }
      }
      else
      {
        pitch_reached_ = true;
        if (fin_values_.empty()) fin_values_ = {0.0, 0.6, -0.6, 0.0};
        publishFins();
        publishThruster(final_rpm_);
        current_thruster_rpm_ = final_rpm_;
      }
    }

    bool depth_close = std::abs(current_depth_ - reference_depth_) <= depth_hold_distance_;
    if (depth_close && !approaching_depth_)
    {
      approaching_depth_ = true;
      publishThruster(400.0);
      current_thruster_rpm_ = 400.0;
    }

    if (approaching_depth_)
    {
      double depth_error = reference_depth_ - current_depth_;
      double depth_control = depth_kp_ * depth_error;
      if (depth_control > fin_limit_) depth_control = fin_limit_;
      if (depth_control < -fin_limit_) depth_control = -fin_limit_;
      if (fin_values_.empty()) fin_values_ = {0.0, 0.6, -0.6, 0.0};
      std::vector<double> adjusted = fin_values_;
      adjusted[0] = std::clamp(fin_values_[0] + depth_control * 0.5, -fin_limit_, fin_limit_);
      adjusted[1] = std::clamp(fin_values_[1] + depth_control * 1.0, -fin_limit_, fin_limit_);
      adjusted[2] = std::clamp(fin_values_[2] - depth_control * 1.0, -fin_limit_, fin_limit_);
      adjusted[3] = std::clamp(fin_values_[3] - depth_control * 0.5, -fin_limit_, fin_limit_);
      for (size_t i = 0; i < fin_pubs_.size(); ++i)
      {
        uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_msg;
        fin_msg.data = adjusted[i];
        fin_msg.header.stamp = this->now();
        fin_pubs_[i]->publish(fin_msg);
      }
    }
    maintainThrusterPublish();
  }

  void cmdVelPhase()
  {
    double error = target_speed_ - current_speed_;
    double dt = 0.1;
    integral_ += error * dt;
    double derivative = (error - prev_error_) / dt;
    double pid_output = kp_ * error + ki_ * integral_ + kd_ * derivative;
    prev_error_ = error;

    uuv_gazebo_ros_plugins_msgs::msg::FloatStamped thruster_msg;
    thruster_msg.data = std::clamp(pid_output * thruster_gain_, -max_thrust_, max_thrust_);
    thruster_msg.header.stamp = this->now();
    thruster_pub_->publish(thruster_msg);

    std::vector<double> fin_angles = {
      pitch_gain_ * pitch_cmd_ - yaw_gain_ * yaw_cmd_,
      pitch_gain_ * pitch_cmd_ + yaw_gain_ * yaw_cmd_,
      -pitch_gain_ * pitch_cmd_ + yaw_gain_ * yaw_cmd_,
      -pitch_gain_ * pitch_cmd_ - yaw_gain_ * yaw_cmd_
    };

    for (size_t i = 0; i < fin_angles.size(); ++i)
    {
      uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_msg;
      fin_msg.data = std::clamp(fin_angles[i], -fin_limit_, fin_limit_);
      fin_msg.header.stamp = this->now();
      fin_pubs_[i]->publish(fin_msg);
    }
  }

  void publishFins()
  {
    for (size_t i = 0; i < fin_pubs_.size(); ++i)
    {
      uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_msg;
      fin_msg.data = std::clamp(fin_values_[i], -fin_limit_, fin_limit_);
      fin_msg.header.stamp = this->now();
      fin_pubs_[i]->publish(fin_msg);
    }
  }

  void publishThruster(double rpm)
  {
    uuv_gazebo_ros_plugins_msgs::msg::FloatStamped msg;
    msg.data = rpm;
    msg.header.stamp = this->now();
    thruster_pub_->publish(msg);
  }

  void maintainThrusterPublish()
  {
    uuv_gazebo_ros_plugins_msgs::msg::FloatStamped msg;
    msg.data = current_thruster_rpm_;
    msg.header.stamp = this->now();
    thruster_pub_->publish(msg);
  }

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr thruster_pub_;
  std::vector<rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr> fin_pubs_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::Time last_burst_time_;

  double target_pitch_, pitch_tolerance_, burst_rpm_, final_rpm_, burst_interval_;
  double reference_depth_, depth_hold_distance_, depth_kp_, fin_limit_;
  double max_thrust_, thruster_gain_, pitch_gain_, yaw_gain_, kp_, ki_, kd_;
  double current_pitch_ = 0.0, current_depth_ = 0.0, current_yaw_ = 0.0;
  double current_speed_ = 0.0, target_speed_ = 0.0;
  double pitch_cmd_ = 0.0, yaw_cmd_ = 0.0;
  double prev_error_ = 0.0, integral_ = 0.0;
  double current_thruster_rpm_;
  std::vector<double> fin_values_;
  bool pitch_reached_ = false;
  bool approaching_depth_ = false;
  bool depth_mode_done_ = false;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SubmarineControlNode>());
  rclcpp::shutdown();
  return 0;
}
