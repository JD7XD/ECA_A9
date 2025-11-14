#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/transform_datatypes.h>

class CrossedFinControlNode : public rclcpp::Node
{
public:
  CrossedFinControlNode() : Node("crossed_fin_control_node")
  {
    this->declare_parameter<double>("max_thrust", 900.0);
    this->declare_parameter<double>("thruster_gain", 0.8);
    this->declare_parameter<double>("fin_limit", 0.785398);
    this->declare_parameter<double>("pitch_gain", 3.0);
    this->declare_parameter<double>("yaw_gain", 3.0);

    max_thrust_ = this->get_parameter("max_thrust").as_double();
    thruster_gain_ = this->get_parameter("thruster_gain").as_double();
    fin_limit_ = this->get_parameter("fin_limit").as_double();
    pitch_gain_ = this->get_parameter("pitch_gain").as_double();
    yaw_gain_ = this->get_parameter("yaw_gain").as_double();

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, std::bind(&CrossedFinControlNode::cmdVelCallback, this, std::placeholders::_1));

    thruster_pub_ = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
      "/eca_sub/thrusters/id_0/input", 10);

    for (int i = 0; i < 4; ++i)
    {
      fin_pubs_.push_back(this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
        "/eca_sub/fins/id_" + std::to_string(i) + "/input", 10));
    }
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("/eca_a9/odometry", 10, std::bind(&CrossedFinControlNode::odom_callback, this, std::placeholders::_1));

  }

private:
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    current_speed_x_ = msg->twist.twist.linear.x;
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
    RCLCPP_INFO(this->get_logger(),"speed: %.2f depth: %.2f pitch: %.2f yaw: %.2f",current_speed_x_, current_depth_, current_pitch_, current_yaw_);
  }

  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    double surge_cmd = msg->linear.x;
    double pitch_cmd = msg->angular.y;
    double yaw_cmd = msg->angular.z;
    
    uuv_gazebo_ros_plugins_msgs::msg::FloatStamped thruster_msg;
    thruster_msg.data = std::clamp(surge_cmd * max_thrust_ * thruster_gain_, -max_thrust_, max_thrust_);
    thruster_msg.header.stamp = this->now();
    thruster_pub_->publish(thruster_msg);

    std::vector<double> fin_angles = {
      pitch_gain_ * pitch_cmd - yaw_gain_ * yaw_cmd,
      pitch_gain_ * pitch_cmd + yaw_gain_ * yaw_cmd,
      -pitch_gain_ * pitch_cmd + yaw_gain_ * yaw_cmd,
      -pitch_gain_ * pitch_cmd - yaw_gain_ * yaw_cmd
    };

    for (size_t i = 0; i < fin_angles.size(); ++i)
    {
      uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_msg;
      fin_msg.data = std::clamp(fin_angles[i], -fin_limit_, fin_limit_);
      fin_msg.header.stamp = this->now();
      fin_pubs_[i]->publish(fin_msg);
    }
  }

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr thruster_pub_;
  std::vector<rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr> fin_pubs_;

  double max_thrust_, thruster_gain_, fin_limit_, pitch_gain_, yaw_gain_;
  double current_depth_, current_pitch_, current_yaw_;
  double current_speed_x_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CrossedFinControlNode>());
  rclcpp::shutdown();
  return 0;
}

















//
// #include <angles/angles.h>
// #include <math.h>
// #include <stdio.h>
// #include <tf2/LinearMath/Matrix3x3.h>
// #include <tf2/LinearMath/Quaternion.h>
// #include <tf2/transform_datatypes.h>
// #include <cstdlib>
// #include <functional>
// #include <iostream>
// #include "nav2_vehicle_control/srv/pitch_control.hpp"
// #include "nav_msgs/msg/odometry.hpp"
// #include "geometry_msgs/msg/twist.hpp"
// #include "rclcpp/rclcpp.hpp"
// #include <uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp>

// using std::placeholders::_1;
// rclcpp::Time start;

// class VehicleControl : public rclcpp::Node {
// public:
//   VehicleControl() : Node("vehicle_control_node") {
//     thruster_pub = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/thrusters/id_0/input", 10);
//     fin_0_pub = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_0/input", 10);
//     fin_1_pub = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_1/input", 10);
//     fin_2_pub = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_2/input", 10);
//     fin_3_pub = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_3/input", 10);

//     cmdvel_sub_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
//     rclcpp::SubscriptionOptions cmdvel_options;
//     cmdvel_options.callback_group = cmdvel_sub_cb_group;

//     odom_sub = this->create_subscription<nav_msgs::msg::Odometry>("/eca_a9/odometry", 1, std::bind(&VehicleControl::odom_callback, this, _1));
//     cmd_vel_sub = this->create_subscription<geometry_msgs::msg::Twist>("/eca_a9/cmd_vel", 1, std::bind(&VehicleControl::cmd_vel_callback, this, _1), cmdvel_options);

//     pub_timer = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&VehicleControl::pub_cb, this));

//     pitch_control_service = create_service<nav2_vehicle_control::srv::PitchControl>("pitch_control", std::bind(&VehicleControl::pitch_control, this, std::placeholders::_1, std::placeholders::_2));

//     this->declare_parameter("surfacing_diving", false);
//     surfacing_diving_ = this->get_parameter("surfacing_diving").as_bool();
//     this->declare_parameter("reference_depth", -35.0);
//     ref_depth = this->get_parameter("reference_depth").as_double();
//     this->declare_parameter("surfacing_interval", 21600.0);
//     surfacing_interval = this->get_parameter("surfacing_interval").as_double();
//     this->declare_parameter("diving_delay", 900.0);
//     diving_delay = this->get_parameter("diving_delay").as_double();
//     this->declare_parameter("diving_reference_depth", -100.0);
//     diving_reference_depth = this->get_parameter("diving_reference_depth").as_double();
//     this->declare_parameter("surfacing_reference_depth", -100.0);
//     surfacing_reference_depth = this->get_parameter("surfacing_reference_depth").as_double();

//     start = this->now();
//     RCLCPP_INFO(this->get_logger(), "Surfacing Diving enabled %d Reference Depth %f Surfacing Interval %f Diving Delay %f", surfacing_diving_, ref_depth, surfacing_interval, diving_delay);
//     if (surfacing_diving_) {
//       RCLCPP_INFO(this->get_logger(), "Diving Reference Depth %f Surfacing Reference Depth %f", diving_reference_depth, surfacing_reference_depth);
//     }
//     curr_vx = curr_vy = curr_vz = 0.0;
//     curr_roll_rate = curr_pitch_rate = curr_yaw_rate = 0.0;
//     curr_x = curr_y = curr_z = 0.0;
//     curr_roll = curr_pitch = curr_yaw = 0.0;
//     v = 3.0;
//     cmd_w = 0.0;
//     curr_v = curr_w = w = 0.0;
//     pre_error_v = 0.0;
//     diving_depth_reached = false;
//     surfacing_depth_reached = false;
//     time_reset = false;
//   }

// private:
//   void pitch_control(const std::shared_ptr<nav2_vehicle_control::srv::PitchControl::Request> request,
//                      std::shared_ptr<nav2_vehicle_control::srv::PitchControl::Response> response) {
//     ref_depth = request->pitch_value;
//     response->success = true;
//   }

//   void odom_callback(const nav_msgs::msg::Odometry::SharedPtr odom) {
//     curr_vx = odom->twist.twist.linear.x;
//     curr_vy = odom->twist.twist.linear.y;
//     curr_vz = odom->twist.twist.linear.z;
//     curr_roll_rate = odom->twist.twist.angular.x;
//     curr_pitch_rate = odom->twist.twist.angular.y;
//     curr_yaw_rate = odom->twist.twist.angular.z;
//     curr_x = odom->pose.pose.position.x;
//     curr_y = odom->pose.pose.position.y;
//     curr_z = odom->pose.pose.position.z;
//     auto q = tf2::Quaternion(odom->pose.pose.orientation.x, odom->pose.pose.orientation.y, odom->pose.pose.orientation.z, odom->pose.pose.orientation.w);
//     tf2::Matrix3x3(q).getRPY(curr_roll, curr_pitch, curr_yaw);
//   }

//   void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr cmd_vel) {
//     v = cmd_vel->linear.x;
//     cmd_w = cmd_vel->angular.z;
//     if (v < 1.8) v = 1.8;
//     else v = cmd_vel->linear.x;
//   }

//   void pub_cb() {
//     double curr_x_sname = curr_x;
//     double curr_y_sname = -curr_y;
//     double curr_z_sname = -curr_z;
//     double curr_roll_sname = curr_roll;
//     double curr_pitch_sname = -curr_pitch;
//     double curr_yaw_sname = -curr_yaw;
//     double curr_roll_rate_sname = curr_roll_rate;
//     double curr_pitch_rate_sname = -curr_pitch_rate;
//     double curr_yaw_rate_sname = -curr_yaw_rate;

//     double depth_error, depth_gain = 0.05, pitch_rate_gain = 0.6, pitch_gain = 12.0, pitch_ref, pitch_error, pitch_cmd;
//     error_v = v - curr_v;
//     double thruster_coeff = (2 * M_PI * 260.0 / 60.0) / 2.5;
//     double kp_v = 2.0;
//     double thruster_cmd_raw = (v * thruster_coeff + kp_v * error_v);
//     thruster = std::max(0.0, thruster_cmd_raw);

//     RCLCPP_INFO_STREAM_ONCE(this->get_logger(), "Current Depth " << curr_z);

//     if (surfacing_diving_) {
//       if (!diving_depth_reached && !surfacing_depth_reached) {
//         ref_depth = diving_reference_depth;
//         start = this->now();
//         diving_depth_reached = true;
//         RCLCPP_INFO(this->get_logger(), "DIVING");
//       }
//       if (diving_depth_reached && std::abs(curr_z - diving_reference_depth) < 2.0 && !time_reset) {
//         RCLCPP_INFO(this->get_logger(), "REACHED DIVING DEPTH");
//         start = this->now();
//         time_reset = true;
//       }
//       if (surfacing_depth_reached && std::abs(curr_z - surfacing_reference_depth) < 2.0 && !time_reset) {
//         RCLCPP_INFO(this->get_logger(), "REACHED SURFACING DEPTH");
//         start = this->now();
//         time_reset = true;
//       }
//       if (diving_depth_reached && (this->now().seconds() - start.seconds()) > surfacing_interval && time_reset) {
//         ref_depth = surfacing_reference_depth;
//         start = this->now();
//         diving_depth_reached = false;
//         surfacing_depth_reached = true;
//         time_reset = false;
//         RCLCPP_INFO(this->get_logger(), "SURFACING");
//       }
//       if (surfacing_depth_reached && (this->now().seconds() - start.seconds()) > diving_delay && time_reset) {
//         ref_depth = diving_reference_depth;
//         start = this->now();
//         diving_depth_reached = true;
//         surfacing_depth_reached = false;
//         time_reset = false;
//         RCLCPP_INFO(this->get_logger(), "DIVING");
//       }
//     }

//     depth_error = ref_depth - curr_z;
//     pitch_ref = depth_error * depth_gain;
//     if (pitch_ref > 0.3) pitch_ref = 0.3;
//     if (pitch_ref < -0.3) pitch_ref = -0.3;
//     pitch_error = pitch_ref - curr_pitch_sname - curr_pitch_rate_sname * pitch_rate_gain;
//     pitch_error = std::min(0.36, std::max(pitch_error, -0.36));
//     pitch_cmd = -pitch_gain * pitch_error;
//     pitch_cmd = std::min(0.36, std::max(pitch_cmd, -0.36));

//     double roll_ref = 0.0, roll_rate_gain = 0.03, roll_gain = 0.06, roll_error, roll_cmd;
//     roll_error = roll_ref - curr_roll_sname - curr_roll_rate_sname * roll_rate_gain;
//     roll_cmd = roll_gain * roll_error;
//     roll_cmd = std::min(0.36, std::max(roll_cmd, -0.36));

//     static double yaw_rate_gain = 0.5, yaw_gain = 6.0, yaw_cmd, yaw_error, yaw_rate_error, yaw_rate_error_integ = 0.0;
//     double yaw_rate_ref_sname, yaw_rate_change;
//     static double prev_yaw_rate_ref_sname;
//     yaw_rate_ref_sname = -cmd_w;
//     yaw_rate_change = yaw_rate_ref_sname - prev_yaw_rate_ref_sname;
//     if ((yaw_rate_change * yaw_rate_ref_sname) < 0.0) yaw_rate_error_integ = 0.0;
//     yaw_rate_error = yaw_rate_ref_sname - curr_yaw_rate_sname;
//     yaw_rate_error_integ += yaw_rate_error;
//     yaw_cmd = -(12.0 * yaw_rate_error + 2.0 * yaw_rate_error_integ);
//     yaw_cmd = std::min(0.36, std::max(yaw_cmd, -0.36));
//     prev_yaw_rate_ref_sname = yaw_rate_ref_sname;

//     fin_0 = roll_cmd + pitch_cmd - yaw_cmd;
//     fin_1 = roll_cmd + pitch_cmd + yaw_cmd;
//     fin_2 = roll_cmd - pitch_cmd + yaw_cmd;
//     fin_3 = roll_cmd - pitch_cmd - yaw_cmd;

//     if ((fabs(fin_0) > 0.36) || (fabs(fin_1) > 0.36) || (fabs(fin_2) > 0.36) || (fabs(fin_3) > 0.36)) {
//       yaw_rate_error_integ -= yaw_rate_error;
//     }

//     fin_0 = std::min(0.36, std::max(fin_0, -0.36));
//     fin_1 = std::min(0.36, std::max(fin_1, -0.36));
//     fin_2 = std::min(0.36, std::max(fin_2, -0.36));
//     fin_3 = std::min(0.36, std::max(fin_3, -0.36));

//     rclcpp::Time time = this->get_clock()->now();
//     thruster_input.header.stamp = time;
//     thruster_input.data = thruster;
//     thruster_pub->publish(thruster_input);

//     fin_0_input.header.stamp = time;
//     fin_0_input.header.frame_id = "eca_a9/fin0";
//     fin_0_input.data = fin_0;
//     fin_0_pub->publish(fin_0_input);

//     fin_1_input.header.stamp = time;
//     fin_1_input.header.frame_id = "eca_a9/fin1";
//     fin_1_input.data = fin_1;
//     fin_1_pub->publish(fin_1_input);

//     fin_2_input.header.stamp = time;
//     fin_2_input.header.frame_id = "eca_a9/fin2";
//     fin_2_input.data = fin_2;
//     fin_2_pub->publish(fin_2_input);

//     fin_3_input.header.stamp = time;
//     fin_3_input.header.frame_id = "eca_a9/fin3";
//     fin_3_input.data = fin_3;
//     fin_3_pub->publish(fin_3_input);
//   }

//   rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
//   rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
//   rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr thruster_pub;
//   rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr fin_0_pub;
//   rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr fin_1_pub;
//   rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr fin_2_pub;
//   rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr fin_3_pub;

//   rclcpp::CallbackGroup::SharedPtr cmdvel_sub_cb_group;
//   rclcpp::TimerBase::SharedPtr pub_timer;

//   rclcpp::Service<nav2_vehicle_control::srv::PitchControl>::SharedPtr pitch_control_service;

//   double curr_vx, curr_vy, curr_vz, curr_roll_rate, curr_pitch_rate, curr_yaw_rate, curr_x, curr_y, curr_z, curr_roll, curr_pitch, curr_yaw;
//   double v, cmd_w, curr_v, curr_w, w, error_v, error_v_dot, pre_error_v, error_w, thruster, fin, fin_0, fin_1, fin_2, fin_3;
//   rclcpp::Time currentTime;
//   double ref_depth;
//   float diving_delay, surfacing_interval;
//   float diving_reference_depth, surfacing_reference_depth;
//   bool surfacing_diving_, diving_depth_reached, surfacing_depth_reached, time_reset;
//   uuv_gazebo_ros_plugins_msgs::msg::FloatStamped thruster_input;
//   uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_0_input;
//   uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_1_input;
//   uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_2_input;
//   uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_3_input;
// };

// int main(int argc, char* argv[]) {
//   rclcpp::init(argc, argv);
//   start = rclcpp::Clock().now();
//   auto node = std::make_shared<VehicleControl>();
//   rclcpp::executors::MultiThreadedExecutor executor;
//   executor.add_node(node);
//   executor.spin();
//   rclcpp::shutdown();
//   return 0;
// }



// #include <rclcpp/rclcpp.hpp>
// #include <geometry_msgs/msg/twist.hpp>
// #include <nav_msgs/msg/odometry.hpp>
// #include <uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp>
// #include <tf2/LinearMath/Quaternion.h>
// #include <tf2/LinearMath/Matrix3x3.h>
// #include <vector>
// #include <string>
// #include <algorithm>
// #include <cmath>

// using namespace std::chrono_literals;

// class CrossedFinControlNode : public rclcpp::Node
// {
// public:
//   CrossedFinControlNode() : Node("crossed_fin_control_node")
//   {
//     this->declare_parameter<double>("max_thrust", 1200.0);
//     this->declare_parameter<double>("thruster_gain", 10.0);
//     this->declare_parameter<double>("fin_limit", 0.785398);
//     this->declare_parameter<double>("pitch_gain", 3.0);
//     this->declare_parameter<double>("yaw_gain", 3.0);
//     this->declare_parameter<double>("reference_depth", -20.0);
//     this->declare_parameter<double>("depth_kp", 0.5);
//     this->declare_parameter<double>("depth_hold_distance", 10.0);
//     this->declare_parameter<double>("speed_to_rpm", 1000.0);
//     this->declare_parameter<double>("rpm_ramp_rate", 200.0);
//     this->declare_parameter<double>("roll_gain", 2.5);

//     max_thrust_ = this->get_parameter("max_thrust").as_double();
//     thruster_gain_ = this->get_parameter("thruster_gain").as_double();
//     fin_limit_ = this->get_parameter("fin_limit").as_double();
//     pitch_gain_ = this->get_parameter("pitch_gain").as_double();
//     yaw_gain_ = this->get_parameter("yaw_gain").as_double();
//     reference_depth_ = this->get_parameter("reference_depth").as_double();
//     depth_kp_ = this->get_parameter("depth_kp").as_double();
//     depth_hold_distance_ = this->get_parameter("depth_hold_distance").as_double();
//     speed_to_rpm_ = this->get_parameter("speed_to_rpm").as_double();
//     rpm_ramp_rate_ = this->get_parameter("rpm_ramp_rate").as_double();
//     roll_gain_ = this->get_parameter("roll_gain").as_double();

//     cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
//         "/cmd_vel", 10, std::bind(&CrossedFinControlNode::cmdVelCallback, this, std::placeholders::_1));

//     odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
//         "/eca_a9/odometry", 10, std::bind(&CrossedFinControlNode::odomCallback, this, std::placeholders::_1));

//     thruster_pub_ = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
//         "/eca_sub/thrusters/id_0/input", 10);

//     for (int i = 0; i < 4; ++i)
//       fin_pubs_.push_back(this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
//           "/eca_sub/fins/id_" + std::to_string(i) + "/input", 10));

//     control_timer_ = this->create_wall_timer(100ms, std::bind(&CrossedFinControlNode::controlLoop, this));

//     current_rpm_ = 400.0;
//     last_burst_time_ = this->now();
//   }

// private:
//   void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
//   {
//     user_yaw_cmd_ = msg->angular.z;
//   }

//   void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
//   {
//     current_depth_ = msg->pose.pose.position.z;
//     tf2::Quaternion q(
//         msg->pose.pose.orientation.x,
//         msg->pose.pose.orientation.y,
//         msg->pose.pose.orientation.z,
//         msg->pose.pose.orientation.w);
//     tf2::Matrix3x3 m(q);
//     double roll, pitch, yaw;
//     m.getRPY(roll, pitch, yaw);
//     current_pitch_ = pitch;
//     current_roll_ = roll;
//   }

//   void controlLoop()
//   {
//     double now_sec = (this->now() - last_burst_time_).seconds();

//     bool depth_close = std::abs(current_depth_ - reference_depth_) <= depth_hold_distance_;
//     bool depth_reached = std::abs(current_depth_ - reference_depth_) <= 1.5;

//     if (depth_close && depth_reached)
//       RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Depth reached!");

//     if (depth_close && !approaching_depth_)
//     {
//       approaching_depth_ = true;
//       publishThruster(400.0);
//       current_rpm_ = 400.0;
//       RCLCPP_INFO(this->get_logger(), "Approaching target depth");
//     }

//     if (approaching_depth_)
//     {
//       double depth_error = reference_depth_ - current_depth_;
//       double depth_control = depth_kp_ * depth_error;
//       if (depth_control > fin_limit_) depth_control = fin_limit_;
//       if (depth_control < -fin_limit_) depth_control = -fin_limit_;

//       std::vector<double> adjusted(4, 0.0);
//       adjusted[0] = std::clamp(depth_control * 0.5, -fin_limit_, fin_limit_);
//       adjusted[1] = std::clamp(depth_control * 1.0, -fin_limit_, fin_limit_);
//       adjusted[2] = std::clamp(-depth_control * 1.0, -fin_limit_, fin_limit_);
//       adjusted[3] = std::clamp(-depth_control * 0.5, -fin_limit_, fin_limit_);

//       for (size_t i = 0; i < fin_pubs_.size(); ++i)
//       {
//         uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_msg;
//         fin_msg.data = adjusted[i];
//         fin_msg.header.stamp = this->now();
//         fin_pubs_[i]->publish(fin_msg);
//       }
//     }
//     else
//       maintainThrusterPublish();
//   }

//   void publishThruster(double rpm)
//   {
//     uuv_gazebo_ros_plugins_msgs::msg::FloatStamped msg;
//     msg.data = rpm;
//     msg.header.stamp = this->now();
//     thruster_pub_->publish(msg);
//   }

//   void maintainThrusterPublish()
//   {
//     uuv_gazebo_ros_plugins_msgs::msg::FloatStamped msg;
//     msg.data = current_rpm_;
//     msg.header.stamp = this->now();
//     thruster_pub_->publish(msg);
//   }

//   rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
//   rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
//   rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr thruster_pub_;
//   std::vector<rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr> fin_pubs_;
//   rclcpp::TimerBase::SharedPtr control_timer_;
//   rclcpp::Time last_burst_time_;

//   double reference_depth_, depth_kp_, depth_hold_distance_, fin_limit_;
//   double current_depth_ = 0.0, current_pitch_ = 0.0, current_roll_ = 0.0;
//   double max_thrust_, thruster_gain_, pitch_gain_, yaw_gain_, speed_to_rpm_, rpm_ramp_rate_, roll_gain_;
//   double current_rpm_;
//   double user_yaw_cmd_ = 0.0;
//   bool approaching_depth_ = false;
// };

// int main(int argc, char **argv)
// {
//   rclcpp::init(argc, argv);
//   rclcpp::spin(std::make_shared<CrossedFinControlNode>());
//   rclcpp::shutdown();
//   return 0;
// }
