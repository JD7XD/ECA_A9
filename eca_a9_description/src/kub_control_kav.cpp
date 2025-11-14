// #include <rclcpp/rclcpp.hpp>
// #include <geometry_msgs/msg/twist.hpp>
// #include <nav_msgs/msg/odometry.hpp>
// #include <uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp>
// #include <vector>
// #include <string>
// #include <algorithm>
// #include <cmath>
// #include <tf2/LinearMath/Matrix3x3.h>
// #include <tf2/LinearMath/Quaternion.h>
// #include <chrono>

// class CrossedFinControlNode : public rclcpp::Node
// {
// public:
//   CrossedFinControlNode() : Node("crossed_fin_control_node")
//   {
//     this->declare_parameter<double>("max_thrust", 1200.0);
//     this->declare_parameter<double>("thruster_gain", 70.0);
//     this->declare_parameter<double>("fin_limit", 0.785398);
//     this->declare_parameter<double>("pitch_gain", 1.5);
//     this->declare_parameter<double>("yaw_gain", 1.0);

//     this->declare_parameter<double>("kp_thrust", 40.0);
//     this->declare_parameter<double>("ki_thrust", 0.5);
//     this->declare_parameter<double>("kd_thrust", 3.0);

//     this->declare_parameter<double>("kp_pitch", 50.0);
//     this->declare_parameter<double>("ki_pitch", 0.05);
//     this->declare_parameter<double>("kd_pitch", 0.3);

//     this->declare_parameter<double>("kp_yaw", 2.0);
//     this->declare_parameter<double>("ki_yaw", 0.03);
//     this->declare_parameter<double>("kd_yaw", 0.3);

//     this->declare_parameter<double>("integral_limit_thrust", 200.0);
//     this->declare_parameter<double>("integral_limit_pitch", 0.5);
//     this->declare_parameter<double>("integral_limit_yaw", 0.5);
//     this->declare_parameter<double>("derivative_limit_thrust", 1000.0);
//     this->declare_parameter<double>("derivative_limit_pitch", 10.0);
//     this->declare_parameter<double>("derivative_limit_yaw", 10.0);

//     // roll
//     this->declare_parameter<double>("kp_roll", 2.0);
//     this->declare_parameter<double>("ki_roll", 0.03);
//     this->declare_parameter<double>("kd_roll", 0.3);
//     this->declare_parameter<double>("integral_limit_roll", 0.5);
//     this->declare_parameter<double>("derivative_limit_roll", 10.0);
//     this->declare_parameter<double>("roll_gain", 1.0);

//     kp_roll_ = this->get_parameter("kp_roll").as_double();
//     ki_roll_ = this->get_parameter("ki_roll").as_double();
//     kd_roll_ = this->get_parameter("kd_roll").as_double();
//     integral_limit_roll_ = this->get_parameter("integral_limit_roll").as_double();
//     derivative_limit_roll_ = this->get_parameter("derivative_limit_roll").as_double();
//     roll_gain_ = this->get_parameter("roll_gain").as_double();

//     max_thrust_ = this->get_parameter("max_thrust").as_double();
//     thruster_gain_ = this->get_parameter("thruster_gain").as_double();
//     fin_limit_ = this->get_parameter("fin_limit").as_double();
//     pitch_gain_ = this->get_parameter("pitch_gain").as_double();
//     yaw_gain_ = this->get_parameter("yaw_gain").as_double();

//     kp_thrust_ = this->get_parameter("kp_thrust").as_double();
//     ki_thrust_ = this->get_parameter("ki_thrust").as_double();
//     kd_thrust_ = this->get_parameter("kd_thrust").as_double();

//     kp_pitch_ = this->get_parameter("kp_pitch").as_double();
//     ki_pitch_ = this->get_parameter("ki_pitch").as_double();
//     kd_pitch_ = this->get_parameter("kd_pitch").as_double();

//     kp_yaw_ = this->get_parameter("kp_yaw").as_double();
//     ki_yaw_ = this->get_parameter("ki_yaw").as_double();
//     kd_yaw_ = this->get_parameter("kd_yaw").as_double();

//     integral_limit_thrust_ = this->get_parameter("integral_limit_thrust").as_double();
//     integral_limit_pitch_ = this->get_parameter("integral_limit_pitch").as_double();
//     integral_limit_yaw_ = this->get_parameter("integral_limit_yaw").as_double();

//     derivative_limit_thrust_ = this->get_parameter("derivative_limit_thrust").as_double();
//     derivative_limit_pitch_ = this->get_parameter("derivative_limit_pitch").as_double();
//     derivative_limit_yaw_ = this->get_parameter("derivative_limit_yaw").as_double();
//     this->declare_parameter<double>("reference_depth", -50.0);
//     ref_depth_ = this->get_parameter("reference_depth").as_double();
//     cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
//         "/cmd_vel", 10, std::bind(&CrossedFinControlNode::cmdVelCallback, this, std::placeholders::_1));

//     odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
//         "/eca_a9/odometry", 10, std::bind(&CrossedFinControlNode::odomCallback, this, std::placeholders::_1));

//     thruster_pub_ = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
//         "/eca_sub/thrusters/id_0/input", 10);

//     for (int i = 0; i < 4; ++i)
//     {
//       fin_pubs_.push_back(this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
//           "/eca_sub/fins/id_" + std::to_string(i) + "/input", 10));
//     }

//     last_time_ = this->now();
//     control_timer_ = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&CrossedFinControlNode::controlLoop, this));
//   }

// private:
//   void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
//   {
//     target_speed_ = msg->linear.x;
//     // pitch_cmd_ = msg->angular.y;
//     yaw_cmd_ = msg->angular.z;
//   }

//   void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
//   {
//     current_speed_ = msg->twist.twist.linear.x;

//     tf2::Quaternion q(
//         msg->pose.pose.orientation.x,
//         msg->pose.pose.orientation.y,
//         msg->pose.pose.orientation.z,
//         msg->pose.pose.orientation.w);
//     tf2::Matrix3x3 m(q);
//     double roll, pitch, yaw;
//     m.getRPY(roll, pitch, yaw);

//     current_pitch_ = pitch;
//     current_yaw_ = yaw;
//     current_roll_ = roll;
//     current_depth_ = msg->pose.pose.position.z;

//     RCLCPP_INFO(this->get_logger(), "odom speed: %.2f depth: %.2f pitch: %.3f yaw: %.3f",
//                 current_speed_, current_depth_, current_pitch_, current_yaw_);
//   }

//   void controlLoop()
//   {
//     rclcpp::Time now = this->now();
//     double dt = (now - last_time_).seconds();
//     if (dt <= 0.0)
//       dt = 0.1;

//     double error = target_speed_ - current_speed_;
//     integral_thrust_ += error * dt;
//     integral_thrust_ = std::clamp(integral_thrust_, -integral_limit_thrust_, integral_limit_thrust_);
//     double derivative = (error - prev_error_thrust_) / dt;
//     derivative = std::clamp(derivative, -derivative_limit_thrust_, derivative_limit_thrust_);
//     double pid_output_thrust = kp_thrust_ * error + ki_thrust_ * integral_thrust_ + kd_thrust_ * derivative;
//     prev_error_thrust_ = error;

//     uuv_gazebo_ros_plugins_msgs::msg::FloatStamped thruster_msg;
//     thruster_msg.data = std::clamp(pid_output_thrust * thruster_gain_, 400.0, max_thrust_);
//     thruster_msg.header.stamp = now;
//     thruster_pub_->publish(thruster_msg);

//     // roll
//     double error_roll = 0.0 - current_roll_;
//     integral_roll_ += error_roll * dt;
//     integral_roll_ = std::clamp(integral_roll_, -integral_limit_roll_, integral_limit_roll_);
//     double derivative_roll = (error_roll - prev_error_roll_) / dt;
//     derivative_roll = std::clamp(derivative_roll, -derivative_limit_roll_, derivative_limit_roll_);
//     double pid_output_roll = kp_roll_ * error_roll + ki_roll_ * integral_roll_ + kd_roll_ * derivative_roll;
//     prev_error_roll_ = error_roll;

//     double error_yaw = normalizeAngle(yaw_cmd_ - current_yaw_);
//     integral_yaw_ += error_yaw * dt;
//     integral_yaw_ = std::clamp(integral_yaw_, -integral_limit_yaw_, integral_limit_yaw_);
//     double derivative_yaw = (error_yaw - prev_error_yaw_) / dt;
//     derivative_yaw = std::clamp(derivative_yaw, -derivative_limit_yaw_, derivative_limit_yaw_);
//     double pid_output_yaw = kp_yaw_ * error_yaw + ki_yaw_ * integral_yaw_ + kd_yaw_ * derivative_yaw;
//     prev_error_yaw_ = error_yaw;

//     double depth_error = ref_depth_ - current_depth_;
//     double pitch_ref = std::clamp(depth_error * 0.5, -0.3, 0.3);
//     double error_pitch = pitch_ref - current_pitch_;
//     integral_pitch_ += error_pitch * dt;
//     integral_pitch_ = std::clamp(integral_pitch_, -integral_limit_pitch_, integral_limit_pitch_);
//     double derivative_pitch = (error_pitch - prev_error_pitch_) / dt;
//     derivative_pitch = std::clamp(derivative_pitch, -derivative_limit_pitch_, derivative_limit_pitch_);
//     double pid_output_pitch = -(kp_pitch_ * error_pitch + ki_pitch_ * integral_pitch_ + kd_pitch_ * derivative_pitch);
//     prev_error_pitch_ = error_pitch;

//     std::vector<double> fin_angles = {
//         pitch_gain_ * pid_output_pitch - yaw_gain_ * pid_output_yaw + roll_gain_ * pid_output_roll,
//         pitch_gain_ * pid_output_pitch + yaw_gain_ * pid_output_yaw - roll_gain_ * pid_output_roll,
//         -pitch_gain_ * pid_output_pitch + yaw_gain_ * pid_output_yaw + roll_gain_ * pid_output_roll,
//         -pitch_gain_ * pid_output_pitch - yaw_gain_ * pid_output_yaw - roll_gain_ * pid_output_roll};

//     for (size_t i = 0; i < fin_angles.size(); ++i)
//     {
//       uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_msg;
//       fin_msg.data = std::clamp(fin_angles[i], -fin_limit_, fin_limit_);
//       fin_msg.header.stamp = now;
//       fin_pubs_[i]->publish(fin_msg);
//     }

//     last_time_ = now;
//   }

//   double normalizeAngle(double a)
//   {
//     while (a > M_PI)
//       a -= 2.0 * M_PI;
//     while (a < -M_PI)
//       a += 2.0 * M_PI;
//     return a;
//   }

//   rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
//   rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
//   rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr thruster_pub_;
//   std::vector<rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr> fin_pubs_;
//   rclcpp::TimerBase::SharedPtr control_timer_;
//   double ref_depth_{};

//   double max_thrust_, thruster_gain_, fin_limit_, pitch_gain_, yaw_gain_;

//   double kp_thrust_, ki_thrust_, kd_thrust_;
//   double kp_pitch_, ki_pitch_, kd_pitch_;
//   double kp_yaw_, ki_yaw_, kd_yaw_;

//   double integral_limit_thrust_, integral_limit_pitch_, integral_limit_yaw_;
//   double derivative_limit_thrust_, derivative_limit_pitch_, derivative_limit_yaw_;

//   double current_speed_ = 0.0, target_speed_ = 0.0;
//   double pitch_cmd_ = 0.0, yaw_cmd_ = 0.0;

//   double prev_error_thrust_ = 0.0;
//   double integral_thrust_ = 0.0;

//   double prev_error_yaw_ = 0.0;
//   double integral_yaw_ = 0.0;

//   double prev_error_pitch_ = 0.0;
//   double integral_pitch_ = 0.0;

//   double current_depth_ = 0.0;
//   double current_pitch_ = 0.0;
//   double current_yaw_ = 0.0;
//   // roll
//   double kp_roll_, ki_roll_, kd_roll_;
//   double integral_limit_roll_, derivative_limit_roll_;
//   double prev_error_roll_ = 0.0;
//   double integral_roll_ = 0.0;
//   double roll_gain_ = 1.0;
//   double current_roll_ = 0.0;
//   double roll_cmd_ = 0.0;
//   rclcpp::Time last_time_;
// };

// int main(int argc, char **argv)
// {
//   rclcpp::init(argc, argv);
//   rclcpp::spin(std::make_shared<CrossedFinControlNode>());
//   rclcpp::shutdown();
//   return 0;
// }

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp>
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <chrono>

class CrossedFinControlNode : public rclcpp::Node
{
public:
  CrossedFinControlNode() : Node("crossed_fin_control_node")
  {
    this->declare_parameter<double>("max_thrust", 1200.0);
    this->declare_parameter<double>("thruster_gain", 50.0);
    this->declare_parameter<double>("fin_limit", 0.785398);
    this->declare_parameter<double>("pitch_gain", 1.0);
    this->declare_parameter<double>("yaw_gain", 1.0);

    this->declare_parameter<double>("kp_thrust", 40.0);
    this->declare_parameter<double>("ki_thrust", 0.5);
    this->declare_parameter<double>("kd_thrust", 3.0);

    this->declare_parameter<double>("kp_pitch", 2.0);
    this->declare_parameter<double>("ki_pitch", 0.05);
    this->declare_parameter<double>("kd_pitch", 0.3);

    this->declare_parameter<double>("kp_yaw", 2.0);
    this->declare_parameter<double>("ki_yaw", 0.03);
    this->declare_parameter<double>("kd_yaw", 0.3);

    this->declare_parameter<double>("integral_limit_thrust", 200.0);
    this->declare_parameter<double>("integral_limit_pitch", 0.5);
    this->declare_parameter<double>("integral_limit_yaw", 0.5);
    this->declare_parameter<double>("derivative_limit_thrust", 1000.0);
    this->declare_parameter<double>("derivative_limit_pitch", 8.0);
    this->declare_parameter<double>("derivative_limit_yaw", 10.0);
    this->declare_parameter<double>("depth_gain", 0.8);
    this->declare_parameter<double>("pitch_rate_gain", 1.0);
    this->declare_parameter<double>("pitch_gain_cmd", 0.8);

    depth_gain_ = this->get_parameter("depth_gain").as_double();
    pitch_rate_gain_ = this->get_parameter("pitch_rate_gain").as_double();
    pitch_gain_cmd_ = this->get_parameter("pitch_gain_cmd").as_double();

    this->declare_parameter<double>("reff_depth", -45.0);
    reff_depth = this->get_parameter("reff_depth").as_double();

    max_thrust_ = this->get_parameter("max_thrust").as_double();
    thruster_gain_ = this->get_parameter("thruster_gain").as_double();
    fin_limit_ = this->get_parameter("fin_limit").as_double();
    pitch_gain_ = this->get_parameter("pitch_gain").as_double();
    yaw_gain_ = this->get_parameter("yaw_gain").as_double();

    kp_thrust_ = this->get_parameter("kp_thrust").as_double();
    ki_thrust_ = this->get_parameter("ki_thrust").as_double();
    kd_thrust_ = this->get_parameter("kd_thrust").as_double();

    kp_pitch_ = this->get_parameter("kp_pitch").as_double();
    ki_pitch_ = this->get_parameter("ki_pitch").as_double();
    kd_pitch_ = this->get_parameter("kd_pitch").as_double();

    kp_yaw_ = this->get_parameter("kp_yaw").as_double();
    ki_yaw_ = this->get_parameter("ki_yaw").as_double();
    kd_yaw_ = this->get_parameter("kd_yaw").as_double();

    integral_limit_thrust_ = this->get_parameter("integral_limit_thrust").as_double();
    integral_limit_pitch_ = this->get_parameter("integral_limit_pitch").as_double();
    integral_limit_yaw_ = this->get_parameter("integral_limit_yaw").as_double();

    derivative_limit_thrust_ = this->get_parameter("derivative_limit_thrust").as_double();
    derivative_limit_pitch_ = this->get_parameter("derivative_limit_pitch").as_double();
    derivative_limit_yaw_ = this->get_parameter("derivative_limit_yaw").as_double();

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10, std::bind(&CrossedFinControlNode::cmdVelCallback, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/eca_a9/odometry", 10, std::bind(&CrossedFinControlNode::odomCallback, this, std::placeholders::_1));

    thruster_pub_ = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
        "/eca_sub/thrusters/id_0/input", 10);

    for (int i = 0; i < 4; ++i)
    {
      fin_pubs_.push_back(this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
          "/eca_sub/fins/id_" + std::to_string(i) + "/input", 10));
    }

    last_time_ = this->now();
    control_timer_ = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&CrossedFinControlNode::controlLoop, this));
  }

private:
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {

    //Minimum velocity allowed from cmd_input is 1.5m/s
    target_speed_ = msg->linear.x;
    if (target_speed_ < 1.8)
    {
      target_speed_ = 1.8;
    }
    // pitch_cmd_ = msg->angular.y;
    yaw_cmd_ = msg->angular.z;
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    current_speed_ = msg->twist.twist.linear.x;
    // current_pitch_ = msg->twist.twist.angular.y;
    // current_yaw_ = msg->twist.twist.angular.z;
    current_depth_ = msg->pose.pose.position.z;
    current_roll_ = msg->pose.pose.orientation.x;
    current_pitch_rate_ = msg->twist.twist.angular.y;

    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    current_yaw_ = yaw;
    current_pitch_ = pitch;
    RCLCPP_INFO(this->get_logger(), "odom speed: %.3f depth: %.3f pitch: %.3f yaw: %.3f roll: %.3f", current_speed_, current_depth_, current_pitch_, current_yaw_, current_roll_);
  }

  void controlLoop()
  {
    rclcpp::Time now = this->now();
    double dt = (now - last_time_).seconds();
    if (dt <= 0.0)
      dt = 0.1;
    
      //speed
    double error = target_speed_ - current_speed_;
    integral_thrust_ += error * dt;
    integral_thrust_ = std::clamp(integral_thrust_, -integral_limit_thrust_, integral_limit_thrust_);
    double derivative = (error - prev_error_thrust_) / dt;
    derivative = std::clamp(derivative, -derivative_limit_thrust_, derivative_limit_thrust_);
    double pid_output_thrust = kp_thrust_ * error + ki_thrust_ * integral_thrust_ + kd_thrust_ * derivative;
    prev_error_thrust_ = error;

    uuv_gazebo_ros_plugins_msgs::msg::FloatStamped thruster_msg;
    thruster_msg.data = std::clamp(pid_output_thrust * thruster_gain_, 400.0, max_thrust_);
    thruster_msg.header.stamp = now;
    thruster_pub_->publish(thruster_msg);

    //Yaw
    double error_yaw = normalizeAngle(yaw_cmd_ - current_yaw_);
    integral_yaw_ += error_yaw * dt;
    integral_yaw_ = std::clamp(integral_yaw_, -integral_limit_yaw_, integral_limit_yaw_);
    double derivative_yaw = (error_yaw - prev_error_yaw_) / dt;
    derivative_yaw = std::clamp(derivative_yaw, -derivative_limit_yaw_, derivative_limit_yaw_);
    double pid_output_yaw = kp_yaw_ * error_yaw + ki_yaw_ * integral_yaw_ + kd_yaw_ * derivative_yaw;
    prev_error_yaw_ = error_yaw;

    //Depth controller
    double depth_error =  current_depth_ - reff_depth;
    //RCLCPP_INFO(this->get_logger(), "depth error: %.3f", depth_error );
    double pitch_ref = depth_error * depth_gain_;
    pitch_ref = std::clamp(pitch_ref, -0.3, 0.3);

    double pitch_error = pitch_ref - current_pitch_ - current_pitch_rate_ * pitch_rate_gain_;
    pitch_error = std::clamp(pitch_error, -0.36, 0.36);

    double pid_output_pitch = pitch_gain_cmd_ * pitch_error;
    pid_output_pitch = std::clamp(pid_output_pitch, -0.36, 0.36);

    // roll
    double error_roll = normalizeAngle(0.0 - current_roll_);
    integral_roll_ += error_roll * dt;
    integral_roll_ = std::clamp(integral_roll_, -integral_limit_roll_, integral_limit_roll_);
    double derivative_roll = (error_roll - prev_error_roll_) / dt;
    derivative_roll = std::clamp(derivative_roll, -derivative_limit_roll_, derivative_limit_roll_);
    double pid_output_roll = kp_roll_ * error_roll + ki_roll_ * integral_roll_ + kd_roll_ * derivative_roll;
    prev_error_roll_ = error_roll;

    std::vector<double> fin_angles = {
        pitch_gain_ * pid_output_pitch - yaw_gain_ * pid_output_yaw + roll_gain_ * pid_output_roll,
        pitch_gain_ * pid_output_pitch + yaw_gain_ * pid_output_yaw - roll_gain_ * pid_output_roll,
        -pitch_gain_ * pid_output_pitch + yaw_gain_ * pid_output_yaw + roll_gain_ * pid_output_roll,
        -pitch_gain_ * pid_output_pitch - yaw_gain_ * pid_output_yaw - roll_gain_ * pid_output_roll};

    for (size_t i = 0; i < fin_angles.size(); ++i)
    {
      uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_msg;
      fin_msg.data = std::clamp(fin_angles[i], -fin_limit_, fin_limit_);
      fin_msg.header.stamp = now;
      fin_pubs_[i]->publish(fin_msg);
    }

    last_time_ = now;
  }

  double normalizeAngle(double a)
  {
    while (a > M_PI)
      a -= 2.0 * M_PI;
    while (a < -M_PI)
      a += 2.0 * M_PI;
    return a;
  }

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr thruster_pub_;
  std::vector<rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr> fin_pubs_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  double max_thrust_, thruster_gain_, fin_limit_, pitch_gain_, yaw_gain_;

  double kp_thrust_, ki_thrust_, kd_thrust_;
  double kp_pitch_, ki_pitch_, kd_pitch_;
  double kp_yaw_, ki_yaw_, kd_yaw_;

  double integral_limit_thrust_, integral_limit_pitch_, integral_limit_yaw_;
  double derivative_limit_thrust_, derivative_limit_pitch_, derivative_limit_yaw_;

  double current_speed_ = 0.0, target_speed_ = 0.0;
  double pitch_cmd_ = 0.0, yaw_cmd_ = 0.0;

  double prev_error_thrust_ = 0.0;
  double integral_thrust_ = 0.0;

  double prev_error_yaw_ = 0.0;
  double integral_yaw_ = 0.0;

  double prev_error_pitch_ = 0.0;
  double integral_pitch_ = 0.0;

  double current_depth_ = 0.0;
  double current_pitch_ = 0.0;
  double current_yaw_ = 0.0;

  // roll
  double integral_roll_ = 0.0;
  double prev_error_roll_ = 0.0;
  double kp_roll_, ki_roll_, kd_roll_;
  double integral_limit_roll_, derivative_limit_roll_;
  double roll_gain_;
  double current_roll_{};

  // reffdepth
  double reff_depth{};

  double depth_gain_;
  double pitch_rate_gain_;
  double pitch_gain_cmd_;
  double current_pitch_rate_ = 0.0;

  rclcpp::Time last_time_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CrossedFinControlNode>());
  rclcpp::shutdown();
  return 0;
}
