// #include <rclcpp/rclcpp.hpp>
// #include <geometry_msgs/msg/twist.hpp>
// #include <nav_msgs/msg/odometry.hpp>
// #include <tf2/LinearMath/Quaternion.h>
// #include <tf2/LinearMath/Matrix3x3.h>
// #include <algorithm>

// class DepthStabilizerNode : public rclcpp::Node
// {
// public:
//   DepthStabilizerNode() : Node("depth_stabilizer_node")
//   {
//     this->declare_parameter<double>("target_depth", -10.0);
//     this->declare_parameter<double>("kp_depth", 1.2);
//     this->declare_parameter<double>("ki_depth", 0.01);
//     this->declare_parameter<double>("kd_depth", 0.3);
//     this->declare_parameter<double>("kp_pitch", 2.0);
//     this->declare_parameter<double>("ki_pitch", 0.05);
//     this->declare_parameter<double>("kd_pitch", 0.3);
//     this->declare_parameter<double>("pitch_limit", 0.3);
//     this->declare_parameter<double>("forward_speed", 0.5);

//     target_depth_ = this->get_parameter("target_depth").as_double();
//     kp_depth_ = this->get_parameter("kp_depth").as_double();
//     ki_depth_ = this->get_parameter("ki_depth").as_double();
//     kd_depth_ = this->get_parameter("kd_depth").as_double();
//     kp_pitch_ = this->get_parameter("kp_pitch").as_double();
//     ki_pitch_ = this->get_parameter("ki_pitch").as_double();
//     kd_pitch_ = this->get_parameter("kd_pitch").as_double();
//     pitch_limit_ = this->get_parameter("pitch_limit").as_double();
//     forward_speed_ = this->get_parameter("forward_speed").as_double();

//     odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
//       "/eca_a9/odometry", 10, std::bind(&DepthStabilizerNode::odomCallback, this, std::placeholders::_1));

//     cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

//     last_time_ = this->now();
//     timer_ = this->create_wall_timer(std::chrono::milliseconds(100),
//       std::bind(&DepthStabilizerNode::controlLoop, this));
//   }

// private:
//   void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
//   {
//     current_depth_ = msg->pose.pose.position.z;
//     tf2::Quaternion q(
//       msg->pose.pose.orientation.x,
//       msg->pose.pose.orientation.y,
//       msg->pose.pose.orientation.z,
//       msg->pose.pose.orientation.w);
//     tf2::Matrix3x3 m(q);
//     double roll, pitch, yaw;
//     m.getRPY(roll, pitch, yaw);
//     current_pitch_ = pitch;
//   }

//   void controlLoop()
//   {
//     rclcpp::Time now = this->now();
//     double dt = (now - last_time_).seconds();
//     if (dt <= 0.0) dt = 0.1;

//     double depth_error = target_depth_ - current_depth_;
//     integral_depth_ += depth_error * dt;
//     double derivative_depth = (depth_error - prev_depth_error_) / dt;
//     prev_depth_error_ = depth_error;
//     double pitch_ref = kp_depth_ * depth_error + ki_depth_ * integral_depth_ + kd_depth_ * derivative_depth;
//     pitch_ref = std::clamp(pitch_ref, -pitch_limit_, pitch_limit_);

//     double pitch_error = pitch_ref - current_pitch_;
//     integral_pitch_ += pitch_error * dt;
//     double derivative_pitch = (pitch_error - prev_pitch_error_) / dt;
//     prev_pitch_error_ = pitch_error;
//     double pitch_cmd = kp_pitch_ * pitch_error + ki_pitch_ * integral_pitch_ + kd_pitch_ * derivative_pitch;
//     pitch_cmd = std::clamp(pitch_cmd, -pitch_limit_, pitch_limit_);

//     geometry_msgs::msg::Twist cmd;
//     cmd.linear.x = forward_speed_;
//     cmd.angular.y = pitch_cmd;
//     cmd.angular.z = 0.0;
//     cmd_pub_->publish(cmd);

//     last_time_ = now;
//   }

//   rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
//   rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
//   rclcpp::TimerBase::SharedPtr timer_;
//   rclcpp::Time last_time_;

//   double target_depth_;
//   double kp_depth_, ki_depth_, kd_depth_;
//   double kp_pitch_, ki_pitch_, kd_pitch_;
//   double pitch_limit_, forward_speed_;

//   double current_depth_ = 0.0;
//   double current_pitch_ = 0.0;

//   double integral_depth_ = 0.0;
//   double prev_depth_error_ = 0.0;
//   double integral_pitch_ = 0.0;
//   double prev_pitch_error_ = 0.0;
// };

// int main(int argc, char **argv)
// {
//   rclcpp::init(argc, argv);
//   rclcpp::spin(std::make_shared<DepthStabilizerNode>());
//   rclcpp::shutdown();
//   return 0;
// }




#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp"

class DepthController : public rclcpp::Node {
public:
    DepthController() : Node("depth_controller") {
        declare_parameter("max_linear_x", 1.0);
        declare_parameter("min_linear_x", 0.1);
        declare_parameter("max_angular_y", 0.5);
        declare_parameter("min_angular_y", -0.5);
        declare_parameter("update_rate", 10.0);
        declare_parameter("max_depth", -100.0);
        declare_parameter("min_depth", 0.0);

        ref_depth_sub_ = create_subscription<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
            "/reference_depth", 10, std::bind(&DepthController::refDepthCallback, this, std::placeholders::_1));

        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/eca_a9/odometry", 10, std::bind(&DepthController::odomCallback, this, std::placeholders::_1));

        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / get_parameter("update_rate").as_double())),
            std::bind(&DepthController::controlLoop, this));
    }

private:
    void refDepthCallback(const uuv_gazebo_ros_plugins_msgs::msg::FloatStamped::SharedPtr msg) {
        reference_depth_ = msg->data;
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        current_depth_ = msg->pose.pose.position.z;
        current_pitch_ = msg->pose.pose.orientation.y;
    }

    void controlLoop() {
        if (!std::isfinite(reference_depth_)) return;

        double max_depth = get_parameter("max_depth").as_double();
        double min_depth = get_parameter("min_depth").as_double();
        if (reference_depth_ < max_depth) reference_depth_ = max_depth;
        if (reference_depth_ > min_depth) reference_depth_ = min_depth;

        geometry_msgs::msg::Twist cmd;
        double depth_error = reference_depth_ - current_depth_;
        double abs_error = std::abs(depth_error);
        double max_lin = get_parameter("max_linear_x").as_double();
        double min_lin = get_parameter("min_linear_x").as_double();
        double max_ang = get_parameter("max_angular_y").as_double();
        double min_ang = get_parameter("min_angular_y").as_double();

        if (abs_error > 0.1) {
            cmd.linear.x = std::max(min_lin, std::min(max_lin, abs_error * 0.1));
            cmd.angular.y = (depth_error > 0) ? max_ang : min_ang;
        } else {
            cmd.linear.x = 0.0;
            cmd.angular.y = -current_pitch_ * 0.1;
        }

        cmd_pub_->publish(cmd);
    }

    rclcpp::Subscription<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr ref_depth_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    double reference_depth_{std::numeric_limits<double>::quiet_NaN()};
    double current_depth_{0.0};
    double current_pitch_{0.0};
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DepthController>());
    rclcpp::shutdown();
    return 0;
}

