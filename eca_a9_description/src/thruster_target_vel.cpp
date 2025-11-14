//1
#include "rclcpp/rclcpp.hpp"
#include "uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include <iostream>
#include <thread>

class EcaSpeedController : public rclcpp::Node {
public:
    EcaSpeedController() : Node("eca_speed_controller"), target_speed_(0.0), current_speed_(0.0), thruster_rpm_(200.0) {
        thruster_pub_ = create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/thrusters/id_0/input", 10);
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("/eca_a9/pose_gt", 10, std::bind(&EcaSpeedController::odom_callback, this, std::placeholders::_1));
        timer_ = create_wall_timer(std::chrono::milliseconds(100), std::bind(&EcaSpeedController::control_loop, this));
        std::thread(&EcaSpeedController::input_thread, this).detach();
        publish_thruster(thruster_rpm_);
    }

private:
    rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr thruster_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    double target_speed_;
    double current_speed_;
    double thruster_rpm_;

    void input_thread() {
        while (rclcpp::ok()) {
            std::cout << "Enter desired forward speed (m/s): ";
            std::cin >> target_speed_;
            if (!rclcpp::ok()) break;
        }
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        current_speed_ = msg->twist.twist.linear.x;
    }

    void control_loop() {
        double error = target_speed_ - current_speed_;
        double kp_increase = 400.0;
        double kp_decrease = 100.0;
        if (error > 0.1) thruster_rpm_ += kp_increase * error * 0.1;
        else if (error < -0.1) thruster_rpm_ -= kp_decrease * (-error) * 0.1;
        if (thruster_rpm_ > 700.0) thruster_rpm_ = 700.0;
        if (thruster_rpm_ < 0.0) thruster_rpm_ = 0.0;
        publish_thruster(thruster_rpm_);
    }

    void publish_thruster(double rpm) {
        uuv_gazebo_ros_plugins_msgs::msg::FloatStamped msg;
        msg.header.stamp = this->now();
        msg.data = -1* rpm;
        thruster_pub_->publish(msg);
    }
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EcaSpeedController>());
    rclcpp::shutdown();
    return 0;
}
