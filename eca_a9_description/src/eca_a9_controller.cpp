#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <nav_msgs/msg/odometry.hpp>

class EcaA9Controller : public rclcpp::Node {
public:
    EcaA9Controller() : Node("eca_a9_full_controller") {
        declare_parameter("pitch_kp", 2.0);
        declare_parameter("pitch_ki", 0.1);
        declare_parameter("pitch_kd", 0.4);
        declare_parameter("yaw_kp", 1.2);
        declare_parameter("yaw_ki", 0.05);
        declare_parameter("yaw_kd", 0.15);
        declare_parameter("depth_kp", 2.0);
        declare_parameter("depth_ki", 0.1);
        declare_parameter("depth_kd", 0.3);
        get_parameter("pitch_kp", pitch_kp_);
        get_parameter("pitch_ki", pitch_ki_);
        get_parameter("pitch_kd", pitch_kd_);
        get_parameter("yaw_kp", yaw_kp_);
        get_parameter("yaw_ki", yaw_ki_);
        get_parameter("yaw_kd", yaw_kd_);
        get_parameter("depth_kp", depth_kp_);
        get_parameter("depth_ki", depth_ki_);
        get_parameter("depth_kd", depth_kd_);

        pose_sub_ = create_subscription<nav_msgs::msg::Odometry>("/eca_a9/pose_gt", 10,
            [this](const nav_msgs::msg::Odometry::SharedPtr msg){ poseCallback(msg); });

        cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", 10,
            std::bind(&EcaA9Controller::cmdVelCallback, this, std::placeholders::_1));

        thruster_pub_ = create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/thrusters/id_0/input", 10);
        fin_fl_pub_ = create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_0/input", 10);
        fin_fr_pub_ = create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_1/input", 10);
        fin_rl_pub_ = create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_2/input", 10);
        fin_rr_pub_ = create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_3/input", 10);

        timer_ = create_wall_timer(std::chrono::milliseconds(50), std::bind(&EcaA9Controller::controlLoop, this));
    }

private:
    void poseCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        current_depth_ = msg->pose.pose.position.z;
        tf2::Quaternion q(msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
                          msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll;
        m.getRPY(roll, current_pitch_, current_yaw_);

        static rclcpp::Time last_speed_update = this->now();
        if ((this->now() - last_speed_update).seconds() >= 2.0) {
            current_forward_speed_ = std::round(msg->twist.twist.linear.x * 100.0) / 100.0;
            last_speed_update = this->now();
        }
    }

    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
        desired_forward_speed_ = msg->linear.x * 405;
        desired_depth_ = msg->linear.z;
        desired_pitch_ = msg->angular.y;
        desired_yaw_ = msg->angular.z;
    }

    double normalizeAngle(double a) {
        while (a > M_PI) a -= 2.0 * M_PI;
        while (a < -M_PI) a += 2.0 * M_PI;
        return a;
    }

    double pidCompute(double error, double &prev, double &integral, double kp, double ki, double kd, double dt) {
        integral += error * dt;
        double deriv = (dt > 0.0) ? (error - prev) / dt : 0.0;
        double out = kp * error + ki * integral + kd * deriv;
        prev = error;
        return out;
    }

    void controlLoop() {
        double dt = 0.05;
        double depth_error = desired_depth_ - current_depth_;
        double pitch_error = desired_pitch_ - current_pitch_;
        double yaw_error = normalizeAngle(desired_yaw_ - current_yaw_);

        double depth_cmd = pidCompute(depth_error, depth_prev_, depth_int_, depth_kp_, depth_ki_, depth_kd_, dt);
        double pitch_cmd = pidCompute(pitch_error, pitch_prev_, pitch_int_, pitch_kp_, pitch_ki_, pitch_kd_, dt);
        double yaw_cmd = pidCompute(yaw_error, yaw_prev_, yaw_int_, yaw_kp_, yaw_ki_, yaw_kd_, dt);

        double fl = depth_cmd - pitch_cmd + yaw_cmd;
        double fr = depth_cmd - pitch_cmd - yaw_cmd;
        double rl = -depth_cmd + pitch_cmd + yaw_cmd;
        double rr = -depth_cmd + pitch_cmd - yaw_cmd;

        // publishFin(fl, fin_fl_pub_);
        // publishFin(fr, fin_fr_pub_);
        // publishFin(rl, fin_rl_pub_);
        // publishFin(rr, fin_rr_pub_);

        double speed_error = desired_forward_speed_ - current_forward_speed_;
        uuv_gazebo_ros_plugins_msgs::msg::FloatStamped thr;
        double speed_cmd = pidCompute(speed_error, speed_prev_, speed_int_, speed_kp_, speed_ki_, speed_kd_, dt);
        thr.data = rampThruster(speed_cmd);
        thruster_pub_->publish(thr);
    }

    void publishFin(double value, rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr pub) {
        uuv_gazebo_ros_plugins_msgs::msg::FloatStamped msg;
        msg.header.stamp = now();
        msg.data = value;
        pub->publish(msg);
    }

    double rampThruster(double target) {
        double step = 7;
        if (current_thrust_ < target) current_thrust_ += step;
        else if (current_thrust_ > target) current_thrust_ -= step;
        return current_thrust_;
    }

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr thruster_pub_, fin_fl_pub_, fin_fr_pub_, fin_rl_pub_, fin_rr_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    double pitch_kp_, pitch_ki_, pitch_kd_, yaw_kp_, yaw_ki_, yaw_kd_, depth_kp_, depth_ki_, depth_kd_;
    double pitch_prev_{0}, pitch_int_{0}, yaw_prev_{0}, yaw_int_{0}, depth_prev_{0}, depth_int_{0};
    double current_pitch_{0}, current_yaw_{0}, current_depth_{0};
    double desired_pitch_{0}, desired_yaw_{0}, desired_depth_{0}, desired_forward_speed_{0};
    double current_thrust_{0};
    double current_forward_speed_{0};
    double speed_prev_{0}, speed_int_{0};
    double speed_kp_{1.0}, speed_ki_{0.0}, speed_kd_{0.1};
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EcaA9Controller>());
    rclcpp::shutdown();
    return 0;
}
