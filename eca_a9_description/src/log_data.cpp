#include <rclcpp/rclcpp.hpp>
#include <uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <fstream>
#include <iomanip>
#include <chrono>
#include <ctime>
#include <sstream>

class FinPoseLogger : public rclcpp::Node {
public:
    FinPoseLogger() : Node("fin_pose_logger") {
        auto now = std::chrono::system_clock::now();
        std::time_t now_c = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << "/home/mglocadmin/sub_ecaws/src/eca_a9_description/src/submarine_data_"
           << std::put_time(std::localtime(&now_c), "%Y-%m-%d_%H-%M-%S") << ".csv";
        filename_ = ss.str();

        file_.open(filename_);
        file_ << "timestamp,fin0,fin1,fin2,fin3,thruster,linear_x,angular_z\n";

        fin0_sub_ = this->create_subscription<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
            "/eca_sub/fins/id_0/input", 10, std::bind(&FinPoseLogger::fin0_callback, this, std::placeholders::_1));

        fin1_sub_ = this->create_subscription<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
            "/eca_sub/fins/id_1/input", 10, std::bind(&FinPoseLogger::fin1_callback, this, std::placeholders::_1));

        fin2_sub_ = this->create_subscription<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
            "/eca_sub/fins/id_2/input", 10, std::bind(&FinPoseLogger::fin2_callback, this, std::placeholders::_1));

        fin3_sub_ = this->create_subscription<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
            "/eca_sub/fins/id_3/input", 10, std::bind(&FinPoseLogger::fin3_callback, this, std::placeholders::_1));

        thruster_sub_ = this->create_subscription<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
            "/eca_sub/thrusters/id_0/input", 10, std::bind(&FinPoseLogger::thruster_callback, this, std::placeholders::_1));

        pose_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/eca_a9/pose_gt", 10, std::bind(&FinPoseLogger::pose_callback, this, std::placeholders::_1));

        start_time_ = this->now();
        timer_ = this->create_wall_timer(std::chrono::seconds(1),
            std::bind(&FinPoseLogger::log_data, this));
    }

    ~FinPoseLogger() {
        if (file_.is_open()) file_.close();
    }

private:
    void fin0_callback(const uuv_gazebo_ros_plugins_msgs::msg::FloatStamped::SharedPtr msg) { fin0_ = msg->data; }
    void fin1_callback(const uuv_gazebo_ros_plugins_msgs::msg::FloatStamped::SharedPtr msg) { fin1_ = msg->data; }
    void fin2_callback(const uuv_gazebo_ros_plugins_msgs::msg::FloatStamped::SharedPtr msg) { fin2_ = msg->data; }
    void fin3_callback(const uuv_gazebo_ros_plugins_msgs::msg::FloatStamped::SharedPtr msg) { fin3_ = msg->data; }
    void thruster_callback(const uuv_gazebo_ros_plugins_msgs::msg::FloatStamped::SharedPtr msg) { thruster_ = msg->data; }

    void pose_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        linear_x_ = msg->twist.twist.linear.x;
        angular_z_ = msg->twist.twist.angular.z;
    }

    void log_data() {
        double t = (this->now() - start_time_).seconds();
        file_ << std::fixed << std::setprecision(2)
              << t << "," << fin0_ << "," << fin1_ << "," << fin2_ << "," << fin3_ << ","
              << thruster_ << "," << linear_x_ << "," << angular_z_ << "\n";
    }

    rclcpp::Subscription<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr fin0_sub_, fin1_sub_, fin2_sub_, fin3_sub_, thruster_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pose_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Time start_time_;
    std::ofstream file_;
    std::string filename_;

    double fin0_ = 0.0, fin1_ = 0.0, fin2_ = 0.0, fin3_ = 0.0, thruster_ = 0.0;
    double linear_x_ = 0.0, angular_z_ = 0.0;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FinPoseLogger>());
    rclcpp::shutdown();
    return 0;
}
