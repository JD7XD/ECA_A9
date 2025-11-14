#include <rclcpp/rclcpp.hpp>
#include <uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp>
#include <iostream>

class FinController : public rclcpp::Node {
public:
    FinController() : Node("fin_controller") {
        fin0_pub = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_0/input", 10);
        fin1_pub = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_1/input", 10);
        fin2_pub = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_2/input", 10);
        fin3_pub = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_3/input", 10);
    }

    void publish_from_input() {
        double ang_z;
        while (rclcpp::ok()) {
            std::cout << "Enter angular.z value: ";
            std::cin >> ang_z;

            auto setFin = [&](double f0, double f1, double f2, double f3) {
                publish_fin(fin0_pub, f0);
                publish_fin(fin1_pub, f1);
                publish_fin(fin2_pub, f2);
                publish_fin(fin3_pub, f3);
            };

            if (ang_z == -0.1) setFin(0.0, 0.0, -0.79, 0.79);
            else if (ang_z == 0.1) setFin(-0.79, 0.79, 0.0, 0.0);
            else if (ang_z == -0.06) setFin(0.0, 0.0, -0.12, 0.12);
            else if (ang_z == 0.06) setFin(-0.12, 0.12, 0.0, 0.0);
            else setFin(0.0, 0.0, 0.0, 0.0);
        }
    }

private:
    void publish_fin(rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr pub, double value) {
        uuv_gazebo_ros_plugins_msgs::msg::FloatStamped msg;
        msg.data = value;
        msg.header.stamp = this->now();
        pub->publish(msg);
    }

    rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr fin0_pub, fin1_pub, fin2_pub, fin3_pub;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<FinController>();
    node->publish_from_input();
    rclcpp::shutdown();
    return 0;
}
