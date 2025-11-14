//
#include "rclcpp/rclcpp.hpp"
#include "uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp"
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>

class EcaSubController : public rclcpp::Node {
public:
    EcaSubController() : Node("eca_sub_controller") {
        fins_[0] = create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_0/input", 10);
        fins_[1] = create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_1/input", 10);
        fins_[2] = create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_2/input", 10);
        fins_[3] = create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/fins/id_3/input", 10);
        thruster_ = create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_sub/thrusters/id_0/input", 10);
        std::this_thread::sleep_for(std::chrono::seconds(1));
        publish_value(thruster_, -200.0);
        tcgetattr(STDIN_FILENO, &orig_settings_);
        new_settings_ = orig_settings_;
        new_settings_.c_lflag &= ~(ICANON | ECHO);
        tcsetattr(STDIN_FILENO, TCSANOW, &new_settings_);
        timer_ = create_wall_timer(std::chrono::milliseconds(100), std::bind(&EcaSubController::update, this));
    }
    ~EcaSubController() {
        tcsetattr(STDIN_FILENO, TCSANOW, &orig_settings_);
    }

private:
    rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr fins_[4];
    rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr thruster_;
    rclcpp::TimerBase::SharedPtr timer_;
    struct termios orig_settings_, new_settings_;
    double fin_values_[4] = {0.0, 0.0, 0.0, 0.0};

    bool kbhit() {
        struct timeval tv {0, 0};
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(STDIN_FILENO, &fds);
        select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv);
        return FD_ISSET(STDIN_FILENO, &fds);
    }

    void publish_value(rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr pub, double val) {
        uuv_gazebo_ros_plugins_msgs::msg::FloatStamped msg;
        msg.header.stamp = this->now();
        msg.data = val;
        pub->publish(msg);
    }

    void update() {
        if (kbhit()) {
            char c = getchar();
            if (c == 'w') { fin_values_[1] = 0.6; fin_values_[2] = -0.6; } //goes down
            else if (c == 's') { fin_values_[1] = -0.6; fin_values_[2] = 0.6; } //goes up
            else if (c == 'a') { fin_values_[0] = -0.123456; fin_values_[1] = 0.123456; } //left
            else if (c == 'd') { fin_values_[2] = -0.123456; fin_values_[3] = 0.123456; } //right
            else if (c == ' ') { for (auto &v : fin_values_) v = 0.0; }
            else if (c == 'q') { rclcpp::shutdown(); return; }
        }
        for (int i = 0; i < 4; ++i) publish_value(fins_[i], fin_values_[i]);
    }
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<EcaSubController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
