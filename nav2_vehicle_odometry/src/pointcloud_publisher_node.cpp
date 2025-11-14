#include <chrono>
#include <functional>
#include <memory>
#include <math.h>

#include "rclcpp/rclcpp.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>>

using namespace std::chrono_literals;

/* This example creates a subclass of Node and uses std::bind() to register a
 * member function as a callback from the timer. */

class pointcloudPublisher : public rclcpp::Node
{
public:
    pointcloudPublisher()
        : Node("pointcloud_publisher_node"), count_(0)
    {
        pointCloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("/sonarfront_controller/out_dummy", 10);

        timer_ = this->create_wall_timer(
            500ms, std::bind(&pointcloudPublisher::timer_callback, this));
    }

private:
    void timer_callback()
    {
        sensor_msgs::msg::PointCloud2 pointcloud_msg;
        rclcpp::Time time = this->get_clock()->now();
        std::vector<sensor_msgs::msg::PointField> pointfield_msg;
        sensor_msgs::msg::PointField temp_pointfield;
        temp_pointfield.name = "x";
        temp_pointfield.offset = 0;
        temp_pointfield.datatype = 1;
        temp_pointfield.count = 1;
        pointfield_msg.push_back(temp_pointfield);
        temp_pointfield.name = "y";
        temp_pointfield.offset = 4;
        temp_pointfield.datatype = 7;
        temp_pointfield.count = 1;
        pointfield_msg.push_back(temp_pointfield);
        temp_pointfield.name = "z";
        temp_pointfield.offset = 8;
        temp_pointfield.datatype = 7;
        temp_pointfield.count = 1;
        pointfield_msg.push_back(temp_pointfield);
        temp_pointfield.name = "intensity";
        temp_pointfield.offset = 12;
        temp_pointfield.datatype = 7;
        temp_pointfield.count = 1;
        pointfield_msg.push_back(temp_pointfield);



        pointcloud_msg.header.frame_id = "heauv/sonarfront_link";
        pointcloud_msg.header.stamp = time;
        pointcloud_msg.width = 0;
        pointcloud_msg.height = 1;
        pointcloud_msg.fields = pointfield_msg;
        pointcloud_msg.is_bigendian = false;
        pointcloud_msg.point_step = 16;
        pointcloud_msg.row_step = 0;
        pointcloud_msg.is_dense = true;

        RCLCPP_INFO(this->get_logger(), "Publishing: pointcloud data");
        pointCloud_pub->publish(pointcloud_msg);
    }

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointCloud_pub;
    size_t count_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<pointcloudPublisher>());
    rclcpp::shutdown();
    return 0;
}