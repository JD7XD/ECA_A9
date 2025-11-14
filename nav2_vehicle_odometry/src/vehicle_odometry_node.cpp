#include <iostream>
#include <stdio.h>
#include <math.h>
#include <angles/angles.h>
#include "rclcpp/rclcpp.hpp"
#include <tf2/transform_datatypes.h>
#include "nav_msgs/msg/odometry.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#define r2d 180.0/3.14

using std::placeholders::_1;

class Vehicle_Odometry : public rclcpp::Node
{
  public:
    Vehicle_Odometry()
    : Node("vehicle_odometry_node")
    {
      Odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("/eca_a9/odometry", 10);
      odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/eca_a9/pose_gt", 10, std::bind(&Vehicle_Odometry::odomtopic_callback, this,_1));

    }

  private:

      void odomtopic_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
      {
        nav_msgs::msg::Odometry odom_msg;

        double long_speed,lat_speed,vertical_speed,east_speed,north_speed,upward_speed;
        double phi,theta,psi;


	odom_msg.header.stamp = msg->header.stamp;
        odom_msg.header.frame_id = msg->header.frame_id;
        odom_msg.child_frame_id = msg->child_frame_id;
        odom_msg.pose.pose.position.x = msg->pose.pose.position.x;
        odom_msg.pose.pose.position.y = msg->pose.pose.position.y;
        odom_msg.pose.pose.position.z = msg->pose.pose.position.z;
        odom_msg.pose.pose.orientation.x = msg->pose.pose.orientation.x;
        odom_msg.pose.pose.orientation.y = msg->pose.pose.orientation.y;
        odom_msg.pose.pose.orientation.z = msg->pose.pose.orientation.z;
        odom_msg.pose.pose.orientation.w = msg->pose.pose.orientation.w;

        auto q2Rpy = tf2::Matrix3x3(tf2::Quaternion( msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z, msg->pose.pose.orientation.w));
        q2Rpy.getRPY(phi,theta,psi);
	// phi = roll;
        // theta = pitch;
        // psi = yaw;
        //printf("Roll= %f, Pitch= %f\n, Yaw = %f\n", phi*r2d, theta*r2d, psi*r2d);

        east_speed = msg->twist.twist.linear.x;
        north_speed = msg->twist.twist.linear.y;
        upward_speed = msg->twist.twist.linear.z;

        long_speed = cos(theta)*cos(psi)*east_speed + cos(theta)*sin(psi)*north_speed - sin(theta)*upward_speed;
        lat_speed = (sin(phi)*sin(theta)*cos(psi)-cos(phi)*sin(psi))*east_speed + (sin(phi)*sin(theta)*sin(psi)+cos(phi)*cos(psi))*north_speed + sin(phi)*cos(theta)*upward_speed;
        vertical_speed = (cos(phi)*sin(theta)*cos(psi)+sin(phi)*sin(psi))*east_speed + (cos(phi)*sin(theta)*sin(psi)-sin(phi)*cos(psi))*north_speed + cos(phi)*cos(theta)*upward_speed;

        odom_msg.twist.twist.linear.x = long_speed;
        odom_msg.twist.twist.linear.y = lat_speed;
        odom_msg.twist.twist.linear.z = vertical_speed;

        odom_msg.twist.twist.angular.x = msg-> twist.twist.angular.x;
        odom_msg.twist.twist.angular.y = msg-> twist.twist.angular.y;
        odom_msg.twist.twist.angular.z = msg-> twist.twist.angular.z;

        Odom_pub->publish(odom_msg);
      }

      rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr  odom_subscription_;
      rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr Odom_pub;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Vehicle_Odometry>());
  rclcpp::shutdown();
  return 0;
}
