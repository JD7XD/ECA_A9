// Copyright (c) 2020 The Plankton Authors.
// All rights reserved.
//
// This source code is derived from UUV Simulator
// (https://github.com/uuvsimulator/uuv_simulator)
// Copyright (c) 2016-2019 The UUV Simulator Authors
// licensed under the Apache license, Version 2.0
// cf. 3rd-party-licenses.txt file in the root directory of this source tree.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// You may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// This source code is derived from hector_localization
// (https://github.com/tu-darmstadt-ros-pkg/hector_localization)
// Copyright (c) 2012, Johannes Meyer, TU Darmstadt,
// licensed under the BSD 3-Clause license,
// cf. 3rd-party-licenses.txt file in the root directory of this source tree.
//
// The original code was modified to:
// - be more consistent with other sensor plugins within uuv_simulator,
// - adhere to Gazebo's coding standards.

#include "rclcpp/rclcpp.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/LinearMath/Vector3.h>

std::string g_odometry_topic;
std::string g_pose_topic;
std::string g_imu_topic;
std::string g_frame_id;
std::string g_footprint_frame_id;
std::string g_position_frame_id;
std::string g_stabilized_frame_id;
std::string g_child_frame_id;
bool g_publish_roll_pitch;

tf2_ros::TransformBroadcaster *g_transform_broadcaster;
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr g_pose_publisher;
rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr g_euler_publisher;

std::string stripSlash(const std::string &in) {
    return (in.size() && in[0] == '/') ? in.substr(1) : in;
}

void addTransform(std::vector<geometry_msgs::msg::TransformStamped>& transforms, const tf2::Stamped<tf2::Transform>& tf, std::string child_frame_id) {
    auto new_msg = tf2::toMsg(tf);
    new_msg.child_frame_id = child_frame_id;
    transforms.push_back(new_msg);
}

void sendTransform(const geometry_msgs::msg::Pose& pose, const std_msgs::msg::Header& header, std::string child_frame_id = "") {
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    tf2::Stamped<tf2::Transform> tf;

    auto time_stamp = header.stamp;
    tf.stamp_ = tf2::TimePoint(std::chrono::seconds(time_stamp.sec) + std::chrono::nanoseconds(time_stamp.nanosec));

    tf.frame_id_ = g_frame_id.empty() ? header.frame_id : g_frame_id;
    tf.frame_id_ = stripSlash(tf.frame_id_);
    child_frame_id = g_child_frame_id.empty() ? (child_frame_id.empty() ? "base_link" : child_frame_id) : g_child_frame_id;

    tf2::Quaternion orientation;
    tf2::fromMsg(pose.orientation, orientation);
    tf2Scalar yaw, pitch, roll;
    tf2::Matrix3x3(orientation).getEulerYPR(yaw, pitch, roll);
    tf2::Vector3 position;
    tf2::fromMsg(pose.position, position);

    if (!g_position_frame_id.empty() && child_frame_id != g_position_frame_id) {
        tf.setOrigin(tf2::Vector3(position.x(), position.y(), position.z()));
        tf.setRotation(tf2::Quaternion(0.0, 0.0, 0.0, 1.0));
        addTransform(transforms, tf, stripSlash(g_position_frame_id));
    }

    if (!g_footprint_frame_id.empty() && child_frame_id != g_footprint_frame_id) {
        tf.setOrigin(tf2::Vector3(position.x(), position.y(), 0.0));
        tf2::Quaternion quat;
        quat.setRPY(0.0, 0.0, yaw);
        tf.setRotation(quat);
        addTransform(transforms, tf, stripSlash(g_footprint_frame_id));
    }

    if (g_publish_roll_pitch) {
        tf.setOrigin(position);
        tf2::Quaternion quat;
        quat.setRPY(roll, pitch, yaw);
        tf.setRotation(quat);
        addTransform(transforms, tf, stripSlash(child_frame_id));
    }

    g_transform_broadcaster->sendTransform(transforms);
}

void odomCallback(nav_msgs::msg::Odometry::SharedPtr odometry) {
    sendTransform(odometry->pose.pose, odometry->header, odometry->child_frame_id);
}

void poseCallback(geometry_msgs::msg::PoseStamped::SharedPtr pose) {
    sendTransform(pose->pose, pose->header);
}

void imuCallback(sensor_msgs::msg::Imu::SharedPtr imu) {
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    std::string child_frame_id;

    tf2::Stamped<tf2::Transform> tf;
    auto time_stamp = imu->header.stamp;
    tf.stamp_ = tf2::TimePoint(std::chrono::seconds(time_stamp.sec) + std::chrono::nanoseconds(time_stamp.nanosec));

    tf.frame_id_ = stripSlash(g_stabilized_frame_id);
    child_frame_id = g_child_frame_id.empty() ? "base_link" : g_child_frame_id;

    tf2::Quaternion orientation;
    tf2::fromMsg(imu->orientation, orientation);
    tf2Scalar yaw, pitch, roll;
    tf2::Matrix3x3(orientation).getEulerYPR(yaw, pitch, roll);
    tf2::Quaternion rollpitch;
    rollpitch.setRPY(roll, pitch, 0.0);

    if (g_publish_roll_pitch) {
        tf.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
        tf.setRotation(rollpitch);
        addTransform(transforms, tf, stripSlash(child_frame_id));
    }

    g_transform_broadcaster->sendTransform(transforms);
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("message_to_tf", rclcpp::NodeOptions().allow_undeclared_parameters(true).automatically_declare_parameters_from_overrides(true));

    g_transform_broadcaster = new tf2_ros::TransformBroadcaster(node);

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub1;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub2;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub3;

    sub1 = node->create_subscription<nav_msgs::msg::Odometry>("odometry", 10, &odomCallback);
    sub2 = node->create_subscription<geometry_msgs::msg::PoseStamped>("pose", 10, &poseCallback);
    sub3 = node->create_subscription<sensor_msgs::msg::Imu>("imu", 10, &imuCallback);

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
