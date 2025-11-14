cmake_minimum_required(VERSION 3.8)
project(eca_a9_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(uuv_gazebo_ros_plugins_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(angles REQUIRED)
find_package(nav2_vehicle_control REQUIRED)



add_executable(eca_a9_manual_control src/eca_a9_manual_control.cpp)
ament_target_dependencies(eca_a9_manual_control rclcpp uuv_gazebo_ros_plugins_msgs nav_msgs)

# add_executable(thruster_target_vel src/thruster_target_vel.cpp)
# ament_target_dependencies(thruster_target_vel rclcpp uuv_gazebo_ros_plugins_msgs nav_msgs)

add_executable(log_data src/log_data.cpp)
ament_target_dependencies(log_data rclcpp std_msgs geometry_msgs nav_msgs uuv_gazebo_ros_plugins_msgs)

add_executable(eca_a9_controller src/eca_a9_controller.cpp)
ament_target_dependencies(eca_a9_controller rclcpp geometry_msgs tf2_geometry_msgs uuv_gazebo_ros_plugins_msgs nav_msgs)

add_executable(sub_control_kav src/sub_control_kav.cpp)
ament_target_dependencies(sub_control_kav angles rclcpp uuv_gazebo_ros_plugins_msgs geometry_msgs nav_msgs tf2 tf2_geometry_msgs nav2_vehicle_control)

add_executable(depth_control src/depth_control.cpp)
ament_target_dependencies(depth_control rclcpp geometry_msgs nav_msgs uuv_gazebo_ros_plugins_msgs)

add_executable(kub_control_kav src/kub_control_kav.cpp)
ament_target_dependencies(kub_control_kav rclcpp uuv_gazebo_ros_plugins_msgs geometry_msgs nav_msgs tf2 tf2_geometry_msgs)

add_executable(pitch_ditch src/pitch_ditch.cpp)
ament_target_dependencies(pitch_ditch rclcpp uuv_gazebo_ros_plugins_msgs nav_msgs tf2 tf2_geometry_msgs)

install(TARGETS depth_control pitch_ditch eca_a9_manual_control eca_a9_controller log_data sub_control_kav kub_control_kav
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch robots urdf mesh worlds nav2_vehicle_control
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
