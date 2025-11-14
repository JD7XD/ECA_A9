cmake_minimum_required(VERSION 3.5)
project(nav2_vehicle_odometry)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(angles REQUIRED)
find_package(tf2 REQUIRED)

add_executable(vehicle_odometry_node src/vehicle_odometry_node.cpp)

target_include_directories(vehicle_odometry_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(
  vehicle_odometry_node
  "rclcpp"
  "nav_msgs"
  "sensor_msgs"
  "std_msgs"
  "angles"
  "tf2"
)

add_executable(pointcloud_publisher_node src/pointcloud_publisher_node.cpp)

target_include_directories(pointcloud_publisher_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(
  pointcloud_publisher_node
  "rclcpp"
  "sensor_msgs"
  
)

install(TARGETS vehicle_odometry_node pointcloud_publisher_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY  launch 
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
