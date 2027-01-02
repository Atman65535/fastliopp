cmake_minimum_required(VERSION 4.0)
project(fastliopp)

# set(CMAKE_C_STANDARD_REQUIRED ON)
# set(CMAKE_C_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs)
find_package(livox_ros_driver2 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common visualization)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

include_directories(./inc/)

add_executable(${PROJECT_NAME} ./src/odometry.cpp)

target_link_libraries(${PROJECT_NAME} pcl_common pcl_visualization Eigen3::Eigen)
target_link_libraries(${PROJECT_NAME}
  ${rclcpp_TARGETS}
  ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${pcl_ros_TARGETS}
  ${livox_ros_driver2_TARGETS})
message(livox targets = ${livox_ros_driver2_TARGETS})
# ament_target_dependencies(${PROJECT_NAME}
  # rclcpp
  # std_msgs
  # sensor_msgs
  # pcl_ros
  # livox_ros_driver2)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS    
  ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch config rviz
  DESTINATION share/${PROJECT_NAME}
)


ament_package()
