cmake_minimum_required(VERSION 3.8)
project(drone_intercept_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(gazebo REQUIRED)

include_directories(
  plugins
  ${GAZEBO_INCLUDE_DIRS}
)
link_directories(${GAZEBO_LIBRARY_DIRS})
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${GAZEBO_CXX_FLAGS}")

# Shared ROS 2 runtime for Gazebo plugins inside gzserver
add_library(drone_ros_runtime SHARED
  plugins/ros2_runtime.cpp
)
ament_target_dependencies(drone_ros_runtime rclcpp)

# ModelPlugin: Single-drone 3D velocity controller + Odometry + Pose Reset
add_library(drone_velocity_plugin SHARED
  plugins/drone_velocity_plugin.cpp
)
target_link_libraries(drone_velocity_plugin
  drone_ros_runtime
  ${GAZEBO_LIBRARIES}
)
ament_target_dependencies(drone_velocity_plugin
  rclcpp
  geometry_msgs
  nav_msgs
)

# WorldPlugin: Dynamic multi-drone dome fleet + ballistic multi-projectile spawner + IFF/impact monitor
add_library(sim_spawner_plugin SHARED
  plugins/sim_spawner_plugin.cpp
)
target_link_libraries(sim_spawner_plugin
  drone_ros_runtime
  ${GAZEBO_LIBRARIES}
)
ament_target_dependencies(sim_spawner_plugin
  rclcpp
  ament_index_cpp
  geometry_msgs
  nav_msgs
  std_msgs
)

install(TARGETS
  drone_ros_runtime
  drone_velocity_plugin
  sim_spawner_plugin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

# Python package & executable scripts
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  drone_intercept_sim/interceptor_node.py
  drone_intercept_sim/dome_fleet_runner.py
  drone_intercept_sim/intruder_tester.py
  drone_intercept_sim/ballistic_attack.py
  DESTINATION lib/${PROJECT_NAME}
)

# Worlds, models, launch files, helper scripts
install(DIRECTORY
  worlds
  models
  launch
  scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
