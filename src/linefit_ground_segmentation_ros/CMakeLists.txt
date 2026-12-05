cmake_minimum_required(VERSION 3.10) 
project(linefit_ground_segmentation_ros)

# find_package(catkin_simple 0.1.0 REQUIRED )

# catkin_simple(ALL_DEPS_REQUIRED)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
add_definitions(-std=c++17 -O3)

find_package(ament_cmake_auto)

ament_auto_find_build_dependencies()
ament_auto_add_executable(ground_segmentation_node src/ground_segmentation_node.cc)
ament_auto_add_executable(ground_segmentation_test_node src/ground_segmentation_test_node.cc)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_observation_pipeline test/test_observation_pipeline.cpp)
  ament_target_dependencies(test_observation_pipeline
    rclcpp tf2_ros sensor_msgs geometry_msgs linefit_ground_segmentation)
  target_compile_definitions(test_observation_pipeline PRIVATE
    LINEFIT_PARAMS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/launch/segmentation_params.yaml"
    LINEFIT_EXPERIMENT_FILE="${CMAKE_CURRENT_SOURCE_DIR}/test/flat_obstacle_params.yaml")
  add_test(NAME observation_pipeline COMMAND test_observation_pipeline)
  set_tests_properties(observation_pipeline PROPERTIES
    ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=173;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_ros_logs")
endif()

ament_auto_package(INSTALL_TO_SHARE launch)

#############
# QTCREATOR #
#############
FILE(GLOB_RECURSE LibFiles "include/*")
add_custom_target(headers SOURCES ${LibFiles})
