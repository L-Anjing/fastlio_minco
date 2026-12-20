cmake_minimum_required(VERSION 3.16)
project(pcd_to_occupancy_map)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(visualization_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Passage.msg"
  "msg/Topology.msg"
  DEPENDENCIES std_msgs nav_msgs)
rosidl_get_typesupport_target(cpp_typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(map_node src/pcd_to_occupancy_map.cpp src/terrain.cpp)
set_target_properties(map_node PROPERTIES OUTPUT_NAME ${PROJECT_NAME})
target_include_directories(map_node PRIVATE ${PCL_INCLUDE_DIRS})
ament_target_dependencies(map_node rclcpp nav_msgs sensor_msgs visualization_msgs)
target_link_libraries(map_node ${PCL_LIBRARIES} ${OpenCV_LIBS} ${cpp_typesupport})

install(TARGETS map_node
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch
        DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_terrain test/test_terrain.cpp src/terrain.cpp)
  target_include_directories(test_terrain PRIVATE src)
  target_link_libraries(test_terrain ${OpenCV_LIBS} ${cpp_typesupport})
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
