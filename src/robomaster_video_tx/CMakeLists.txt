# c:\Users\Realnt\Desktop\hero_vt\Pacific_doorlock_sniper\src\robomaster_video_tx\CMakeLists.txt
cmake_minimum_required(VERSION 3.8)
project(robomaster_video_tx)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(doorlock_sniper REQUIRED)

find_package(Boost REQUIRED COMPONENTS system)

include_directories(
  include
  ${Boost_INCLUDE_DIRS}
)

add_library(robomaster_video_tx_node SHARED
  src/robomaster_video_tx_node.cpp
)

target_compile_features(robomaster_video_tx_node PUBLIC cxx_std_17)

ament_target_dependencies(robomaster_video_tx_node
  rclcpp
  rclcpp_components
  doorlock_sniper
)

target_link_libraries(robomaster_video_tx_node
  ${Boost_LIBRARIES}
)

rosidl_get_typesupport_target(cpp_typesupport_target doorlock_sniper "rosidl_typesupport_cpp")
target_link_libraries(robomaster_video_tx_node ${cpp_typesupport_target})

rclcpp_components_register_nodes(robomaster_video_tx_node "robomaster_video_tx::RoboMasterVideoTxNode")

install(TARGETS robomaster_video_tx_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()