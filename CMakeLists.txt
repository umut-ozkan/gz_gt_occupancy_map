cmake_minimum_required(VERSION 3.8)
project(gz_gt_occupancy_map)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-common5 REQUIRED)
find_package(sdformat14 REQUIRED)

add_library(gz_gt_occupancy_map_system SHARED
  src/OccupancyMapSystem.cc
)

target_compile_features(gz_gt_occupancy_map_system PUBLIC cxx_std_17)

target_link_libraries(gz_gt_occupancy_map_system
  gz-sim8::core
  gz-msgs10::core
  gz-transport13::core
  gz-common5::gz-common5
  sdformat14::core
)

add_executable(gz_occupancy_grid_bridge
  src/GzOccupancyGridBridge.cc
)

target_compile_features(gz_occupancy_grid_bridge PUBLIC cxx_std_17)

ament_target_dependencies(gz_occupancy_grid_bridge
  rclcpp
  nav_msgs
  geometry_msgs
)

target_link_libraries(gz_occupancy_grid_bridge
  gz-msgs10::core
  gz-transport13::core
)

install(TARGETS
  gz_gt_occupancy_map_system
  gz_occupancy_grid_bridge
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_package()
