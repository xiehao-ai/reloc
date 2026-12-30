cmake_minimum_required(VERSION 3.16)
project(reloc)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(quatro REQUIRED)
find_package(nano_gicp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common features io filters kdtree registration)
find_package(small_gicp CONFIG REQUIRED)
find_package(OpenCV REQUIRED)
find_package(OpenMP REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(spdlog REQUIRED)
find_library(LZ4_LIBRARY NAMES lz4 REQUIRED)

add_library(reloc_core
  src/map/grid_map.cpp
  src/map/sampling_3d.cpp
  src/map/actual_mid360_scanner.cpp
  src/matcher/map_matcher.cpp
  src/loc/offline_sampler.cpp
  src/loc/online_localization.cpp
  src/loc/panorama_index.cpp
  src/utils/common.cpp
  third_party/scancontext/Scancontext.cpp
)
target_include_directories(reloc_core PUBLIC include third_party/scancontext ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(reloc_core rclcpp sensor_msgs visualization_msgs pcl_conversions quatro nano_gicp)
target_link_libraries(reloc_core Eigen3::Eigen small_gicp::small_gicp ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES} yaml-cpp OpenMP::OpenMP_CXX spdlog::spdlog ${LZ4_LIBRARY})

add_executable(test_offline_node src/test/test_offline.cpp)
add_executable(test_online_node src/test/test_online.cpp)
add_executable(test_grid_node src/test/test_grid.cpp src/map/virtual_mid360_scanner.cpp)
add_executable(startup_relocalization_node src/loc/startup_relocalization_node.cpp)
add_executable(build_panorama_index src/test/build_panorama_index.cpp)
add_executable(rtk_trajectory_node src/loc/rtk_trajectory_node.cpp)
target_link_libraries(rtk_trajectory_node Eigen3::Eigen)
ament_target_dependencies(rtk_trajectory_node rclcpp sensor_msgs)
set(nodes test_offline_node test_online_node test_grid_node startup_relocalization_node build_panorama_index)
foreach(target IN LISTS nodes)
  target_link_libraries(${target} reloc_core)
endforeach()
ament_target_dependencies(startup_relocalization_node geometry_msgs std_msgs)

install(TARGETS ${nodes} rtk_trajectory_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS reloc_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/build_offline_database.py DESTINATION lib/${PROJECT_NAME})
ament_package()
