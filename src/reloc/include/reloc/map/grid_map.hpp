#pragma once

#include <iostream>
#include <vector>
#include "Eigen/Core"
#include <limits>

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/kdtree/kdtree_flann.h>

#include "reloc/utils/types.hpp"

namespace reloc{
namespace map {


// Binary occupancy grid
//   0 = free voxel
//   1 = occupied voxel
// Unknown/unobserved space is NOT represented by a third occupancy value.
// To avoid treating unobserved space as free, keep an optional observed mask
// during map construction and only write 0 for voxels confirmed free by ray tracing.
struct OccupancyGrid3D {
  int nx = 0, ny = 0, nz = 0;
  double resolution = 0.2;
//   geometry_msgs::msg::Point origin;  // world coordinate of voxel (0,0,0)
  Eigen::Vector3d origin;  // world coordinate of voxel (0,0,0)
  std::vector<uint8_t> data;    // values must be 0 or 1

  bool valid() const;
  bool inBounds(int x, int y, int z) const;
  std::size_t index(int x, int y, int z) const;
  bool isFree(int x, int y, int z) const;
  bool isOccupied(int x, int y, int z) const;
  bool worldToGrid(const Eigen::Vector3d& p, int& x, int& y, int& z) const;
  Eigen::Vector3d gridToWorld(int x, int y, int z) const;
  uint8_t at(int i, int j, int k) const;
};



bool PcdToVoxelGrid(
    const std::string& pcd_path,
    OccupancyGrid3D& grid,
    double resolution = 0.2f, 
    double padding = 1.0f,
    int min_points_per_voxel = 1);


bool PclToVoxelGrid(
    pcl::PointCloud<pcl::PointXYZI>& ori_cloud,
    OccupancyGrid3D& grid,
    double resolution,
    double padding,
    int min_points_per_voxel);

void PublishVoxelMap(
    const OccupancyGrid3D& grid,
    rclcpp::Publisher<visualization_msgs::msg::Marker>& pub,
    const std::string& frame_id, const rclcpp::Time& stamp);
  
bool SaveVoxelGridToPcd(
    const OccupancyGrid3D& grid,
    const std::string& output_path);
  
bool ExtractLocalMap(
    const utils::CloudConstPtr& global_map,
    pcl::KdTreeFLANN<pcl::PointXYZI>& kdtree,
    const Eigen::Vector3d& center,
    double radius,
    utils::CloudT& local_map);


}  // namespace map
}  // namespace reloc