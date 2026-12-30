#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/filter.h>
#include <algorithm>

#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "reloc/map/grid_map.hpp"
#include "reloc/utils/utils_log.hpp"

namespace reloc{
namespace map {


bool OccupancyGrid3D::valid() const {
  if (nx <= 0 || ny <= 0 || nz <= 0 || resolution <= 0.0) return false;
  const std::size_t expected =
      static_cast<std::size_t>(nx) * static_cast<std::size_t>(ny) *
      static_cast<std::size_t>(nz);
  if (data.size() != expected) return false;
  return std::all_of(data.begin(), data.end(), [](uint8_t v) { return v == 0 || v == 1; });
}

bool OccupancyGrid3D::inBounds(int x, int y, int z) const {
  return x >= 0 && y >= 0 && z >= 0 && x < nx && y < ny && z < nz;
}

std::size_t OccupancyGrid3D::index(int x, int y, int z) const {
  return static_cast<std::size_t>(x) +
         static_cast<std::size_t>(nx) *
         (static_cast<std::size_t>(y) + static_cast<std::size_t>(ny) * z);
}

bool OccupancyGrid3D::isFree(int x, int y, int z) const {
  return inBounds(x, y, z) && data[index(x, y, z)] == 0;
}

bool OccupancyGrid3D::isOccupied(int x, int y, int z) const {
  return inBounds(x, y, z) && data[index(x, y, z)] == 1;
}

bool OccupancyGrid3D::worldToGrid(const Eigen::Vector3d& p,
                                  int& x, int& y, int& z) const {
  x = static_cast<int>(std::floor((p.x() - origin.x()) / resolution));
  y = static_cast<int>(std::floor((p.y() - origin.y()) / resolution));
  z = static_cast<int>(std::floor((p.z() - origin.z()) / resolution));
  return inBounds(x, y, z);
}


Eigen::Vector3d OccupancyGrid3D::gridToWorld(int x, int y, int z) const {
  return Eigen::Vector3d(origin.x() + (x + 0.5) * resolution,
                   origin.y() + (y + 0.5) * resolution,
                   origin.z() + (z + 0.5) * resolution);
}

uint8_t OccupancyGrid3D::at(int i, int j, int k) const {
  return data[(static_cast<std::size_t>(k) * ny + j) * nx + i];
}




bool PclToVoxelGrid(
    pcl::PointCloud<pcl::PointXYZI>& ori_cloud,
    OccupancyGrid3D& grid,
    double resolution,
    double padding,
    int min_points_per_voxel)
{
    if (resolution <= 0.0 || padding < 0.0) {
        // throw std::invalid_argument("Invalid resolution or padding");
        return false;
    }

    // pcl::PointCloud<pcl::PointXYZ> ori_cloud;

    // if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_path, ori_cloud) < 0) {
    //     // throw std::runtime_error("Failed to load PCD: " + pcd_path);
    //     return false;
    // }

    // 第一步：去除 NaN / Inf
    pcl::PointCloud<pcl::PointXYZI> cloud;
    std::vector<int> indices;
    ori_cloud.is_dense = false;
    pcl::removeNaNFromPointCloud(
        ori_cloud,
        cloud,
        indices
    );
    // 第二步：去除全零点
    constexpr float zero_eps = 1e-6f;
    auto& points = cloud.points;
    points.erase(
        std::remove_if(
            points.begin(),
            points.end(),
            [](const pcl::PointXYZI& p)
            {
                return std::abs(p.x) < zero_eps &&
                        std::abs(p.y) < zero_eps &&
                        std::abs(p.z) < zero_eps;
            }),
        points.end()
    );
    cloud.width = static_cast<uint32_t>(points.size());
    cloud.height = 1;
    cloud.is_dense = true;

    if (cloud.empty()) {
        // throw std::runtime_error("PCD contains no points");
        return false;
    }

    Eigen::Vector3d pmin(
        std::numeric_limits<double>::max(),
        std::numeric_limits<double>::max(),
        std::numeric_limits<double>::max());

    Eigen::Vector3d pmax(
        std::numeric_limits<double>::lowest(),
        std::numeric_limits<double>::lowest(),
        std::numeric_limits<double>::lowest());

    for (const auto& p : cloud.points) {
        if (!std::isfinite(p.x) ||
            !std::isfinite(p.y) ||
            !std::isfinite(p.z)) {
            continue;
        }

        pmin = pmin.cwiseMin(Eigen::Vector3d(p.x, p.y, p.z));
        pmax = pmax.cwiseMax(Eigen::Vector3d(p.x, p.y, p.z));
    }

    if (!pmin.allFinite() || !pmax.allFinite()) {
        // grid.origin = Eigen::Vector3d::Zero();
        // grid.nx = grid.ny = grid.nz = 0;
        return false;
    }

    
    grid.resolution = resolution;

    const Eigen::Vector3d margin = Eigen::Vector3d::Constant(padding);

    grid.origin = pmin - margin;

    const Eigen::Vector3d extent = pmax + margin - grid.origin;   // 整个栅格地图在三个方向上需要覆盖的长度

    grid.nx = static_cast<int>(
        std::ceil(extent.x() / resolution));
    grid.ny = static_cast<int>(
        std::ceil(extent.y() / resolution));
    grid.nz = static_cast<int>(
        std::ceil(extent.z() / resolution));

    const size_t total =
        static_cast<size_t>(grid.nx) *
        static_cast<size_t>(grid.ny) *
        static_cast<size_t>(grid.nz);
    
    // 统计每个栅格中的点数
    std::vector<uint32_t> point_counts(total, 0);
    grid.data.assign(total, static_cast<int8_t>(0));

    for (const auto& p : cloud.points) {
        if (!std::isfinite(p.x) ||
            !std::isfinite(p.y) ||
            !std::isfinite(p.z)) {
            continue;
        }

        const int x = static_cast<int>(
            std::floor((p.x - grid.origin.x()) / resolution));
        const int y = static_cast<int>(
            std::floor((p.y - grid.origin.y()) / resolution));
        const int z = static_cast<int>(
            std::floor((p.z - grid.origin.z()) / resolution));


        if (!grid.inBounds(x, y, z)) {
            continue;
        }

        const size_t idx = grid.index(x, y, z);
        point_counts[idx]++;
    }

    std::size_t occupied_count = 0;
    std::size_t nonempty_count = 0;
    // 第二次遍历：只保留点数达到阈值的体素
    for (size_t i = 0; i < total; ++i) {
        if(point_counts[i] > 0){
            ++nonempty_count;
            if (point_counts[i] >= min_points_per_voxel) {
                grid.data[i] = 1;
                ++occupied_count;
            }
        }
    }

    // LOC_INFO("========== Voxel Grid ==========");
    // LOC_INFO("PCD points: {}", cloud.size());
    // LOC_INFO("Origin: {}", grid.origin.transpose());
    // LOC_INFO("pmin: {}", pmin.transpose());
    // LOC_INFO("pmax: {}", pmax.transpose());
    // LOC_INFO("Resolution: {}", resolution);
    // LOC_INFO("Dimensions: {} * {} * {}", grid.nx, grid.ny, grid.nz);
    // LOC_INFO("Total voxels: {}", total);
    // LOC_INFO("Nonempty voxels: {}", nonempty_count);
    // LOC_INFO("Occupied voxels: {}", occupied_count);

    return true;
}

bool PcdToVoxelGrid(
    const std::string& path,
    OccupancyGrid3D& grid,
    double resolution,
    double padding,
    int min_points_per_voxel)
{
    pcl::PointCloud<pcl::PointXYZI> cloud;

    if (pcl::io::loadPCDFile(path, cloud) < 0)
        return false;

    return PclToVoxelGrid(
        cloud,
        grid,
        resolution,
        padding,
        min_points_per_voxel);
}


void PublishVoxelMap(
    const OccupancyGrid3D& grid,
    rclcpp::Publisher<visualization_msgs::msg::Marker>& pub,
    const std::string& frame_id, const rclcpp::Time& stamp)
{
    visualization_msgs::msg::Marker marker;

    marker.header.frame_id = frame_id;
    marker.header.stamp = stamp;
    marker.ns = "occupied_voxels";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;

    marker.pose.orientation.w = 1.0;

    marker.scale.x = grid.resolution;
    marker.scale.y = grid.resolution;
    marker.scale.z = grid.resolution;

    marker.color.r = 0.1;
    marker.color.g = 0.8;
    marker.color.b = 0.2;
    marker.color.a = 1.0;

    marker.points.reserve(grid.data.size() / 8);

    for (int z = 0; z < grid.nz; ++z) {
        for (int y = 0; y < grid.ny; ++y) {
            for (int x = 0; x < grid.nx; ++x) {
                if (grid.data[grid.index(x, y, z)] != 1) {
                    continue;
                }

                geometry_msgs::msg::Point p;
                p.x = grid.origin.x() +
                      (x + 0.5) * grid.resolution;
                p.y = grid.origin.y() +
                      (y + 0.5) * grid.resolution;
                p.z = grid.origin.z() +
                      (z + 0.5) * grid.resolution;

                marker.points.push_back(p);
            }
        }
    }

    pub.publish(marker);
}


bool SaveVoxelGridToPcd(
    const OccupancyGrid3D& grid,
    const std::string& output_path)
{
    if (!grid.valid()) {
        LOC_ERROR("Invalid occupancy grid!");
        return false;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>);

    std::size_t occupied_count = 0;

    for (int z = 0; z < grid.nz; ++z) {
        for (int y = 0; y < grid.ny; ++y) {
            for (int x = 0; x < grid.nx; ++x) {

                // 只保存占据体素
                if (!grid.isOccupied(x, y, z)) {
                    continue;
                }

                // 栅格坐标 -> 地图世界坐标
                Eigen::Vector3d p = grid.gridToWorld(x, y, z);

                cloud->points.emplace_back(
                    static_cast<float>(p.x()),
                    static_cast<float>(p.y()),
                    static_cast<float>(p.z()));

                ++occupied_count;
            }
        }
    }

    cloud->width = static_cast<uint32_t>(cloud->points.size());
    cloud->height = 1;
    cloud->is_dense = true;

    // std::cout << "[VoxelGrid] origin: "
    //           << grid.origin.transpose() << std::endl;

    // std::cout << "[VoxelGrid] dimensions: "
    //           << grid.nx << " x "
    //           << grid.ny << " x "
    //           << grid.nz << std::endl;

    // std::cout << "[VoxelGrid] resolution: "
    //           << grid.resolution << std::endl;

    // std::cout << "[VoxelGrid] occupied voxels: "
    //           << occupied_count << std::endl;

    if (cloud->empty()) {
        LOC_ERROR("No occupied voxels to save!");
        return false;
    }

    if (pcl::io::savePCDFileBinary(output_path, *cloud) != 0) {
        LOC_ERROR("Failed to save PCD: {}", output_path);
        return false;
    }

    LOC_INFO("Voxel PCD saved: {}", output_path);

    return true;
}


bool ExtractLocalMap(
    const utils::CloudConstPtr& global_map,
    pcl::KdTreeFLANN<pcl::PointXYZI>& kdtree,
    const Eigen::Vector3d& center,
    double radius,
    utils::CloudT& local_map)
{
    local_map.clear();

    if (!global_map || global_map->empty() ||
        !center.allFinite() ||
        !std::isfinite(radius) || radius <= 0.0) {
        return false;
    }

    pcl::PointXYZI search_point;
    search_point.x = static_cast<float>(center.x());
    search_point.y = static_cast<float>(center.y());
    search_point.z = static_cast<float>(center.z());

    std::vector<int> indices;
    std::vector<float> distances;

    const int found = kdtree.radiusSearch(
        search_point,
        static_cast<float>(radius),
        indices,
        distances);

    if (found <= 0) {
        return false;
    }

    local_map.reserve(indices.size());

    for (int index : indices) {
        local_map.push_back(global_map->points[index]);
    }

    local_map.width =
        static_cast<std::uint32_t>(local_map.size());
    local_map.height = 1;
    local_map.is_dense = global_map->is_dense;

    return !local_map.empty();
}


}  // namespace map
}  // namespace reloc