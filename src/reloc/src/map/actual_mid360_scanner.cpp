#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/point_tests.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <iomanip>
#include <unordered_map>
#include <memory>
#include <cstdint>
#include <stdexcept>
#include <omp.h>

#include "reloc/map/actual_mid360_scanner.hpp"
#include "reloc/utils/utils_log.hpp"


namespace{
constexpr double kPi = 3.14159265358979323846;
inline double deg2rad(double d) { return d * kPi / 180.0; }
}  // namespace


namespace reloc {
namespace map {


bool ActualMid360Scanner::Initialize(const utils::ActualScanConfig& config) {
    pattern_options_ = config;
    if (pattern_options_.max_range <= 0.0 || pattern_options_.min_range < 0.0 ||
        pattern_options_.min_range >= pattern_options_.max_range) {
        LOC_ERROR("Require max_range > min_range >= 0.");
        return false;
    }

    if (pattern_options_.csv_path.empty() || pattern_options_.duration <= 0 || pattern_options_.point_rate <= 0 ||
        pattern_options_.voxel <= 0 || pattern_options_.stride <= 0 || pattern_options_.threads <= 0) {
        LOC_ERROR("Invalid MID360 pattern options.");
        return false;
    }

    std::ifstream in(pattern_options_.csv_path);
    if (!in){
        LOC_ERROR("Cannot open CSV: {}", pattern_options_.csv_path);
        return false;
    }
    std::vector<PatternRay> parsed;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream stream(line);
        double t, az, zen;
        if (!(stream >> t >> az >> zen)) continue;  // skip header
        const double a = deg2rad(az), b = deg2rad(zen - 90.0);
        parsed.push_back({Eigen::Vector3d(std::cos(a) * std::cos(b),
                            std::sin(a) * std::cos(b), -std::sin(b)).normalized(), t});
    }
    if (parsed.empty()){
        LOC_ERROR("No valid MID360 CSV rows.");
        return false;
    }
    pattern_rays_ = std::move(parsed);
    pcd_voxel_map_.reset();  // map index must use new voxel resolution

    const Eigen::AngleAxisd yaw(deg2rad(pattern_options_.mount_yaw_deg), Eigen::Vector3d::UnitZ());
    const Eigen::AngleAxisd pitch(deg2rad(pattern_options_.mount_pitch_deg), Eigen::Vector3d::UnitY());
    const Eigen::AngleAxisd roll(deg2rad(pattern_options_.mount_roll_deg), Eigen::Vector3d::UnitX());
    R_map_sensor_ = (yaw * pitch * roll).toRotationMatrix();
    return true;
}



// Sparse voxel index: same point-to-ray hit rule as the standalone simulator.
struct ActualMid360Scanner::PcdVoxelMap {
  struct Key {
    int x, y, z;
    bool operator==(const Key& b) const { return x == b.x && y == b.y && z == b.z; }
  };
  struct Hash {
    std::size_t operator()(const Key& k) const {
      return static_cast<std::size_t>(static_cast<std::uint32_t>(k.x) * 73856093ull ^
          static_cast<std::uint32_t>(k.y) * 19349663ull ^
          static_cast<std::uint32_t>(k.z) * 83492791ull);
    }
  };
  double resolution;
  pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud;
  using Cell = std::vector<int>;
  static constexpr unsigned kPageSide = 8;
  using Page = std::array<int, kPageSide * kPageSide * kPageSide>;
  static constexpr std::size_t kMaxPageSlots = 1 << 20;
  static constexpr std::size_t kMaxPages = 1 << 15;

  Key lower{0, 0, 0};
  std::array<unsigned, 3> page_dimensions{};
  std::vector<int> page_table;
  std::vector<Page> pages;
  std::vector<Cell> indexed_cells;
  std::unordered_map<Key, Cell, Hash> sparse_cells;

  Key key(const Eigen::Vector3d& p) const {
    return {static_cast<int>(std::floor(p.x() / resolution)),
            static_cast<int>(std::floor(p.y() / resolution)),
            static_cast<int>(std::floor(p.z() / resolution))};
  }

  std::size_t page_slot(unsigned x, unsigned y, unsigned z) const {
    return ((static_cast<std::size_t>(x / kPageSide) * page_dimensions[1]) +
            y / kPageSide) * page_dimensions[2] + z / kPageSide;
  }

  static unsigned cell_slot(unsigned x, unsigned y, unsigned z) {
    return ((x % kPageSide) * kPageSide + y % kPageSide) * kPageSide + z % kPageSide;
  }

  void append_point(Cell& cell, int index) const {
    // Equal coordinates produce the same return. Keep the first index for ties.
    if (!cell.empty()) {
      const auto& previous = (*cloud)[cell.back()];
      const auto& point = (*cloud)[index];
      if (point.x == previous.x && point.y == previous.y && point.z == previous.z) return;
    }
    cell.push_back(index);
  }

  // Dense directory for occupied pages, with a bounded allocation for large sparse maps.
  bool build_paged_index() {
    const Key min_key{std::numeric_limits<int>::max(), std::numeric_limits<int>::max(),
                      std::numeric_limits<int>::max()};
    const Key max_key{std::numeric_limits<int>::min(), std::numeric_limits<int>::min(),
                      std::numeric_limits<int>::min()};
    lower = min_key;
    Key upper = max_key;
    for (const auto& p : *cloud) {
      if (!pcl::isFinite(p)) continue;
      const Key k = key(Eigen::Vector3d(p.x, p.y, p.z));
      lower = {std::min(lower.x, k.x), std::min(lower.y, k.y), std::min(lower.z, k.z)};
      upper = {std::max(upper.x, k.x), std::max(upper.y, k.y), std::max(upper.z, k.z)};
    }
    if (upper.x < lower.x) return false;

    page_dimensions = {
        static_cast<unsigned>((static_cast<std::int64_t>(upper.x) - lower.x) / kPageSide + 1),
        static_cast<unsigned>((static_cast<std::int64_t>(upper.y) - lower.y) / kPageSide + 1),
        static_cast<unsigned>((static_cast<std::int64_t>(upper.z) - lower.z) / kPageSide + 1)};
    std::size_t slots = 1;
    for (unsigned dimension : page_dimensions) {
      if (dimension > kMaxPageSlots / slots) return false;
      slots *= dimension;
    }
    page_table.assign(slots, -1);
    indexed_cells.reserve(cloud->size() / 3 + 1);
    for (std::size_t i = 0; i < cloud->size(); ++i) {
      const auto& p = (*cloud)[i];
      if (!pcl::isFinite(p)) continue;
      const Key k = key(Eigen::Vector3d(p.x, p.y, p.z));
      const unsigned x = static_cast<unsigned>(k.x) - static_cast<unsigned>(lower.x);
      const unsigned y = static_cast<unsigned>(k.y) - static_cast<unsigned>(lower.y);
      const unsigned z = static_cast<unsigned>(k.z) - static_cast<unsigned>(lower.z);
      int& page = page_table[page_slot(x, y, z)];
      if (page < 0) {
        if (pages.size() >= kMaxPages) return false;
        page = static_cast<int>(pages.size());
        pages.emplace_back();
        pages.back().fill(-1);
      }
      int& index = pages[page][cell_slot(x, y, z)];
      if (index < 0) {
        index = static_cast<int>(indexed_cells.size());
        indexed_cells.emplace_back();
      }
      append_point(indexed_cells[index], static_cast<int>(i));
    }
    return true;
  }

  PcdVoxelMap(pcl::PointCloud<pcl::PointXYZI>::ConstPtr input, double voxel)
      : resolution(voxel), cloud(std::move(input)) {
    if (build_paged_index()) return;
    std::vector<int>().swap(page_table);
    std::vector<Page>().swap(pages);
    std::vector<Cell>().swap(indexed_cells);
    sparse_cells.reserve(cloud->size() / 3 + 1);
    for (std::size_t i = 0; i < cloud->size(); ++i) {
      const auto& p = (*cloud)[i];
      if (pcl::isFinite(p)) {
        append_point(sparse_cells[key(Eigen::Vector3d(p.x, p.y, p.z))], static_cast<int>(i));
      }
    }
  }

  const Cell* find_cell(const Key& k) const {
    if (page_table.empty()) {
      const auto it = sparse_cells.find(k);
      return it == sparse_cells.end() ? nullptr : &it->second;
    }

    const unsigned x = static_cast<unsigned>(k.x) - static_cast<unsigned>(lower.x);
    const unsigned y = static_cast<unsigned>(k.y) - static_cast<unsigned>(lower.y);
    const unsigned z = static_cast<unsigned>(k.z) - static_cast<unsigned>(lower.z);
    if (x / kPageSide >= page_dimensions[0] ||
        y / kPageSide >= page_dimensions[1] ||
        z / kPageSide >= page_dimensions[2]) return nullptr;

    const int page = page_table[page_slot(x, y, z)];
    if (page < 0) return nullptr;
    const int index = pages[page][cell_slot(x, y, z)];
    return index < 0 ? nullptr : &indexed_cells[index];
  }
  bool cast(const Eigen::Vector3d& origin, const Eigen::Vector3d& dir,
            double min_range, double max_range, pcl::PointXYZI* hit) const {
    const Eigen::Vector3d start = origin + dir * min_range;
    Key k = key(start);
    int cell[3] = {k.x, k.y, k.z}, step[3];
    double tmax[3], tdelta[3];
    const double p[3] = {start.x(), start.y(), start.z()};
    const double d[3] = {dir.x(), dir.y(), dir.z()};
    for (int axis = 0; axis < 3; ++axis) {
      if (std::abs(d[axis]) < 1e-12) {
        step[axis] = 0;
        tmax[axis] = tdelta[axis] = std::numeric_limits<double>::infinity();
      } else {
        step[axis] = d[axis] > 0 ? 1 : -1;
        const double boundary = (cell[axis] + (step[axis] > 0 ? 1 : 0)) * resolution;
        tmax[axis] = (boundary - p[axis]) / d[axis];
        tdelta[axis] = resolution / std::abs(d[axis]);
      }
    }
    const double limit = max_range - min_range;
    const double tolerance = resolution * 0.8660254038;
    double t = 0;
    while (t <= limit) {
      if (const auto* points = find_cell(k)) {
        double best = std::numeric_limits<double>::infinity();
        int best_index = -1;
        for (int index : *points) {
          const auto& q = (*cloud)[index];
          const Eigen::Vector3d offset(q.x - origin.x(), q.y - origin.y(), q.z - origin.z());
          const double along = offset.dot(dir);
          if (along < min_range || along > max_range) continue;
          const double lateral = (offset - along * dir).norm();
          if (lateral < best) { best = lateral; best_index = index; }
        }
        if (best_index >= 0 && best <= tolerance) {
          *hit = (*cloud)[best_index];
          return true;
        }
      }
      int axis = 0;
      if (tmax[1] < tmax[axis]) axis = 1;
      if (tmax[2] < tmax[axis]) axis = 2;
      t = tmax[axis];
      if (!std::isfinite(t)) break;
      cell[axis] += step[axis];
      tmax[axis] += tdelta[axis];
      k = {cell[0], cell[1], cell[2]};
    }
    return false;
  }
};


bool ActualMid360Scanner::SetMap(const pcl::PointCloud<pcl::PointXYZI>::ConstPtr& map)
{
    if (!map || map->empty())
    {
        LOC_ERROR("Input PCD map is empty.");
        return false;
    }

    if (pattern_rays_.empty())
    {
        LOC_ERROR("Call ConfigurePattern before SetMap.");
        return false;
    }

    pcd_voxel_map_ = std::make_shared<PcdVoxelMap>(
        map, pattern_options_.voxel);

    return true;
}


bool ActualMid360Scanner::ScanPcd(const Eigen::Vector3d& sensor_position_map, utils::ScanResult* result,
                                   double body_yaw_rad) const
{
// #ifdef _OPENMP
//     LOC_INFO("OpenMP enabled, version: {}", _OPENMP);
//     LOC_INFO("OpenMP max threads: {}", omp_get_max_threads());

//     #pragma omp parallel num_threads(pattern_options_.threads)
//     {
//         #pragma omp single
//         {
//             LOC_INFO(
//                 "OpenMP actual threads: {}, configured threads: {}",
//                 omp_get_num_threads(),
//                 pattern_options_.threads);
//         }
//     }
// #else
//     LOC_WARN("OpenMP is NOT enabled! Running single-threaded.");
// #endif
//   LOC_INFO("OpenMP max threads: {}", omp_get_max_threads());
//   LOC_INFO("Configured threads: {}", pattern_options_.threads);
  if (!result || !pcd_voxel_map_ || pattern_rays_.empty()){
    LOC_ERROR("Call ConfigurePattern and SetMap, and supply a valid utils::ScanResult.");
    return false;
  }
  if (pattern_options_.max_range <= pattern_options_.min_range || pattern_options_.min_range < 0){
    LOC_ERROR("Invalid ScannerConfig range.");
    return false;
  }
  const std::size_t count = static_cast<std::size_t>(
      std::llround(pattern_options_.duration * pattern_options_.point_rate));
  const std::size_t stride = static_cast<std::size_t>(pattern_options_.stride);
  const std::size_t emitted = (count + stride - 1) / stride;
  std::vector<Eigen::Vector3d> sensor_points(emitted), map_points(emitted);
  std::vector<std::uint8_t> valid(emitted, 0);
  const Eigen::Matrix3d scan_rotation =
      Eigen::AngleAxisd(body_yaw_rad, Eigen::Vector3d::UnitZ()) * R_map_sensor_;
  const auto& vox = *pcd_voxel_map_;
  #pragma omp parallel for schedule(static) num_threads(pattern_options_.threads)
  for (std::int64_t j = 0; j < static_cast<std::int64_t>(emitted); ++j) {
    const std::size_t i = static_cast<std::size_t>(j) * stride;
    const auto& ray = pattern_rays_[(pattern_options_.start_index + i) % pattern_rays_.size()];
    const Eigen::Vector3d direction_map = scan_rotation * ray.direction;
    pcl::PointXYZI hit;
    if (!vox.cast(sensor_position_map, direction_map,
                  pattern_options_.min_range, pattern_options_.max_range, &hit)) continue;
    const Eigen::Vector3d pmap(hit.x, hit.y, hit.z);
    map_points[static_cast<std::size_t>(j)] = pmap;
    sensor_points[static_cast<std::size_t>(j)] = scan_rotation.transpose() * (pmap - sensor_position_map);
    valid[static_cast<std::size_t>(j)] = 1;
  }
  result->points_sensor.clear();
  result->points_map.clear();
  result->points_sensor.reserve(emitted);
  result->points_map.reserve(emitted);
  for (std::size_t j = 0; j < emitted; ++j) {
    if (!valid[j]) continue;
    result->points_sensor.push_back(sensor_points[j]);
    result->points_map.push_back(map_points[j]);
  }
  result->sensor_position_map = sensor_position_map;
  result->rays_cast = emitted;
  result->rays_hit = result->points_sensor.size();
  result->rays_left_map = 0; // unbounded sparse PCD index has no explicit map boundary
  return true;
}



bool ActualMid360Scanner::SavePcd(
    const std::string& path_prefix,
    const utils::ScanResult& scan_result) const
{
    // 1. 检查点云
    if (scan_result.points_sensor.empty()) {
        LOC_ERROR("虚拟扫描点云为空，跳过保存: {}", path_prefix);
        return false;
    }

    if (scan_result.points_sensor.size() !=
        scan_result.points_map.size()) {
        LOC_ERROR("Sensor and map point counts differ.");
        return false;
    }

    // 2. 创建输出目录
    const std::string sensor_path =
        path_prefix + "_sensor.pcd";

    const std::string map_path =
        path_prefix + "_map.pcd";

    const std::string pose_path =
        path_prefix + "_pose.txt";

    try {
        // 3. 构建两份 PCL 点云
        pcl::PointCloud<pcl::PointXYZ> cloud_sensor;
        pcl::PointCloud<pcl::PointXYZ> cloud_map;
        const std::size_t n =scan_result.points_sensor.size();
        cloud_sensor.reserve(n);
        cloud_map.reserve(n);

        for (std::size_t i = 0; i < n; ++i) {
            const auto& ps = scan_result.points_sensor[i];
            const auto& pm = scan_result.points_map[i];

            cloud_sensor.emplace_back(
                ps.x(), ps.y(), ps.z());

            cloud_map.emplace_back(
                pm.x(), pm.y(), pm.z());
        }

        cloud_sensor.width =
            static_cast<std::uint32_t>(n);
        cloud_sensor.height = 1;
        cloud_sensor.is_dense = true;

        cloud_map.width =
            static_cast<std::uint32_t>(n);
        cloud_map.height = 1;
        cloud_map.is_dense = true;

        // 4. 保存雷达坐标系点云
        // if (pcl::io::savePCDFileBinary(
        //         sensor_path, cloud_sensor) < 0) {
        //     LOC_ERROR("Failed to save sensor PCD: {}", sensor_path);
        //     return false;
        // }
        // 5. 保存地图坐标系点云
        if (pcl::io::savePCDFileBinary(
                map_path, cloud_map) < 0) {
            LOC_ERROR("Failed to save map PCD: {}", map_path);
            return false;
        }
        // 6. 保存雷达位姿
        std::ofstream pose_file(pose_path);
        if (!pose_file.is_open()) {
            LOC_ERROR("Failed to open pose file: {}", pose_path);
            return false;
        }
        pose_file << std::fixed << std::setprecision(9);
        pose_file << scan_result.sensor_position_map.x() << " " << scan_result.sensor_position_map.y() << " " << scan_result.sensor_position_map.z() << "\n";
        pose_file.close();
        if (!pose_file) {
            LOC_ERROR("Failed to write pose file: {}", pose_path);
            return false;
        }
        LOC_INFO("Saved virtual scan: {}, points= {}", path_prefix, n);
        return true;
    }
    catch (const std::exception& e) {
        LOC_ERROR("保存虚拟扫描失败: {}", e.what());
        return false;
    }
}



}  // namespace map
}  // namespace reloc