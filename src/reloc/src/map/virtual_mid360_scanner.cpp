#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>

#include "reloc/map/virtual_mid360_scanner.hpp"
#include "reloc/utils/utils_log.hpp"

namespace reloc {
namespace map {


constexpr double kPi = 3.14159265358979323846;
double deg2rad(double d) { return d * kPi / 180.0; }
void setError(std::string* out, const std::string& msg) {
  if (out) *out = msg;
}



VirtualMid360Scanner::VirtualMid360Scanner(const utils::ScannerConfig& config)
    : config_(config) {}

bool VirtualMid360Scanner::Initialize(std::string* error) {
  directions_sensor_.clear();
  if (config_.max_range <= 0.0 || config_.min_range < 0.0 ||
      config_.min_range >= config_.max_range) {
    setError(error, "Require max_range > min_range >= 0.");
    return false;
  }
  // if (config_.direction_csv.empty()) {
  //   if (config_.azimuth_step_deg <= 0.0 || config_.elevation_step_deg <= 0.0 ||
  //       config_.azimuth_max_deg <= config_.azimuth_min_deg ||
  //       config_.elevation_max_deg < config_.elevation_min_deg) {
  //     setError(error, "Invalid angular-grid configuration.");
  //     return false;
  //   }
  //   makeAngularGrid();
  // } else if (!loadDirectionsCsv(error)) {
  //   return false;
  // }

  if (config_.azimuth_step_deg <= 0.0 || config_.elevation_step_deg <= 0.0 ||
        config_.azimuth_max_deg <= config_.azimuth_min_deg ||
        config_.elevation_max_deg < config_.elevation_min_deg) {
      setError(error, "Invalid angular-grid configuration.");
      return false;
  }
  MakeAngularGrid();

  if (directions_sensor_.empty()) {
    setError(error, "No ray directions were generated/loaded.");
    return false;
  }

  const Eigen::AngleAxisd yaw(deg2rad(config_.mount_yaw_deg), Eigen::Vector3d::UnitZ());
  const Eigen::AngleAxisd pitch(deg2rad(config_.mount_pitch_deg), Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd roll(deg2rad(config_.mount_roll_deg), Eigen::Vector3d::UnitX());
  R_map_sensor_ = (yaw * pitch * roll).toRotationMatrix();
  return true;
}

void VirtualMid360Scanner::MakeAngularGrid() {
  // Avoid duplicate -180/+180 direction when using a full 360-degree sweep.
  const double span = config_.azimuth_max_deg - config_.azimuth_min_deg;
  const bool full_circle = span >= 359.999;
  const int n_az = static_cast<int>(std::floor(span / config_.azimuth_step_deg + 1e-9));
  const int n_el = static_cast<int>(std::floor(
      (config_.elevation_max_deg - config_.elevation_min_deg) /
      config_.elevation_step_deg + 1e-9));
  for (int ai = 0; ai <= n_az; ++ai) {
    const double az = config_.azimuth_min_deg + ai * config_.azimuth_step_deg;
    if (full_circle && ai == n_az &&
        std::abs(az - config_.azimuth_max_deg) < 1e-6) continue;
    for (int ei = 0; ei <= n_el; ++ei) {
      const double el = config_.elevation_min_deg + ei * config_.elevation_step_deg;
      const double a = deg2rad(az), e = deg2rad(el);
      Eigen::Vector3d d(std::cos(e) * std::cos(a),
                        std::cos(e) * std::sin(a), std::sin(e));
      directions_sensor_.push_back(d.normalized());
    }
  }
}

// bool VirtualMid360Scanner::loadDirectionsCsv(std::string* error) {
//   std::ifstream in(config_.direction_csv.c_str());
//   if (!in) {
//     setError(error, "Cannot open direction_csv: " + config_.direction_csv);
//     return false;
//   }
//   std::string line;
//   std::size_t line_no = 0;
//   while (std::getline(in, line)) {
//     ++line_no;
//     if (line.empty() || line[0] == '#') continue;
//     std::replace(line.begin(), line.end(), ',', ' ');
//     std::istringstream ss(line);
//     double az = 0.0, el = 0.0;
//     if (!(ss >> az >> el)) {
//       setError(error, "Bad direction CSV row " + std::to_string(line_no) +
//                       "; expected azimuth_deg,elevation_deg");
//       return false;
//     }
//     const double a = deg2rad(az), e = deg2rad(el);
//     directions_sensor_.emplace_back(std::cos(e) * std::cos(a),
//                                     std::cos(e) * std::sin(a),
//                                     std::sin(e));
//     directions_sensor_.back().normalize();
//   }
//   return !directions_sensor_.empty();
// }

bool VirtualMid360Scanner::FirstOccupiedHit(
    const OccupancyGrid3D& grid, const Eigen::Vector3d& origin_map,
    const Eigen::Vector3d& direction_map, Eigen::Vector3d* hit_map,
    bool* left_map) const {
  if (left_map) *left_map = false;
  const Eigen::Vector3d d = direction_map.normalized();
  const Eigen::Vector3d g = (origin_map - grid.origin) / grid.resolution;
  int cell[3] = {static_cast<int>(std::floor(g.x())),
                 static_cast<int>(std::floor(g.y())),
                 static_cast<int>(std::floor(g.z()))};
  const int dims[3] = {grid.nx, grid.ny, grid.nz};
  if (!grid.inBounds(cell[0], cell[1], cell[2])) {
    if (left_map) *left_map = true;
    return false;
  }

  const double o[3] = {origin_map.x(), origin_map.y(), origin_map.z()};
  const double dv[3] = {d.x(), d.y(), d.z()};
  const double org[3] = {grid.origin.x(), grid.origin.y(), grid.origin.z()};
  int step[3] = {0, 0, 0};
  double t_max[3], t_delta[3];
  for (int axis = 0; axis < 3; ++axis) {
    if (dv[axis] > 1e-12) {
      step[axis] = 1;
      const double boundary = org[axis] + (cell[axis] + 1) * grid.resolution;
      t_max[axis] = (boundary - o[axis]) / dv[axis];
      t_delta[axis] = grid.resolution / dv[axis];
    } else if (dv[axis] < -1e-12) {
      step[axis] = -1;
      const double boundary = org[axis] + cell[axis] * grid.resolution;
      t_max[axis] = (boundary - o[axis]) / dv[axis];
      t_delta[axis] = -grid.resolution / dv[axis];
    } else {
      t_max[axis] = std::numeric_limits<double>::infinity();
      t_delta[axis] = std::numeric_limits<double>::infinity();
    }
  }

  double t = 0.0;
  while (t <= config_.max_range) {
    if (!grid.inBounds(cell[0], cell[1], cell[2])) {
      if (left_map) *left_map = true;
      return false;
    }
    // First occupied voxel wins. We record the ray/voxel-entry intersection,
    // not the voxel center, so the return lies on the emitted beam.
    if (grid.at(cell[0], cell[1], cell[2]) != 0) {
      if (t >= config_.min_range) {
        *hit_map = origin_map + t * d;
        return true;
      }
      // Occupied at too-short range: this beam has already hit an obstacle;
      // do not look through it for a farther return.
      return false;
    }
    int axis = 0;
    if (t_max[1] < t_max[axis]) axis = 1;
    if (t_max[2] < t_max[axis]) axis = 2;
    t = t_max[axis];
    cell[axis] += step[axis];
    t_max[axis] += t_delta[axis];
  }
  return false;
}

bool VirtualMid360Scanner::Scan(const OccupancyGrid3D& grid,
    const Eigen::Vector3d& sensor_position_map, utils::ScanResult* result,
    std::string* error) const {
  if (!result) {
    setError(error, "utils::ScanResult pointer is null.");
    return false;
  }
  if (!grid.valid()) {
    setError(error, "Invalid grid dimensions, resolution, or occupancy size.");
    return false;
  }
  const Eigen::Vector3d local =
      (sensor_position_map - grid.origin) / grid.resolution;
  if (local.x() < 0 || local.y() < 0 || local.z() < 0 ||
      local.x() >= grid.nx || local.y() >= grid.ny || local.z() >= grid.nz) {
    setError(error, "Sensor position lies outside the occupancy grid.");
    return false;
  }

  result->points_sensor.clear();
  result->points_map.clear();
  result->sensor_position_map = sensor_position_map;
  result->rays_cast = directions_sensor_.size();
  result->rays_hit = 0;
  result->rays_left_map = 0;
  // LOC_INFO("directions_sensor_: {}", directions_sensor_.size());
  for (const auto& d_sensor : directions_sensor_) {
    const Eigen::Vector3d d_map = R_map_sensor_ * d_sensor;
    Eigen::Vector3d hit_map;
    bool left = false;
    if (FirstOccupiedHit(grid, sensor_position_map, d_map, &hit_map, &left)) {
      const Eigen::Vector3d p_sensor = R_map_sensor_.transpose() *
                                      (hit_map - sensor_position_map);
      // result->points_sensor.emplace_back(p_sensor.cast<float>());
      result->points_sensor.emplace_back(p_sensor);
      // 保存地图坐标系下的点
      result->points_map.emplace_back(hit_map);
      ++result->rays_hit;
    } else if (left) {
      ++result->rays_left_map;
    }
  }
  return true;
}

// bool VirtualMid360Scanner::savePcd(const std::string& path,
//     const utils::ScanResult& scan_result, std::string* error) const {
//   if(scan_result.points_sensor.size()==0)
//   {
//     ROS_INFO("保存 PCD 失败: %s, scan_result has no data", path.c_str());
//     return false;
//   }
  
//   pcl::PointCloud<pcl::PointXYZ> cloud;
//   cloud.reserve(scan_result.points_sensor.size());
//   for (const auto& p : scan_result.points_sensor) {
//     cloud.emplace_back(p.x(), p.y(), p.z());
//   }
//   cloud.width = static_cast<std::uint32_t>(cloud.size());
//   cloud.height = 1;
//   cloud.is_dense = true;
//   if (pcl::io::savePCDFileBinary(path, cloud) < 0) {
//     setError(error, "Failed to save PCD: " + path);
//     return false;
//   }
//   return true;
// }

bool VirtualMid360Scanner::SavePcd(
    const std::string& path_prefix,
    const utils::ScanResult& scan_result,
    std::string* error) const
{
    // namespace fs = std::filesystem;

    // 1. 检查点云
    if (scan_result.points_sensor.empty()) {
        setError(error, "Scan result is empty.");
        LOC_WARN("虚拟扫描点云为空，跳过保存: {}", path_prefix);
        return false;
    }

    if (scan_result.points_sensor.size() !=
        scan_result.points_map.size()) {
        setError(error, "Sensor and map point counts differ.");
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
        // fs::path parent = fs::path(path_prefix).parent_path();

        // if (!parent.empty()) {
        //     fs::create_directories(parent);
        // }

        // 3. 构建两份 PCL 点云
        pcl::PointCloud<pcl::PointXYZ> cloud_sensor;
        pcl::PointCloud<pcl::PointXYZ> cloud_map;

        const std::size_t n =
            scan_result.points_sensor.size();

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
        if (pcl::io::savePCDFileBinary(
                sensor_path, cloud_sensor) < 0) {
            setError(error, "Failed to save sensor PCD: " + sensor_path);
            return false;
        }

        // 5. 保存地图坐标系点云
        if (pcl::io::savePCDFileBinary(
                map_path, cloud_map) < 0) {
            setError(error, "Failed to save map PCD: " + map_path);
            return false;
        }

        // 6. 保存雷达位姿
        std::ofstream pose_file(pose_path);

        if (!pose_file.is_open()) {
            setError(error, "Failed to open pose file: " + pose_path);
            return false;
        }

        pose_file << std::fixed << std::setprecision(9);

        pose_file << scan_result.sensor_position_map.x() << " " << scan_result.sensor_position_map.y() << " " << scan_result.sensor_position_map.z() << "\n";


        // pose_file << "# Sensor position in map frame\n";
        // pose_file << "position_x "
        //           << scan_result.sensor_position_map.x() << "\n";
        // pose_file << "position_y "
        //           << scan_result.sensor_position_map.y() << "\n";
        // pose_file << "position_z "
        //           << scan_result.sensor_position_map.z() << "\n";

        // pose_file << "\n# Rotation: sensor frame to map frame\n";

        // const Eigen::Matrix3d& R =
        //     scan_result.R_map_sensor;

        // pose_file << "rotation_matrix\n";

        // for (int i = 0; i < 3; ++i) {
        //     pose_file << R(i, 0) << " "
        //               << R(i, 1) << " "
        //               << R(i, 2) << "\n";
        // }

        // pose_file << "\n# Scan statistics\n";
        // pose_file << "rays_cast "
        //           << scan_result.rays_cast << "\n";
        // pose_file << "rays_hit "
        //           << scan_result.rays_hit << "\n";
        // pose_file << "rays_left_map "
        //           << scan_result.rays_left_map << "\n";

        pose_file.close();

        if (!pose_file) {
            setError(error, "Failed to write pose file: " + pose_path);
            return false;
        }

        LOC_INFO(
            "Saved virtual scan: {}, points= {}", path_prefix, n);

        return true;
    }
    catch (const std::exception& e) {
        setError(error, e.what());
        LOC_ERROR("保存虚拟扫描失败: {}", e.what());
        return false;
    }
}


}  // namespace map
}  // namespace reloc
