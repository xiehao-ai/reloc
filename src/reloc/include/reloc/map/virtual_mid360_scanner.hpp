#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <string>
#include <vector>

#include "reloc/map/grid_map.hpp"
#include "reloc/utils/types.hpp"

namespace reloc {
namespace map{


class VirtualMid360Scanner {
 public:
  explicit VirtualMid360Scanner(const utils::ScannerConfig& config);

  // Directions are stored in sensor frame. A calibrated CSV overrides angular-grid sampling.
  bool Initialize(std::string* error = nullptr);
  bool Scan(const OccupancyGrid3D& grid, const Eigen::Vector3d& sensor_position_map,
            utils::ScanResult* result, std::string* error = nullptr) const;
  bool SavePcd(const std::string& path, const utils::ScanResult& scan,
               std::string* error = nullptr) const;

  std::size_t DirectionCount() const { return directions_sensor_.size(); }
  const utils::ScannerConfig& Config() const { return config_; }

 private:
  // bool loadDirectionsCsv(std::string* error);
  void MakeAngularGrid();
  bool FirstOccupiedHit(const OccupancyGrid3D& grid,
                        const Eigen::Vector3d& origin_map,
                        const Eigen::Vector3d& direction_map,
                        Eigen::Vector3d* hit_map,
                        bool* left_map) const;

  utils::ScannerConfig config_;
  std::vector<Eigen::Vector3d> directions_sensor_;
  Eigen::Matrix3d R_map_sensor_{Eigen::Matrix3d::Identity()};
};

}  // namespace map
}  // namespace reloc
