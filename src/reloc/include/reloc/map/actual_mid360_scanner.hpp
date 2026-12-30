#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <string>
#include <vector>
#include <memory>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "reloc/utils/types.hpp"

namespace reloc {
namespace map{



// 射线穿过一个包含地图点的体素：
// ScanPcd()：寻找体素内距离射线足够近的原始地图点，返回该点坐标。
// Scan()：返回射线进入第一个占据体素时的交点坐标。

class ActualMid360Scanner {
public:
    ActualMid360Scanner() = default;

    bool Initialize(const utils::ActualScanConfig& config);
    bool SetMap(const pcl::PointCloud<pcl::PointXYZI>::ConstPtr& map);
    bool ScanPcd(const Eigen::Vector3d& sensor_position_map, utils::ScanResult* result,
                 double body_yaw_rad = 0.0) const;
    bool SavePcd(const std::string& path, const utils::ScanResult& scan) const;


private:
    struct PcdVoxelMap;
    struct PatternRay { Eigen::Vector3d direction; double time; };
    utils::ActualScanConfig pattern_options_;
    std::vector<PatternRay> pattern_rays_;
    std::shared_ptr<const PcdVoxelMap> pcd_voxel_map_;
    Eigen::Matrix3d R_map_sensor_{Eigen::Matrix3d::Identity()};
};

}  // namespace map
}  // namespace reloc