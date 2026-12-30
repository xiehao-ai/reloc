#pragma once

#include <cmath>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace tools {
inline pcl::PointCloud<pcl::PointXYZI> LivoxToCloud(const livox_ros_driver2::msg::CustomMsg& msg)
{
    pcl::PointCloud<pcl::PointXYZI> cloud;
    cloud.reserve(msg.points.size());
    for (const auto& point : msg.points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
            continue;
        pcl::PointXYZI converted;
        converted.x = point.x;
        converted.y = point.y;
        converted.z = point.z;
        converted.intensity = point.reflectivity;
        cloud.push_back(converted);
    }
    return cloud;
}
}  // namespace tools
