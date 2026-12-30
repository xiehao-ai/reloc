#pragma once
#include "tools/ground_grid.hpp"
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <limits>
#include <vector>
#include <stdexcept>
#include <cmath>

namespace tools {
using PointT = pcl::PointXYZI;
using CloudT = pcl::PointCloud<PointT>;
template <typename Point>
struct GroundExtraction {
  pcl::PointCloud<Point> ground;
  pcl::PointCloud<Point> non_ground;
  CloudT::Ptr ground_grid{new CloudT};
  groundmap::Result dem;
};

template <typename Point>
GroundExtraction<Point> ExtractGround(
    const pcl::PointCloud<Point>& input,
    const groundmap::Options& options = {},
    double origin_x = std::numeric_limits<double>::quiet_NaN(),
    double origin_y = std::numeric_limits<double>::quiet_NaN(),
    double tile_size = std::numeric_limits<double>::quiet_NaN()) {
  if (input.empty()) throw std::invalid_argument("empty input cloud");
  std::vector<groundmap::Point> points;
  points.reserve(input.size());
  for (const auto& p : input) points.push_back({p.x, p.y, p.z});
  GroundExtraction<Point> out;
  out.dem = groundmap::segment(points, options, origin_x, origin_y, tile_size);
  out.ground.reserve(input.size());
  out.non_ground.reserve(input.size());
  for (std::size_t i = 0; i < input.size(); ++i) {
    const auto& p = input[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    (out.dem.is_ground[i] ? out.ground : out.non_ground).push_back(p);
  }
  for (int iy = 0; iy < out.dem.height; ++iy) {
    for (int ix = 0; ix < out.dem.width; ++ix) {
      const auto& c = out.dem.cells[static_cast<std::size_t>(iy)*out.dem.width+ix];
      if (!groundmap::valid(c.elevation) || c.confidence < options.min_confidence) continue;
      PointT p{};
      p.x = static_cast<float>(out.dem.x0 + (ix+0.5)*out.dem.resolution);
      p.y = static_cast<float>(out.dem.y0 + (iy+0.5)*out.dem.resolution);
      p.z = static_cast<float>(c.elevation);
      p.intensity = static_cast<float>(c.confidence);
      out.ground_grid->push_back(p);
    }
  }
  return out;
}
} // namespace tools
