#pragma once

#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

#include "reloc/map/grid_map.hpp"
#include "reloc/utils/types.hpp"


namespace reloc{
namespace map {

// Binary occupancy grid, matching the paper's 0/1 representation:
//   0 = free voxel
//   1 = occupied voxel
// Unknown/unobserved space is NOT represented by a third occupancy value.
// To avoid treating unobserved space as free, keep an optional observed mask
// during map construction and only write 0 for voxels confirmed free by ray tracing.
// struct OccupancyGrid3D {
//   int nx = 0, ny = 0, nz = 0;
//   double resolution = 0.2;
//   geometry_msgs::Point origin;  // world coordinate of voxel (0,0,0)
//   std::vector<uint8_t> data;    // values must be 0 or 1

//   bool valid() const;
//   bool inBounds(int x, int y, int z) const;
//   std::size_t index(int x, int y, int z) const;
//   bool isFree(int x, int y, int z) const;
//   bool isOccupied(int x, int y, int z) const;
//   bool worldToGrid(const geometry_msgs::Point& p, int& x, int& y, int& z) const;
//   geometry_msgs::Point gridToWorld(int x, int y, int z) const;
// };







class Sampler {
 public:
  Sampler() = default;
  explicit Sampler(const utils::SampleConfig& params);

  void SetParams(const utils::SampleConfig& params);
  bool Initialize(const OccupancyGrid3D& grid);

  // Generates RRT-based viewpoints subject to:
  //   1) clearance from occupied voxels,
  //   2) pairwise separation between accepted viewpoints,
  //   3) geometric observability via ray-hit count,
  //   4) windowed adaptive termination.
  // Returns false if the grid/parameters are invalid or no safe root is found.
//   bool sampleRrt(std::vector<geometry_msgs::Point>& output);
  bool SampleRrt(std::vector<Eigen::Vector3d>& output);
  bool SampleRandom(std::vector<Eigen::Vector3d>& output);

 private:
  utils::SampleConfig params_;
  OccupancyGrid3D grid_;
  std::mt19937 rng_;
  bool initialized_ = false;

  bool PointToGrid(const Eigen::Vector3d& p, int& x, int& y, int& z) const;
  bool PointIsFree(const Eigen::Vector3d& p) const;
  bool ClearanceOK(const Eigen::Vector3d& p) const;
  bool SeparationOK(const Eigen::Vector3d& p,
                    const std::vector<Eigen::Vector3d>& accepted) const;
  bool SegmentFree(const Eigen::Vector3d& a, const Eigen::Vector3d& b) const;
  bool RayHitsOccupied(const Eigen::Vector3d& origin,
                       double dx, double dy, double dz) const;
  bool ObservabilityOK(const Eigen::Vector3d& p) const;
  bool ShouldStop(const std::vector<std::size_t>& yields) const;
  Eigen::Vector3d RandomFreePoint();
  Eigen::Vector3d Steer(const Eigen::Vector3d& from, const Eigen::Vector3d& to) const;
};

}  // namespace map
}  // ns reloc
