#include "reloc/map/sampling_3d.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include "reloc/utils/utils_log.hpp"

namespace reloc {
namespace map{

constexpr double kPi = 3.14159265358979323846;


double Distance3(const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
  return (a - b).norm();
}

Eigen::Vector3d MakePoint(double x, double y, double z) {
  return Eigen::Vector3d(x, y, z);
}


Sampler::Sampler(const utils::SampleConfig& params) : params_(params), rng_(params.random_seed) {}

void Sampler::SetParams(const utils::SampleConfig& params) {
  params_ = params;
  rng_.seed(params_.random_seed);
}

bool Sampler::Initialize(const OccupancyGrid3D& grid) {
  initialized_ = false;
  if (!grid.valid()) return false;
  if (params_.r_clearance < 0.0 || params_.r_separation < 0.0 ||
      params_.ray_directions <= 0 || params_.ray_max_range <= 0.0 ||
      params_.min_ray_hits < 0 || params_.min_ray_hits > params_.ray_directions ||
      params_.min_expand_dist <= 0.0 ||
      params_.max_expand_dist < params_.min_expand_dist ||
      params_.window_size <= 0 || params_.reference_window_start < 1 ||
      params_.reference_window_end < params_.reference_window_start ||
      params_.stop_ratio < 0.0) return false;
  grid_ = grid;
  rng_.seed(params_.random_seed);
  initialized_ = true;
  return true;
}

bool Sampler::PointToGrid(const Eigen::Vector3d& p, int& x, int& y, int& z) const {
  return grid_.worldToGrid(p, x, y, z);
}

bool Sampler::PointIsFree(const Eigen::Vector3d& p) const {
  int x, y, z;
  return PointToGrid(p, x, y, z) && grid_.isFree(x, y, z);
}

bool Sampler::ClearanceOK(const Eigen::Vector3d& p) const {
  int gx, gy, gz;
  if (!PointToGrid(p, gx, gy, gz) || !grid_.isFree(gx, gy, gz)) return false;
  const int cells = static_cast<int>(std::ceil(params_.r_clearance / grid_.resolution));
  for (int z = std::max(0, gz - cells); z <= std::min(grid_.nz - 1, gz + cells); ++z) {
    for (int y = std::max(0, gy - cells); y <= std::min(grid_.ny - 1, gy + cells); ++y) {
      for (int x = std::max(0, gx - cells); x <= std::min(grid_.nx - 1, gx + cells); ++x) {
        // 遇到占用栅格时，计算其中心点到候选点的距离，如果 < r_clearance 则拒绝
        if (!grid_.isOccupied(x, y, z)) continue;
        const Eigen::Vector3d c = grid_.gridToWorld(x, y, z);
        if (Distance3(p, c) < params_.r_clearance) return false;
      }
    }
  }
  return true;
}

bool Sampler::SeparationOK(const Eigen::Vector3d& p,
                           const std::vector<Eigen::Vector3d>& accepted) const {
  for (const auto& q : accepted) {
    if (Distance3(p, q) < params_.r_separation) return false;
  }
  return true;
}

// 扩展步骤的碰撞检测，在两点连线之间均匀采样（步长 = 分辨率的一半），逐点检查是否都在自由空间
bool Sampler::SegmentFree(const Eigen::Vector3d& a, const Eigen::Vector3d& b) const {
  const double length = Distance3(a, b);
  const double step = std::max(1e-6, grid_.resolution * 0.5);
  const int n = std::max(1, static_cast<int>(std::ceil(length / step)));
  for (int i = 0; i <= n; ++i) {
    const double t = static_cast<double>(i) / n;
    const Eigen::Vector3d p = MakePoint(
        a.x() + t * (b.x() - a.x()), a.y() + t * (b.y() - a.y()), a.z() + t * (b.z() - a.z()));
    if (!PointIsFree(p)) return false;
  }
  return true;
}

bool Sampler::RayHitsOccupied(const Eigen::Vector3d& origin,
                              double dx, double dy, double dz) const {
  const double step = std::max(1e-6, grid_.resolution * 0.5);
  for (double r = step; r <= params_.ray_max_range; r += step) {
    const Eigen::Vector3d p = MakePoint(
        origin.x() + r * dx, origin.y() + r * dy, origin.z() + r * dz);
    int x, y, z;
    if (!PointToGrid(p, x, y, z)) return false;
    if (grid_.isOccupied(x, y, z)) return true;
    // Binary grid has no unknown state. Every in-bounds 0 is treated as free.
  }
  return false;
}

bool Sampler::ObservabilityOK(const Eigen::Vector3d& p) const {
  // Fibonacci sphere directions: a generic spherical ray set, not a Livox Mid-360 pattern.
  int hits = 0;
  const int K = params_.ray_directions;
  const double golden_angle = kPi * (3.0 - std::sqrt(5.0));
  for (int i = 0; i < K; ++i) {
    const double z = 1.0 - 2.0 * (i + 0.5) / K;
    const double radius = std::sqrt(std::max(0.0, 1.0 - z * z));
    const double phi = golden_angle * i;
    if (RayHitsOccupied(p, radius * std::cos(phi), radius * std::sin(phi), z)) {
      ++hits;
      if (hits >= params_.min_ray_hits) return true;
    }
  }
  return params_.min_ray_hits == 0;
}

bool Sampler::ShouldStop(const std::vector<std::size_t>& yields) const {
  const std::size_t ref_end = static_cast<std::size_t>(params_.reference_window_end);
  // Need at least one complete window after the reference windows.
  if (yields.size() <= ref_end) return false;
  double sum = 0.0;
  int count = 0;
  for (int w = params_.reference_window_start; w <= params_.reference_window_end; ++w) {
    sum += static_cast<double>(yields[static_cast<std::size_t>(w - 1)]);
    ++count;
  }
  if (count == 0) return false;
  const double mean = sum / count;
  const double current = static_cast<double>(yields.back());
  return current < params_.stop_ratio * mean;
}

Eigen::Vector3d Sampler::RandomFreePoint() {
  std::uniform_real_distribution<double> ux(
      grid_.origin.x(), grid_.origin.x() + grid_.nx * grid_.resolution);
  std::uniform_real_distribution<double> uy(
      grid_.origin.y(), grid_.origin.y() + grid_.ny * grid_.resolution);
  std::uniform_real_distribution<double> uz(
      grid_.origin.z(), grid_.origin.z() + grid_.nz * grid_.resolution);
  return MakePoint(ux(rng_), uy(rng_), uz(rng_));
}

Eigen::Vector3d Sampler::Steer(const Eigen::Vector3d& from,
                               const Eigen::Vector3d& to) const {
  const double d = Distance3(from, to);
  if (d < 1e-9) return from;
  // std::uniform_real_distribution<double> ext(params_.min_expand_dist, params_.max_expand_dist);
  // This method is const; expansion randomness is selected in sampleRrt.
  const double step = std::min(d, params_.max_expand_dist);
  return MakePoint(from.x() + (to.x() - from.x()) * step / d,
                   from.y() + (to.y() - from.y()) * step / d,
                   from.z() + (to.z() - from.z()) * step / d);
}

bool Sampler::SampleRrt(std::vector<Eigen::Vector3d>& output) {
  output.clear();
  if (!initialized_) return false;

  std::vector<Eigen::Vector3d> tree;
  std::vector<std::size_t> yields;   // 记录每轮窗口的成功采样数（用于停止准则）
  std::uniform_real_distribution<double> ext(params_.min_expand_dist, params_.max_expand_dist);

  // Find an initial root that satisfies all point-level constraints.
  bool found_root = false;
  Eigen::Vector3d root;
  const std::size_t root_trials = std::max<std::size_t>(10000, params_.max_iterations / 10);
  for (std::size_t i = 0; i < root_trials; ++i) {
    root = RandomFreePoint();
    if (ClearanceOK(root) && ObservabilityOK(root)) {
      found_root = true;
      break;
    }
  }
  if (!found_root) return false;

  tree.push_back(root);
  output.push_back(root);

  std::size_t accepted_in_window = 0;
  std::size_t attempts_in_window = 0;
  LOC_INFO("params_.max_iterations: {}", params_.max_iterations);
  for (std::size_t iter = 0; iter < params_.max_iterations; ++iter) {
    if (iter % 1000 == 0){
      LOC_INFO("sample iter: {}", iter);
    }
    
    const Eigen::Vector3d target = RandomFreePoint();

    std::size_t nearest_idx = 0;
    double nearest_d = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < tree.size(); ++i) {
      const double d = Distance3(tree[i], target);
      if (d < nearest_d) { nearest_d = d; nearest_idx = i; }
    }

    const double step = ext(rng_);
    Eigen::Vector3d candidate = tree[nearest_idx];
    if (nearest_d > 1e-9) {
      const double scale = std::min(step, nearest_d) / nearest_d;
      candidate = MakePoint(
          tree[nearest_idx].x() + (target.x() - tree[nearest_idx].x()) * scale,
          tree[nearest_idx].y() + (target.y() - tree[nearest_idx].y()) * scale,
          tree[nearest_idx].z() + (target.z() - tree[nearest_idx].z()) * scale);
    }

    ++attempts_in_window;
    if (Distance3(candidate, tree[nearest_idx]) > 1e-6 &&
        // SegmentFree(tree[nearest_idx], candidate) &&
        ClearanceOK(candidate) &&
        SeparationOK(candidate, output) &&
        ObservabilityOK(candidate)) {
      tree.push_back(candidate);
      output.push_back(candidate);
      ++accepted_in_window;
    }

    if (attempts_in_window >= static_cast<std::size_t>(params_.window_size)) {
      yields.push_back(accepted_in_window);
      accepted_in_window = 0;
      attempts_in_window = 0;
      if (ShouldStop(yields)) break;
    }
  }

  // Keep a partial final window out of the yield statistics, matching complete-window comparison.
  return !output.empty();
}


bool Sampler::SampleRandom(std::vector<Eigen::Vector3d>& output) {
  output.clear();

  if (!initialized_) {
    LOC_ERROR("Sampler is not initialized");
    return false;
  }

  // 复用现有配置：
  // max_iterations : 最大随机候选点数量
  // window_size    : 每批随机候选点数量
  // r_separation   : 采样点之间的最小距离
  // stop_ratio     : 当前批次成功率相对参考批次的停止阈值

  if (params_.window_size <= 0 ||
      params_.max_iterations == 0 ||
      params_.r_separation < 0.0) {
    LOC_ERROR("Invalid random sampling parameters");
    return false;
  }

  std::vector<std::size_t> yields;

  std::size_t accepted_in_window = 0;
  std::size_t attempts_in_window = 0;

  std::size_t free_count = 0;
  std::size_t clearance_count = 0;
  std::size_t observable_count = 0;

  LOC_INFO(
      "Start 3D random sampling, max_iterations={}, window_size={}, "
      "min_dist={}",
      params_.max_iterations,
      params_.window_size,
      params_.r_separation);

  for (std::size_t iter = 0;
       iter < params_.max_iterations;
       ++iter) {

    if (iter % 10000 == 0) {
      LOC_INFO(
          "Random sampling iter={}, accepted={}",
          iter,
          output.size());
    }

    // 1. 在三维地图包围盒内随机生成候选点
    const Eigen::Vector3d candidate = RandomFreePoint();

    ++attempts_in_window;

    // 2. 自由空间检查
    if (!PointIsFree(candidate)) {
      // 不满足条件，直接进入窗口统计
    }
    else {
      ++free_count;

      // 3. 障碍物安全距离检查
      if (ClearanceOK(candidate)) {
        ++clearance_count;

        // 4. 与已有采样点保持最小距离
        if (SeparationOK(candidate, output)) {

          // 5. 可观测性检查
          if (ObservabilityOK(candidate)) {
            ++observable_count;

            output.push_back(candidate);
            ++accepted_in_window;
          }
        }
      }
    }

    // 6. 每 window_size 次候选采样，统计一次
    if (attempts_in_window >=
        static_cast<std::size_t>(params_.window_size)) {

      yields.push_back(accepted_in_window);

      LOC_INFO(
          "Random sampling window={}, accepted_in_window={}, total={}",
          yields.size(),
          accepted_in_window,
          output.size());

      accepted_in_window = 0;
      attempts_in_window = 0;

      // 7. 复用原来的窗口停止条件
      if (ShouldStop(yields)) {
        LOC_INFO(
            "Random sampling stopped by yield ratio");
        break;
      }
    }
  }

  LOC_INFO(
      "3D random sampling finished: "
      "free={}, clearance={}, observable={}, accepted={}",
      free_count,
      clearance_count,
      observable_count,
      output.size());

  return !output.empty();
}


}  // namespace map
}  // namespace reloc