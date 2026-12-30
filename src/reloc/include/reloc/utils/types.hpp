#pragma once

#include <tuple>
#include <vector>
#include <memory>
#include <limits>
#include <iostream>

///// PCL
#include <pcl/point_types.h> //pt
#include <pcl/point_cloud.h> //cloud

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace reloc{
namespace utils{


using PointT = pcl::PointXYZI;
using CloudT = pcl::PointCloud<PointT>;
using CloudPtr = CloudT::Ptr;
using CloudConstPtr = CloudT::ConstPtr;


struct MapConfig
{
    double resolution;
    double padding;
    int min_points_per_voxel;
};


struct SampleConfig {
  // Paper-inspired constraints. Verify r_clearance against the paper's exact
  // experimental setup; 0.5 m is an engineering default, not asserted as paper default.
  double r_clearance = 1.5;   // 无人机安全距离  r_uav + r_safe
  double r_separation = 1.2;   //   // 采样距离间隔（两个采样点之间的距离阈值）  r_sep

  int ray_directions = 64;       // 射线方向数
  double ray_max_range = 30.0;   // 最大射程
  int min_ray_hits = 3;          // 最小命中数量

  double min_expand_dist = 0.4;  // 最小扩展距离
  double max_expand_dist = 2.0;  // 最大扩展距离

  int window_size = 10000;       // 采样窗口大小
  int reference_window_start = 5;  // 参考窗口起始
  int reference_window_end = 10;   // 参考窗口结束
  double stop_ratio = 0.4;    // 停止比率
  std::size_t max_iterations = 200000;

  // Deterministic seed when reproducibility is needed.
  uint32_t random_seed = 7;

  // A candidate must have at least this many ray directions hit occupied voxels.
  // Rays stop at the first occupied voxel. Ray traversal is sampled at half-voxel steps.
};


// CSV-based MID360 scanning; call ConfigurePattern + SetMap once, ScanPcd many times.
struct ActualScanConfig {
    std::string csv_path;
    double duration = 1.0;
    double point_rate = 200000.0;
    double voxel = 0.15;
    double min_range = 0.4;
    double max_range = 0.4;
    std::size_t start_index = 0;
    int stride = 1;
    int threads = 8;
    int min_point_num{2000};
    
    double mount_roll_deg{0.0};
    double mount_pitch_deg{0.0};
    double mount_yaw_deg{0.0};
};

struct ScannerConfig {
  double max_range{50.0};
  // Approximate angular lattice used if direction_csv is empty.
  // MID-360 has a 360-degree horizontal FOV and roughly -7 to +52 degree
  // vertical FOV; confirm these values against your device/firmware and use
  // a calibrated direction CSV for a closer match.
  double azimuth_min_deg{-180.0};
  double azimuth_max_deg{180.0};
  double azimuth_step_deg{0.5};
  double elevation_min_deg{-7.0};
  double elevation_max_deg{52.0};
  double elevation_step_deg{1.0};
  // Sensor mounting orientation relative to map frame, ZYX Euler angles in degrees.
  double mount_roll_deg{0.0};
  double mount_pitch_deg{0.0};
  double mount_yaw_deg{0.0};
  // CSV format: azimuth_deg,elevation_deg (one direction per line; comments # allowed).
  // std::string direction_csv;
  // Minimum range; first-return points closer than this are ignored.
  double min_range{0.1};
  int min_point_num{2000};
};


struct ScanContextConfig
{
    int top_k = 5;
    double lidar_height_offset = 0.0;
    double pc_max_radius = 30.0;
};


/////////////////////  离线建库  /////////////////////
struct OfflineSamplerConfig
{
    MapConfig map_config;
    SampleConfig sample_config;
    ActualScanConfig scanner_config;
    ScanContextConfig sc2_config;
    std::string map_pcd_path;
    std::string log_path;
    std::string database_path;
    std::string viewpoints_csv;
    std::string local_map_manifest_csv;
    std::string blocks_index_csv;
    std::string blocks_dir;
    int yaw_samples = 1;
    bool save_scan_pcd;
};



struct NanoGICPConfig
{
    int nano_thread_number = 0;
    int nano_correspondences_number = 15;
    int nano_max_iter = 32;
    int nano_ransac_max_iter = 5;
    double max_corr_dist = 2.0;
    double icp_score_thr = 10.0;
    double transformation_epsilon = 0.01;
    double euclidean_fitness_epsilon = 0.01;
    double ransac_outlier_rejection_threshold = 1.0;
};


struct QuatroConfig
{
    bool use_optimized_matching = true;
    bool estimat_scale = false;
    int quatro_max_num_corres = 500;
    int quatro_max_iter = 50;
    double quatro_distance_threshold = 30.0;
    double fpfh_normal_radius = 0.5; // It should be 2.5 - 3.0 * `voxel_res`
    double fpfh_radius = 1.0;        // It should be 5.0 * `voxel_res`
    double noise_bound = 0.30;
    double rot_gnc_factor = 1.40;
    double rot_cost_diff_thr = 0.0001;
};


struct MapMatcherConfig
{
    bool enable_quatro = true;
    NanoGICPConfig gicp_config;
    QuatroConfig quatro_config;
};


/////////////////////  在线匹配  /////////////////////
struct SmallGICPConfig
{
    int covariance_neighbors = 20;
    double max_correspondence_distance = 2.0;
    int max_iterations = 100;
    double translation_eps = 0.001;
    double rotation_eps_deg = 0.1;
    int num_threads = 4;
    int min_inliers = 3;
    bool verbose = false;
};

struct YawSearchConfig
{
    bool enabled = false;
    double max_fitness = 0.15;
    double overlap_distance = 0.5;
    double min_overlap = 0.7;
};

struct OnlineLocConfig
{
    MapConfig map_config;
    ActualScanConfig scanner_config;
    MapMatcherConfig matcher_config;
    ScanContextConfig sc2_config;
    std::string map_path;
    std::string query_pcd_path;
    std::string save_log_path;
    std::string database_path;
    bool save_scan_pcd;
    double restore_pitch_to_horizon;
    float registration_voxel_size = 0.5f;
    bool use_coarse_registration = true;
    bool use_raw_query_cloud = false;
    double early_stop_fitness_threshold = 0.0;
    SmallGICPConfig small_gicp;
    YawSearchConfig yaw_search;
};



struct KeyframePose
{
    std::size_t db_id = 0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    
    Eigen::Matrix4d ToMatrix() const{
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
        T.block<3, 3>(0, 0) = orientation.normalized().toRotationMatrix();
        T.block<3, 1>(0, 3) = position;
        return T;
    }
};



struct ScanResult {
  std::vector<Eigen::Vector3d> points_sensor;
  std::vector<Eigen::Vector3d> points_map;
  Eigen::Vector3d sensor_position_map = Eigen::Vector3d::Zero();
  std::size_t rays_cast{0};
  std::size_t rays_hit{0};
  std::size_t rays_left_map{0};
};


}  // namespace utils
}  // namespace reloc
