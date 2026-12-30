#include "reloc/utils/utils_log.hpp"
#include "reloc/utils/common.hpp"

#include <chrono>
#include <fstream>
#include <filesystem>
#include <system_error>

#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <small_gicp/ann/kdtree_omp.hpp>
#include <small_gicp/registration/registration_helper.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/features/fpfh_omp.h>
#include <pcl/registration/sample_consensus_prerejective.h>
#include <pcl/search/kdtree.h>
#include <pcl/common/transforms.h>

#include "reloc/loc/online_localization.hpp"



// Map block CSV schema (actual project format):
// id,grid_x,grid_y,min_x,min_y,max_x,max_y,points,pcd_file
// Coordinates are in the global map frame; relative pcd_file paths are
// resolved relative to the CSV directory (or its blocks/ subdirectory).
namespace {

using Clock = std::chrono::steady_clock;
constexpr double kLocalMapRadius = 30.0;
constexpr int kNoValidCandidate = -7;

class StageTimer {
public:
    explicit StageTimer(std::string scope, const char* stage, Clock::time_point start = Clock::now())
        : scope_(std::move(scope)), stage_(stage), start_(start), stage_start_(start) {}

    void next(const char* stage) {
        const auto now = Clock::now();
        log(stage_, stage_start_, now);
        stage_ = stage;
        stage_start_ = Clock::now();
    }

    ~StageTimer() {
        const auto end = Clock::now();
        log(stage_, stage_start_, end);
        log("total", start_, end);
    }

private:
    void log(const char* stage, Clock::time_point start, Clock::time_point end) const {
        const double ms = std::chrono::duration<double, std::milli>(end - start).count();
        LOC_INFO("[Timing] {} {}: {:.3f} ms", scope_, stage, ms);
    }

    std::string scope_;
    const char* stage_;
    Clock::time_point start_, stage_start_;
};

using Cloud = reloc::utils::CloudT;
using Point = Cloud::PointType;
using Feature = pcl::FPFHSignature33;
using FeatureCloud = pcl::PointCloud<Feature>;

struct MapBlock {
    double xmin = 0, xmax = 0, ymin = 0, ymax = 0;
    std::filesystem::path pcd;
    int id = -1;
    std::size_t declared_points = 0;
};

std::string Trim(std::string s) {
    const auto first = s.find_first_not_of(" \t\r\n\"");
    if (first == std::string::npos) return {};
    const auto last = s.find_last_not_of(" \t\r\n\"");
    return s.substr(first, last - first + 1);
}

std::string Normalize(std::string s) {
    s = Trim(s);
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::vector<std::string> SplitCsv(const std::string& line) {
    // Handles quoted fields and commas in quoted paths.
    std::vector<std::string> fields;
    std::string field;
    bool quoted = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
        const char c = line[i];
        if (c == '"') {
            if (quoted && i + 1 < line.size() && line[i + 1] == '"') {
                field.push_back('"'); ++i;
            } else {
                quoted = !quoted;
            }
        } else if (c == ',' && !quoted) {
            fields.push_back(Trim(field)); field.clear();
        } else {
            field.push_back(c);
        }
    }
    fields.push_back(Trim(field));
    return fields;
}

int Column(const std::vector<std::string>& header,
           std::initializer_list<const char*> aliases) {
    for (std::size_t i = 0; i < header.size(); ++i)
        for (const char* alias : aliases)
            if (Normalize(header[i]) == alias) return static_cast<int>(i);
    return -1;
}

bool LoadMapBlocks(const std::filesystem::path& csv_path,
                   std::vector<MapBlock>& blocks) {
    std::ifstream in(csv_path);
    if (!in) return false;
    std::string line;
    if (!std::getline(in, line)) return false;
    const auto header = SplitCsv(line);
    const int block_id = Column(header, {"id", "block_id"});
    const int point_count = Column(header, {"points", "point_count"});
    const int xmin = Column(header, {"min_x", "xmin", "x_min"});
    const int xmax = Column(header, {"max_x", "xmax", "x_max"});
    const int ymin = Column(header, {"min_y", "ymin", "y_min"});
    const int ymax = Column(header, {"max_y", "ymax", "y_max"});
    const int path = Column(header, {"pcd_path", "path", "file_path", "pcd_file"});
    if (xmin < 0 || xmax < 0 || ymin < 0 || ymax < 0 || path < 0) {
        LOC_ERROR("Unsupported blocks_index.csv header: {}", line);
        LOC_ERROR("Expected columns: id,grid_x,grid_y,min_x,min_y,max_x,max_y,points,pcd_file");
        return false;
    }
    const int max_col = std::max({xmin, xmax, ymin, ymax, path, block_id, point_count});
    std::size_t line_no = 1;
    while (std::getline(in, line)) {
        ++line_no;
        if (Trim(line).empty() || Trim(line)[0] == '#') continue;
        const auto f = SplitCsv(line);
        if (static_cast<int>(f.size()) <= max_col) {
            LOC_ERROR("Malformed block CSV row {}", line_no);
            return false;
        }
        try {
            MapBlock b;
            if (block_id >= 0) b.id = std::stoi(f[block_id]);
            if (point_count >= 0) b.declared_points = std::stoull(f[point_count]);
            b.xmin = std::stod(f[xmin]); b.xmax = std::stod(f[xmax]);
            b.ymin = std::stod(f[ymin]); b.ymax = std::stod(f[ymax]);
            if (!std::isfinite(b.xmin) || !std::isfinite(b.xmax) ||
                !std::isfinite(b.ymin) || !std::isfinite(b.ymax) ||
                b.xmin > b.xmax || b.ymin > b.ymax) return false;
            b.pcd = std::filesystem::path(f[path]);
            if (b.pcd.is_relative()) {
                const auto relative_path = b.pcd;
                b.pcd = csv_path.parent_path() / relative_path;
                // Some map exporters put block PCDs in a sibling "blocks" folder.
                if (!std::filesystem::exists(b.pcd)) {
                    const auto alt = csv_path.parent_path() / "blocks" / relative_path;
                    if (std::filesystem::exists(alt)) b.pcd = alt;
                }
            }
            blocks.push_back(std::move(b));
        } catch (const std::exception& e) {
            LOC_ERROR("Invalid block CSV row {}: {}", line_no, e.what());
            return false;
        }
    }
    return !blocks.empty();
}

bool CircleIntersectsBlock(double cx, double cy, double radius,
                           const MapBlock& b) {
    const double px = std::max(b.xmin, std::min(cx, b.xmax));
    const double py = std::max(b.ymin, std::min(cy, b.ymax));
    const double dx = cx - px, dy = cy - py;
    return dx * dx + dy * dy <= radius * radius;
}

bool ExtractMapCircle(const std::vector<MapBlock>& blocks,
                      double cx, double cy, double radius,
                      reloc::utils::CloudT& output) {
    output.clear();
    const double r2 = radius * radius;
    std::size_t selected = 0;
    for (const auto& b : blocks) {
        if (!CircleIntersectsBlock(cx, cy, radius, b)) continue;
        ++selected;
        LOC_INFO("Loading block id={}, file={}, declared_points={}",
                 b.id, b.pcd.string(), b.declared_points);
        reloc::utils::CloudT block_cloud;
        if (pcl::io::loadPCDFile<reloc::utils::PointT>(b.pcd.string(), block_cloud) < 0) {
            LOC_ERROR("Failed to load block: {}", b.pcd.string());
            return false;
        }
        for (const auto& p : block_cloud.points) {
            if (!pcl::isFinite(p)) continue;
            const double dx = static_cast<double>(p.x) - cx;
            const double dy = static_cast<double>(p.y) - cy;
            if (dx * dx + dy * dy <= r2) output.push_back(p);
        }
    }
    output.width = static_cast<std::uint32_t>(output.size());
    output.height = 1;
    output.is_dense = false;
    LOC_INFO("Map blocks selected: {}, cropped map points: {}", selected, output.size());
    return selected > 0 && !output.empty();
}


void FilterCloudByMapHeight(const reloc::utils::CloudT& input,
                            double center_z,
                            double half_height,
                            reloc::utils::CloudT& output) {
    output.clear();
    output.reserve(input.size());
    for (const auto& p : input.points) {
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
            std::abs(static_cast<double>(p.z) - center_z) <= half_height) {
            output.push_back(p);
        }
    }
    output.width = static_cast<std::uint32_t>(output.size());
    output.height = 1;
    output.is_dense = true;
}


bool ComputeFPFH(const Cloud::ConstPtr& cloud, double normal_radius,
                 double feature_radius, FeatureCloud::Ptr& features) {
    if (!cloud || cloud->size() < 100 || normal_radius <= 0 ||
        feature_radius <= normal_radius) return false;

    auto tree = pcl::search::KdTree<Point>::Ptr(new pcl::search::KdTree<Point>());
    auto normals = pcl::PointCloud<pcl::Normal>::Ptr(new pcl::PointCloud<pcl::Normal>());
    pcl::NormalEstimationOMP<Point, pcl::Normal> ne;
    ne.setInputCloud(cloud);
    ne.setSearchMethod(tree);
    ne.setRadiusSearch(normal_radius);
    ne.compute(*normals);

    pcl::FPFHEstimationOMP<Point, pcl::Normal, Feature> fe;
    fe.setInputCloud(cloud);
    fe.setInputNormals(normals);
    fe.setSearchMethod(pcl::search::KdTree<Point>::Ptr(new pcl::search::KdTree<Point>()));
    fe.setRadiusSearch(feature_radius);
    features.reset(new FeatureCloud());
    fe.compute(*features);
    return features->size() == cloud->size();
}

// Score rotations about the SC sensor position and any available Quatro pose.
Eigen::Matrix4d SelectCoarseCorrection(const Cloud& source, const Cloud::ConstPtr& target,
                                      const Eigen::Vector3d& sensor_origin, double max_distance,
                                      const Eigen::Matrix4d* quatro_correction, bool search_yaw) {
    pcl::KdTreeFLANN<Point> tree;
    tree.setInputCloud(target);
    const double cap = max_distance * max_distance;
    constexpr std::size_t sample_budget = 1024;
    const std::size_t stride = std::max<std::size_t>(1, (source.size() + sample_budget - 1) / sample_budget);
    const std::size_t samples = (source.size() + stride - 1) / stride;
    auto clipped_mse = [&](const Eigen::Matrix4d& transform) {
        std::vector<int> index(1);
        std::vector<float> squared_distance(1);
        const Eigen::Matrix4f tf = transform.cast<float>();
        double sum = 0.0;
        for (std::size_t i = 0; i < source.size(); i += stride) {
            const auto& point = source[i];
            Point query = point;
            query.getVector4fMap() = tf * point.getVector4fMap();
            sum += tree.nearestKSearch(query, 1, index, squared_distance)
                ? std::min(cap, static_cast<double>(squared_distance.front())) : cap;
        }
        return sum / samples;
    };
    Eigen::Matrix4d best = Eigen::Matrix4d::Identity();
    const double initial_error = clipped_mse(best);
    double best_error = initial_error;
    const char* selected = "sc_initial";
    auto consider = [&](const Eigen::Matrix4d& pose, const char* name) {
        const double error = clipped_mse(pose);
        if (error < best_error) {
            best_error = error;
            best = pose;
            selected = name;
        }
    };
    if (quatro_correction) {
        consider(*quatro_correction, "quatro");
        Eigen::Matrix4d anchored = *quatro_correction;
        anchored.block<3, 1>(0, 3) = sensor_origin - anchored.block<3, 3>(0, 0) * sensor_origin;
        consider(anchored, "quatro_rotation_at_sc_position");
    }
    if (search_yaw) {
        constexpr int yaw_step_deg = 15;
        for (int deg = -180; deg < 180; deg += yaw_step_deg) {
            if (deg == 0 && !quatro_correction)
                continue;  // The SC pose has already been scored.
            Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
            const Eigen::Matrix3d rotation = Eigen::AngleAxisd(deg * M_PI / 180.0,
                                                               Eigen::Vector3d::UnitZ()).toRotationMatrix();
            pose.block<3, 3>(0, 0) = rotation;
            pose.block<3, 1>(0, 3) = sensor_origin - rotation * sensor_origin;
            consider(pose, "yaw_search_at_sc_position");
        }
    }
    LOC_INFO("Initial pose verification: clipped MSE initial={}, selected={} ({}), samples={}",
             initial_error, best_error, selected, samples);
    return best;
}

bool RansacFPFHCorrection(const Cloud& source, const Cloud& target,
                         Eigen::Matrix4d& T_correction, double& inlier_fraction, StageTimer& timer) {
    T_correction.setIdentity();
    inlier_fraction = 0.0;
    auto src = Cloud::Ptr(new Cloud(source));
    auto tgt = Cloud::Ptr(new Cloud(target));
    FeatureCloud::Ptr src_f, tgt_f;
    constexpr double normal_radius = 0.8;
    constexpr double feature_radius = 2.0;
    if (!ComputeFPFH(src, normal_radius, feature_radius, src_f) ||
        !ComputeFPFH(tgt, normal_radius, feature_radius, tgt_f)) return false;

    timer.next("ransac");
    pcl::SampleConsensusPrerejective<Point, Point, Feature> ransac;
    ransac.setInputSource(src);
    ransac.setSourceFeatures(src_f);
    ransac.setInputTarget(tgt);
    ransac.setTargetFeatures(tgt_f);
    ransac.setMaximumIterations(50000);
    ransac.setNumberOfSamples(3);
    ransac.setCorrespondenceRandomness(5);
    ransac.setSimilarityThreshold(0.9f);
    ransac.setMaxCorrespondenceDistance(1.2f);
    ransac.setInlierFraction(0.20f);

    Cloud output;
    ransac.align(output);
    if (!ransac.hasConverged()) return false;
    T_correction = ransac.getFinalTransformation().cast<double>();
    inlier_fraction = static_cast<double>(ransac.getInliers().size()) /
                      static_cast<double>(src->size());
    return T_correction.allFinite();
}
} // namespace


namespace reloc{
namespace loc{


bool OnlineLoc::CreateLog(){
    if(utils::Logger::instance().Init("Global_reloc", config_.save_log_path) < 0){
        std::cerr << "Log initialization failed" << std::endl;
        return false;
    }
    else{
        LOC_INFO("Log name: {}", "Global_reloc");
        return true;
    }
}


bool OnlineLoc::CreateOutputDirectories(){
    std::error_code ec;
    // 验证路径确实是目录
    if (!std::filesystem::is_directory(config_.database_path, ec) || ec){
        LOC_INFO("Invalid output directory: {}", config_.database_path);
        return false;
    }
    LOC_INFO("Output directory ready: {}", config_.database_path);

    return true;
}



bool OnlineLoc::Initialize(const utils::OnlineLocConfig& config){
    const auto start = Clock::now();
    config_ = config;
    if (!CreateOutputDirectories())
        return false;

    if (!CreateLog())
        return false;
    
    StageTimer timer("initialize", "setup", start);
    PrintOnlineLocConfig(config_);

    scanner_.reset();
    if (!config_.use_raw_query_cloud) {
        scanner_ = std::make_unique<map::ActualMid360Scanner>();
        if (!scanner_->Initialize(config_.scanner_config)) {
            scanner_.reset();
            return false;
        }
    }
    matcher_ = std::make_unique<matcher::MapMatcher>(config_.matcher_config);

    sc_manager_.PC_MAX_RADIUS = config_.sc2_config.pc_max_radius;
    timer.next("load_sc_database");
    if (!sc_manager_.LoadDatabase(config_.database_path + "/scan_context.bin")){
        LOC_ERROR("Failed to load SC database");
        return false;
    }
    timer.next("build_sc_index");
    sc_manager_.buildSearchTree();

    timer.next("load_panorama_index");
    panorama_available_ = panorama_index_.Load(config_.database_path, sc_manager_.DatabaseSize());
    if (!panorama_available_) {
        LOC_WARN("Panorama index unavailable for {}. Using Scan Context. Run build_panorama_index to enable Panorama.",
                 config_.database_path);
    }
    return true;
}


int OnlineLoc::Run(){
    utils::CloudPtr query_pcd(new utils::CloudT);
    if (pcl::io::loadPCDFile<pcl::PointXYZI>(config_.query_pcd_path, *query_pcd) < 0){
        LOC_ERROR("Failed to load query pcd: {}", config_.query_pcd_path);
        return -3;
    }

    OnlineLocResult result;
    return Run(query_pcd, result);
}

int OnlineLoc::Run(const utils::CloudConstPtr& query_pcd, OnlineLocResult& result, bool require_geometry,
                   const std::string& output_dir) {
    result = OnlineLocResult{};
    if (!matcher_ || (!config_.use_raw_query_cloud && !scanner_)) {
        LOC_ERROR("Failed to initialize");
        return -1;
    }
    const std::string res_dir = output_dir.empty() ? config_.database_path + "/res/" : output_dir + "/";
    bool save_pcd = config_.save_scan_pcd;
    if (save_pcd) {
        std::error_code ec;
        std::filesystem::create_directories(res_dir, ec);
        if (ec) {
            LOC_ERROR("Cannot save intermediate files in {}: {}", res_dir, ec.message());
            save_pcd = false;
        }
    }
    StageTimer timer("online", "downsample_and_index_query");
    const float voxel_leaf_size = config_.registration_voxel_size;
    utils::CloudPtr query_downsampled(new utils::CloudT);
    if (!utils::DownsampleCloud(
            query_pcd,
            query_downsampled,
            voxel_leaf_size))
    {
        LOC_ERROR("Failed to downsample query cloud");
        return -3;
    }
    LOC_INFO("Query downsample: {} -> {} points", query_pcd->size(), query_downsampled->size());

    pcl::KdTreeFLANN<pcl::PointXYZI> query_pcd_kdtree;
    query_pcd_kdtree.setInputCloud(query_downsampled);


    timer.next("crop_query");
    utils::CloudT query_local_map;
    if (!map::ExtractLocalMap(query_downsampled, query_pcd_kdtree, Eigen::Vector3d::Zero(),
                              kLocalMapRadius, query_local_map)) {
        LOC_ERROR("Failed to crop query cloud");
        return -3;
    }
    if (save_pcd)
        pcl::io::savePCDFileBinary(res_dir + "query_local_map.pcd", query_local_map);

    timer.next("level_query");
    const double pitch = config_.restore_pitch_to_horizon * (M_PI / 180.0);
    Eigen::Matrix4d T_body_lidar = Eigen::Matrix4d::Identity();
    T_body_lidar.block<3, 3>(0, 0) = Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const Eigen::Matrix4f T_level = T_body_lidar.cast<float>();
    utils::CloudT level_cloud;
    pcl::transformPointCloud(*query_pcd, level_cloud, T_level);

    auto save_query_descriptor = [&] {
        if (!save_pcd)
            return;
        timer.next("save_query_and_descriptor_image");
        if (pcl::io::savePCDFileBinary(res_dir + "query_scan.pcd", level_cloud) < 0)
            LOC_ERROR("Failed to save sensor PCD");
        if (!utils::SaveScanContextImage(res_dir + "query_scan.jpg", sc_manager_.makeScancontext(level_cloud)))
            LOC_ERROR("Save query sc image error");
    };
    save_query_descriptor();

    timer.next("load_keyframe_poses");
    std::vector<utils::KeyframePose> keyframe_poses;
    if (!utils::LoadKeyframePoses(config_.database_path + "/keyframe_poses.txt", keyframe_poses) ||
        keyframe_poses.size() != sc_manager_.DatabaseSize()) {
        LOC_ERROR("Invalid keyframe poses or inconsistent Scan Context database");
        return -4;
    }
    LOC_INFO("keyframe_poses.size: {}", keyframe_poses.size());

    // Each pass verifies at most top_k positions, regardless of how many yaws were sampled.
    auto select_positions = [&](const std::vector<std::pair<int, float>>& ranked) {
        std::vector<std::pair<int, float>> candidates;
        for (const auto& match : ranked) {
            if (candidates.size() >= config_.sc2_config.top_k)
                break;
            const auto& position = keyframe_poses.at(match.first).position;
            const bool seen = std::any_of(candidates.begin(), candidates.end(), [&](const auto& previous) {
                return keyframe_poses[previous.first].position == position;
            });
            if (!seen)
                candidates.push_back(match);
        }
        return candidates;
    };

    if (panorama_available_) {
        timer.next("panorama_retrieval");
        auto candidates = select_positions(panorama_index_.Rank(level_cloud));
        if (!candidates.empty()) {
            auto query_context = sc_manager_.makeScancontext(level_cloud);
            const double sector_radians = sc_manager_.PC_UNIT_SECTORANGLE * (M_PI / 180.0);
            for (auto& [id, yaw] : candidates) {
                auto saved_context = sc_manager_.GetScanContext(id);
                const auto alignment = sc_manager_.distanceBtnScanContext(query_context, saved_context);
                yaw = static_cast<float>(alignment.second * sector_radians);
            }
            timer.next("verify_panorama_candidates");
            const int status = VerifyCandidates(candidates, keyframe_poses, query_local_map, T_body_lidar,
                                                require_geometry, save_pcd, res_dir, result);
            if (status == 0)
                LOC_INFO("Relocalization success: descriptor=panorama, candidate={}, score={}",
                         result.candidate_idx, result.fitness);
            if (status != kNoValidCandidate)
                return status;
        }
        LOC_INFO("Panorama did not yield a valid pose; trying Scan Context on the same query");
    }

    if (!config_.use_raw_query_cloud) {
        timer.next("virtual_scan_index");
        if (!scanner_->SetMap(query_pcd)) {
            LOC_ERROR("Failed to index query cloud for virtual scanning");
            return -3;
        }
        timer.next("virtual_scan");
        Eigen::Vector3d sensor_position(0.0, 0.0, 0.0);
        utils::ScanResult scan_res;
        if (!scanner_ -> ScanPcd(sensor_position, &scan_res)) {
            LOC_INFO("Query scan is failed");
            return -3;
        }

        if (scan_res.points_sensor.empty()) {
            LOC_ERROR("Virtual query scan has no returns");
            return -3;
        }
        if (save_pcd) {
            timer.next("save_virtual_scan");
            scanner_->SavePcd(res_dir + "query", scan_res);
        }
        utils::CloudPtr virtual_cloud(new utils::CloudT);
        EigenToPcl(scan_res.points_sensor, *virtual_cloud);
        pcl::transformPointCloud(*virtual_cloud, level_cloud, T_level);
        save_query_descriptor();
    }

    timer.next("scan_context_retrieval");
    const auto candidates = select_positions(sc_manager_.QueryTopkKeyframeIDs(level_cloud, keyframe_poses.size()));
    if (candidates.empty()) {
        LOC_ERROR("No valid Scan Context retrieval candidates");
        return -4;
    }
    timer.next("verify_scan_context_candidates");
    const int status = VerifyCandidates(candidates, keyframe_poses, query_local_map, T_body_lidar,
                                        require_geometry, save_pcd, res_dir, result);
    if (status == 0)
        LOC_INFO("Relocalization success: descriptor=scan_context, candidate={}, score={}",
                 result.candidate_idx, result.fitness);
    else if (status == kNoValidCandidate)
        LOC_ERROR("Relocalization failed: no valid candidate");
    return status;
}


int OnlineLoc::VerifyCandidates(const std::vector<std::pair<int, float>>& candidates,
                                const std::vector<utils::KeyframePose>& keyframe_poses,
                                const utils::CloudT& query_local_map, const Eigen::Matrix4d& T_body_lidar,
                                bool require_geometry, bool save_pcd, const std::string& res_dir,
                                OnlineLocResult& result)
{
    namespace fs = std::filesystem;
    fs::path index_path(config_.map_path);
    if (fs::is_directory(index_path)) {
        const fs::path singular = index_path / "block_index.csv";
        index_path = fs::exists(singular) ? singular : index_path / "blocks_index.csv";
    }
    LOC_INFO("Using map block index: {}", index_path.string());
    std::vector<MapBlock> blocks;
    if (!LoadMapBlocks(index_path, blocks)) {
        LOC_ERROR("Failed to load blocks index: {}", index_path.string());
        return -5;
    }

    double best_score = std::numeric_limits<double>::infinity();
    const float voxel_leaf_size = config_.registration_voxel_size;
    for (std::size_t i = 0; i < candidates.size(); ++i)
    {
        LOC_INFO(
            "Candidate {}: index={}, yaw={} rad",
            i + 1,
            candidates[i].first,
            candidates[i].second);
        
        const int candidate_idx = candidates[i].first;
        StageTimer candidate_timer("candidate=" + std::to_string(candidate_idx), "load_and_crop_map");
        const double yaw_diff = candidates[i].second;

        const Eigen::Matrix4d T_map_keyframe = keyframe_poses[candidate_idx].ToMatrix();
        if (!T_map_keyframe.allFinite())
            continue;
        const double cx = T_map_keyframe(0, 3);
        const double cy = T_map_keyframe(1, 3);
        LOC_INFO("Matched keyframe center: x={}, y={}, z={}", cx, cy, T_map_keyframe(2, 3));

        utils::CloudT local_map_raw;
        if (!ExtractMapCircle(blocks, cx, cy, kLocalMapRadius, local_map_raw) ||
            local_map_raw.size() < 10000) {
            LOC_WARN("Insufficient map points within {} m of candidate {}", kLocalMapRadius, candidate_idx);
            continue;
        }

        candidate_timer.next("downsample_map");
        utils::CloudPtr local_map_ptr(new utils::CloudT(local_map_raw));
        utils::CloudPtr local_map_downsampled(new utils::CloudT);
        if (!utils::DownsampleCloud(local_map_ptr, local_map_downsampled, voxel_leaf_size) ||
            local_map_downsampled->size() < 1000) {
            LOC_WARN("Insufficient downsampled map points for candidate {}", candidate_idx);
            continue;
        }
        LOC_INFO("Local map points: raw={}, downsampled={}", local_map_raw.size(), local_map_downsampled->size());
        const auto candidate_id = std::to_string(candidate_idx);
        if (save_pcd) {
            candidate_timer.next("save_local_map");
            pcl::io::savePCDFileBinary(res_dir + "local_map_" + candidate_id + ".pcd", *local_map_downsampled);
        }


        candidate_timer.next("initial_alignment");
        Eigen::Matrix4d T_yaw = Eigen::Matrix4d::Identity();
        T_yaw.block<3, 3>(0, 0) =
            Eigen::AngleAxisd(
                yaw_diff,
                Eigen::Vector3d::UnitZ()
            ).toRotationMatrix();
        const Eigen::Matrix4d T_initial = T_map_keyframe * T_yaw * T_body_lidar;
        utils::CloudT aligned_init_cloud;
        pcl::transformPointCloud(
            query_local_map,
            aligned_init_cloud,
            T_initial
        );

        if (save_pcd) {
            candidate_timer.next("save_initial_alignment");
            pcl::io::savePCDFileBinary(res_dir + "res_reloc_init_" + candidate_id + ".pcd", aligned_init_cloud);
        }

        // =========================================================
        // 8. 先尝试航向搜索，必要时回退到 Quatro 或 FPFH + RANSAC
        // =========================================================
        const auto& yaw_search = config_.yaw_search;
        const bool yaw_first = config_.use_coarse_registration && yaw_search.enabled;
        const bool verify_geometry = yaw_first || require_geometry;
        const Eigen::Vector3d sensor_origin = T_initial.block<3, 1>(0, 3);
        const double max_correspondence_distance = config_.small_gicp.max_correspondence_distance;
        Eigen::Matrix4d coarse_correction = Eigen::Matrix4d::Identity();
        Eigen::Matrix4d final_pose;
        RegistrationQuality quality;
        auto pose_fitness = [&] {
            return require_geometry ? quality.clipped_fitness : quality.fitness;
        };
        auto passes_geometry = [&] {
            return pose_fitness() < yaw_search.max_fitness && quality.overlap >= yaw_search.min_overlap;
        };

        bool yaw_accepted = false;
        if (yaw_first) {
            candidate_timer.next("yaw_search");
            coarse_correction = SelectCoarseCorrection(aligned_init_cloud, local_map_downsampled,
                sensor_origin, max_correspondence_distance, nullptr, true);
            candidate_timer.next("yaw_gicp");
            const bool converged = RegisterGICP(aligned_init_cloud, *local_map_downsampled, coarse_correction,
                                                final_pose, quality);
            yaw_accepted = converged && passes_geometry();
            LOC_INFO("Candidate {} yaw search: converged={}, fitness={}, clipped_fitness={}, overlap={}, accepted={}",
                     candidate_idx, converged, quality.fitness, quality.clipped_fitness, quality.overlap, yaw_accepted);
            if (!yaw_accepted) {
                LOC_INFO("Candidate {} falling back to {}", candidate_idx,
                         config_.matcher_config.enable_quatro ? "Quatro" : "FPFH + RANSAC");
                coarse_correction.setIdentity();
            }
        }

        if (config_.use_coarse_registration && !yaw_accepted) {
            candidate_timer.next("height_filter");
            constexpr double height_half_range = 4.0;
            const double sample_z = T_map_keyframe(2, 3);
            utils::CloudT query_height_filtered;
            utils::CloudT map_height_filtered;
            FilterCloudByMapHeight(aligned_init_cloud, sample_z, height_half_range, query_height_filtered);
            FilterCloudByMapHeight(*local_map_downsampled, sample_z, height_half_range, map_height_filtered);

            if (save_pcd) {
                candidate_timer.next("save_height_filtered_clouds");
                if (!query_height_filtered.empty())
                    pcl::io::savePCDFileBinary(res_dir + "query_local_height_" + candidate_id + ".pcd", query_height_filtered);
                if (!map_height_filtered.empty())
                    pcl::io::savePCDFileBinary(res_dir + "res_local_height_" + candidate_id + ".pcd", map_height_filtered);
            }

            LOC_INFO("Candidate {}: sample_z={}, height=[{}, {}], "
                    "query {} -> {}, map {} -> {}",
                    candidate_idx, sample_z,
                    sample_z - height_half_range, sample_z + height_half_range,
                    aligned_init_cloud.size(), query_height_filtered.size(),
                    local_map_downsampled->size(), map_height_filtered.size());

            if (query_height_filtered.size() < 1000 || map_height_filtered.size() < 1000) {
                LOC_ERROR("Too few points after height filtering for candidate {}", candidate_idx);
                continue;
            }

            const bool use_quatro = config_.matcher_config.enable_quatro;
            bool coarse_ok;
            if (use_quatro) {
                candidate_timer.next("quatro");
                coarse_ok = RegisterQuatro(query_height_filtered, map_height_filtered, coarse_correction);
                if (coarse_ok) {
                    candidate_timer.next("verify_quatro_pose");
                    coarse_correction = SelectCoarseCorrection(aligned_init_cloud, local_map_downsampled,
                        sensor_origin, max_correspondence_distance, &coarse_correction, !yaw_first);
                }
            } else {
                candidate_timer.next("fpfh_features");
                double inlier_fraction = 0.0;
                coarse_ok = RansacFPFHCorrection(query_height_filtered, map_height_filtered,
                                                 coarse_correction, inlier_fraction, candidate_timer);
            }
            if (!coarse_ok && yaw_first) {
                LOC_INFO("Coarse registration fallback failed for candidate {}", candidate_idx);
                continue;
            }
            if (!coarse_ok) {
                LOC_INFO("{} failed for candidate {}, refining from SC initial pose",
                         use_quatro ? "Quatro" : "RANSAC", candidate_idx);
                coarse_correction.setIdentity();
            }
        }

        if (save_pcd && config_.use_coarse_registration) {
            candidate_timer.next("save_coarse_alignment");
            utils::CloudT coarse_aligned_cloud;
            pcl::transformPointCloud(aligned_init_cloud, coarse_aligned_cloud, coarse_correction);
            pcl::io::savePCDFileBinary(res_dir + "reloc_coarse_" + candidate_id + ".pcd",
                                       coarse_aligned_cloud);
        }

        if (!yaw_accepted) {
            candidate_timer.next("gicp");
            if (!RegisterGICP(aligned_init_cloud, *local_map_downsampled, coarse_correction,
                              final_pose, quality)) {
                LOC_ERROR("GICP failed for SC candidate {}", candidate_idx);
                continue;
            }
            if (verify_geometry && !passes_geometry()) {
                LOC_INFO("Candidate {} rejected: fitness={}, clipped_fitness={}, overlap={}",
                         candidate_idx, quality.fitness, quality.clipped_fitness, quality.overlap);
                continue;
            }
        }
        const double fitness = pose_fitness();
        LOC_INFO("Candidate {} GICP fitness: {}, clipped fitness: {}, overlap: {}",
                 candidate_idx, quality.fitness, quality.clipped_fitness, quality.overlap);

        const Eigen::Matrix4d T_map_lidar = final_pose * T_initial;
        if (save_pcd) {
            candidate_timer.next("save_final_alignment");
            utils::CloudT aligned_cloud;
            pcl::transformPointCloud(query_local_map, aligned_cloud, T_map_lidar);
            const auto save_res_path = res_dir + "res_reloc" + candidate_id + ".pcd";
            if (pcl::io::savePCDFileBinary(save_res_path, aligned_cloud) != 0)
                LOC_ERROR("Failed to save {}", save_res_path);
        }

        if (fitness < best_score) {
            best_score = fitness;
            result.T_map_lidar = T_map_lidar;
            result.candidate_idx = candidate_idx;
            result.fitness = fitness;
            result.overlap = quality.overlap;
        }
        if (fitness < config_.early_stop_fitness_threshold) {
            LOC_INFO("Early stop at candidate {}/{}: fitness {} < {}", i + 1, candidates.size(),
                     fitness, config_.early_stop_fitness_threshold);
            break;
        }
    }


    return result.candidate_idx >= 0 ? 0 : kNoValidCandidate;
}



void OnlineLoc::EigenToPcl(
    const std::vector<Eigen::Vector3d>& points,
    reloc::utils::CloudT& cloud)
{
    cloud.clear();
    cloud.reserve(points.size());

    for (const auto& p : points)
    {
        reloc::utils::PointT point;
        point.x = static_cast<float>(p.x());
        point.y = static_cast<float>(p.y());
        point.z = static_cast<float>(p.z());
        point.intensity = 1.0f;

        cloud.push_back(point);
    }
}




void OnlineLoc::PrintOnlineLocConfig(
    const utils::OnlineLocConfig& config)
{
    const auto& map = config.map_config;
    const auto& sc = config.scanner_config;
    const auto& match = config.matcher_config;
    const auto& sc2 = config.sc2_config;

    LOC_INFO("========== Online Loc Config ==========");

    LOC_INFO("[online loc]");
    LOC_INFO("map_path: {}", config.map_path);
    LOC_INFO("database_path: {}", config.database_path);
    LOC_INFO("save_log_path: {}", config.save_log_path);
    LOC_INFO("save_scan_pcd: {}", config.save_scan_pcd);
    LOC_INFO("restore_pitch_to_horizon: {}", config.restore_pitch_to_horizon);
    LOC_INFO("registration_voxel_size: {}", config.registration_voxel_size);
    LOC_INFO("Retrieval order: Panorama, then Scan Context");
    LOC_INFO("use_raw_query_cloud: {}", config.use_raw_query_cloud);
    LOC_INFO("use_coarse_registration: {}", config.use_coarse_registration);
    LOC_INFO("early_stop_fitness_threshold: {}", config.early_stop_fitness_threshold);

    const auto& yaw_search = config.yaw_search;
    LOC_INFO("[yaw_search] enabled={} max_fitness={} overlap_distance={} min_overlap={}",
             yaw_search.enabled, yaw_search.max_fitness, yaw_search.overlap_distance, yaw_search.min_overlap);

    LOC_INFO("[map]");
    LOC_INFO("resolution: {}", map.resolution);
    LOC_INFO("padding: {}", map.padding);
    LOC_INFO("min_points_per_voxel: {}", map.min_points_per_voxel);

    LOC_INFO("[scanner]");
    LOC_INFO("min_range: {}", sc.min_range);
    LOC_INFO("max_range: {}", sc.max_range);
    LOC_INFO("mount_roll_deg: {}", sc.mount_roll_deg);
    LOC_INFO("mount_pitch_deg: {}", sc.mount_pitch_deg);
    LOC_INFO("mount_yaw_deg: {}", sc.mount_yaw_deg);
    LOC_INFO("duration: {}", sc.duration);
    LOC_INFO("point_rate: {}", sc.point_rate);
    LOC_INFO("voxel: {}", sc.voxel);
    LOC_INFO("start_index: {}", sc.start_index);
    LOC_INFO("stride: {}", sc.stride);
    LOC_INFO("threads: {}", sc.threads);

    LOC_INFO("[scancontext]");
    LOC_INFO("lidar_height_offset: {}", sc2.lidar_height_offset);
    LOC_INFO("pc_max_radius: {}", sc2.pc_max_radius);
    LOC_INFO("top_k: {}", sc2.top_k);

    LOC_INFO("[matcher]");
    LOC_INFO("enable_quatro: {}", match.enable_quatro);
    LOC_INFO("[quatro]");
    LOC_INFO("use_optimized_matching: {}", match.quatro_config.use_optimized_matching);
    LOC_INFO("estimat_scale: {}", match.quatro_config.estimat_scale);
    LOC_INFO("quatro_max_num_corres: {}", match.quatro_config.quatro_max_num_corres);
    LOC_INFO("quatro_max_iter: {}", match.quatro_config.quatro_max_iter);
    LOC_INFO("quatro_distance_threshold: {}", match.quatro_config.quatro_distance_threshold);
    LOC_INFO("fpfh_normal_radius: {}", match.quatro_config.fpfh_normal_radius);
    LOC_INFO("fpfh_radius: {}", match.quatro_config.fpfh_radius);
    LOC_INFO("noise_bound: {}", match.quatro_config.noise_bound);
    LOC_INFO("rot_gnc_factor: {}", match.quatro_config.rot_gnc_factor);
    LOC_INFO("rot_cost_diff_thr: {}", match.quatro_config.rot_cost_diff_thr);
    const auto& gicp = config.small_gicp;
    LOC_INFO("[small_gicp] covariance_neighbors={} max_correspondence_distance={} max_iterations={} "
             "translation_eps={} rotation_eps_deg={} num_threads={} min_inliers={} verbose={}",
             gicp.covariance_neighbors, gicp.max_correspondence_distance, gicp.max_iterations,
             gicp.translation_eps, gicp.rotation_eps_deg, gicp.num_threads, gicp.min_inliers, gicp.verbose);

    LOC_INFO("[nano_gicp]");
    LOC_INFO("nano_thread_number: {}", match.gicp_config.nano_thread_number);
    LOC_INFO("nano_correspondences_number: {}", match.gicp_config.nano_correspondences_number);
    LOC_INFO("nano_max_iter: {}", match.gicp_config.nano_max_iter);
    LOC_INFO("nano_ransac_max_iter: {}", match.gicp_config.nano_ransac_max_iter);
    LOC_INFO("max_corr_dist: {}", match.gicp_config.max_corr_dist);
    LOC_INFO("icp_score_thr: {}", match.gicp_config.icp_score_thr);
    LOC_INFO("transformation_epsilon: {}", match.gicp_config.transformation_epsilon);
    LOC_INFO("euclidean_fitness_epsilon: {}", match.gicp_config.euclidean_fitness_epsilon);
    LOC_INFO("ransac_outlier_rejection_threshold: {}", match.gicp_config.ransac_outlier_rejection_threshold);

    LOC_INFO("============================================");
}




bool OnlineLoc::RegisterQuatro(const utils::CloudT& source, const utils::CloudT& target,
                               Eigen::Matrix4d& correction) const {
    correction.setIdentity();
    if (!matcher_ || source.empty() || target.empty()) {
        return false;
    }
    const auto result = matcher_->CoarseAlignment(source, target);
    if (!result.is_converged_ || !result.pose_between_eig_.allFinite()) {
        return false;
    }
    correction = result.pose_between_eig_;
    return true;
}

bool OnlineLoc::RegisterGICP(
    const utils::CloudT& real_scan,
    const utils::CloudT& local_map,
    const Eigen::Matrix4d& initial_pose,
    Eigen::Matrix4d& final_pose,
    RegistrationQuality& quality)
{
    quality = RegistrationQuality{std::numeric_limits<double>::infinity(),
                                  std::numeric_limits<double>::infinity(), 0.0};
    const auto& cfg = config_.small_gicp;
    const auto covariance_neighbors = static_cast<std::size_t>(cfg.covariance_neighbors);
    if (!initial_pose.allFinite() || real_scan.size() < covariance_neighbors ||
        local_map.size() < covariance_neighbors) {
        return false;
    }

    small_gicp::RegistrationSetting setting;
    setting.type = small_gicp::RegistrationSetting::GICP;
    setting.max_correspondence_distance = cfg.max_correspondence_distance;
    setting.max_iterations = cfg.max_iterations;
    setting.translation_eps = cfg.translation_eps;
    setting.rotation_eps = cfg.rotation_eps_deg * (M_PI / 180.0);
    setting.num_threads = cfg.num_threads;
    setting.verbose = cfg.verbose;

    // Both inputs have already been voxel filtered in Run().
    auto prepare = [&](const utils::CloudT& cloud) {
        auto points = std::make_shared<small_gicp::PointCloud>();
        points->points.reserve(cloud.size());
        for (const auto& p : cloud) {
            points->points.emplace_back(p.x, p.y, p.z, 1.0);
        }
        auto tree = std::make_shared<small_gicp::KdTree<small_gicp::PointCloud>>(
            points, small_gicp::KdTreeBuilderOMP(setting.num_threads));
        small_gicp::estimate_covariances_omp(*points, *tree, cfg.covariance_neighbors, setting.num_threads);
        return std::make_pair(points, tree);
    };
    auto source = prepare(real_scan).first;
    auto [target, target_tree] = prepare(local_map);
    const auto result = small_gicp::align(*target, *source, *target_tree,
                                          Eigen::Isometry3d(initial_pose), setting);
    if (!result.converged || result.num_inliers < static_cast<std::size_t>(cfg.min_inliers) || !result.T_target_source.matrix().allFinite()) {
        return false;
    }

    // Cap the outlier penalty at the GICP correspondence limit and keep the full MSE for diagnostics.
    final_pose = result.T_target_source.matrix();
    double sum_squared_distance = 0.0;
    double sum_clipped_distance = 0.0;
    const double cap = setting.max_correspondence_distance * setting.max_correspondence_distance;
    std::size_t overlap_count = 0;
    const double overlap_distance = config_.yaw_search.overlap_distance;
    const double overlap_distance_squared = overlap_distance * overlap_distance;
    for (const auto& point : source->points) {
        size_t index;
        double squared_distance;
        if (!target_tree->nearest_neighbor_search(final_pose * point, &index, &squared_distance))
            return false;
        sum_squared_distance += squared_distance;
        sum_clipped_distance += std::min(squared_distance, cap);
        if (squared_distance <= overlap_distance_squared)
            ++overlap_count;
    }
    quality.fitness = sum_squared_distance / source->size();
    quality.clipped_fitness = sum_clipped_distance / source->size();
    quality.overlap = static_cast<double>(overlap_count) / source->size();
    return std::isfinite(quality.fitness);
}

}  // namespace loc
}  // namespace reloc
