#include "reloc/loc/offline_sampler.hpp"
#include "reloc/utils/utils_log.hpp"
#include "reloc/utils/common.hpp"

#include <fstream>
#include <filesystem>
#include <system_error>

#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <map>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <Eigen/Dense>

#include <chrono>

namespace {

using Clock = std::chrono::steady_clock;
auto elapsed_ms = [](const Clock::time_point& start,
                     const Clock::time_point& end) {
    return std::chrono::duration<double, std::milli>(
        end - start).count();
};

namespace fs = std::filesystem;
struct BlockEntry {
    int id;
    double xmin, ymin, xmax, ymax;
    fs::path file;
};
std::vector<std::string> SplitCsv(const std::string& s) {
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string token;
    while (std::getline(ss, token, ',')) out.push_back(token);
    return out;
}
std::map<std::string, std::size_t> CsvHeader(const std::string& s) {
    std::map<std::string, std::size_t> cols;
    const auto names = SplitCsv(s);
    for (std::size_t i = 0; i < names.size(); ++i) cols[names[i]] = i;
    return cols;
}
std::string CsvValue(const std::vector<std::string>& row,
                     const std::map<std::string, std::size_t>& cols,
                     const std::string& name) {
    const auto it = cols.find(name);
    if (it == cols.end() || it->second >= row.size())
        throw std::runtime_error("Missing CSV field: " + name);
    return row[it->second];
}
struct ViewpointEntry {
    int id;
    Eigen::Vector3d position;
};
struct ManifestEntry {
    double scan_radius;
    std::vector<int> block_ids;
};
std::vector<ViewpointEntry> ReadViewpoints(const fs::path& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("Cannot open viewpoints: " + path.string());
    std::string line;
    if (!std::getline(in, line)) throw std::runtime_error("Empty viewpoints CSV");
    const auto cols = CsvHeader(line);
    std::vector<ViewpointEntry> points;
    std::unordered_set<int> seen;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        const auto r = SplitCsv(line);
        ViewpointEntry v;
        v.id = std::stoi(CsvValue(r, cols, "id"));
        if (!seen.insert(v.id).second)
            throw std::runtime_error("Duplicate viewpoint ID: " + std::to_string(v.id));
        v.position = Eigen::Vector3d(std::stod(CsvValue(r, cols, "x")),
                                     std::stod(CsvValue(r, cols, "y")),
                                     std::stod(CsvValue(r, cols, "z")));
        points.push_back(std::move(v));
    }
    return points;
}
std::unordered_map<int, ManifestEntry> ReadManifest(const fs::path& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("Cannot open manifest: " + path.string());
    std::string line;
    if (!std::getline(in, line)) throw std::runtime_error("Empty manifest CSV");
    const auto cols = CsvHeader(line);
    std::unordered_map<int, ManifestEntry> manifest;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        const auto r = SplitCsv(line);
        const int id = std::stoi(CsvValue(r, cols, "id"));
        ManifestEntry entry;
        entry.scan_radius = std::stod(CsvValue(r, cols, "scan_radius_m"));
        if (!(entry.scan_radius > 0.0) || !std::isfinite(entry.scan_radius))
            throw std::runtime_error("Invalid scan radius at viewpoint " + std::to_string(id));
        const std::string ids = CsvValue(r, cols, "block_ids");
        std::stringstream ss(ids);
        std::string token;
        std::unordered_set<int> seen_blocks;
        while (std::getline(ss, token, ';')) {
            if (token.empty()) continue;
            const int block_id = std::stoi(token);
            if (seen_blocks.insert(block_id).second) entry.block_ids.push_back(block_id);
        }
        if (entry.block_ids.empty())
            throw std::runtime_error("No blocks in manifest for viewpoint " + std::to_string(id));
        if (!manifest.emplace(id, std::move(entry)).second)
            throw std::runtime_error("Duplicate manifest viewpoint ID: " + std::to_string(id));
    }
    return manifest;
}
std::vector<BlockEntry> ReadBlockEntries(const fs::path& index,
                                         const fs::path& dir) {
    std::ifstream in(index);
    if (!in) throw std::runtime_error("Cannot open block index: " + index.string());
    std::string line;
    if (!std::getline(in, line)) throw std::runtime_error("Empty block index");
    const auto cols = CsvHeader(line);
    std::vector<BlockEntry> blocks;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        const auto r = SplitCsv(line);
        BlockEntry b;
        b.id = std::stoi(CsvValue(r, cols, "id"));
        b.xmin = std::stod(CsvValue(r, cols, "min_x"));
        b.ymin = std::stod(CsvValue(r, cols, "min_y"));
        b.xmax = std::stod(CsvValue(r, cols, "max_x"));
        b.ymax = std::stod(CsvValue(r, cols, "max_y"));
        b.file = dir / CsvValue(r, cols, "pcd_file");
        if (!fs::exists(b.file)) throw std::runtime_error("Missing block: " + b.file.string());
        blocks.push_back(std::move(b));
    }
    return blocks;
}
// Load only block IDs explicitly listed in local_map_manifest.csv.
// No circle/block intersection is recomputed here.
bool BuildLocalCloud(const Eigen::Vector3d& viewpoint,
                   const ManifestEntry& manifest,
                   const std::unordered_map<int, fs::path>& block_paths,
                   pcl::PointCloud<pcl::PointXYZI>& local,
                   std::size_t* selected_blocks) {
    local.clear();
    const double r2 = manifest.scan_radius * manifest.scan_radius;
    *selected_blocks = 0;
    for (const int block_id : manifest.block_ids) {
        const auto it = block_paths.find(block_id);
        if (it == block_paths.end())
            throw std::runtime_error("Manifest references missing block ID: " + std::to_string(block_id));
        pcl::PointCloud<pcl::PointXYZI> part;
        if (pcl::io::loadPCDFile(it->second.string(), part) < 0)
            throw std::runtime_error("Cannot read block: " + it->second.string());
        ++*selected_blocks;
        for (const auto& pt : part) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
            const double dx = pt.x - viewpoint.x(), dy = pt.y - viewpoint.y();
            if (dx*dx + dy*dy <= r2) local.push_back(pt);
        }
    }
    if (local.empty()) return false;
    return true;
}
}  // namespace

namespace reloc{
namespace loc{

bool OfflineSampler::CreateLog(){
    if(utils::Logger::instance().Init("Global_reloc", config_.log_path) < 0){
        std::cerr << "Log initialization failed" << std::endl;
        return false;
    }
    else{
        LOC_INFO("Log name: {}", "Global_reloc");
        return true;
    }
}


bool OfflineSampler::CreateOutputDirectories(){
    std::error_code ec;
    std::filesystem::create_directories(config_.database_path + "/scans", ec);
    if (ec){
        LOC_INFO("Failed to create directory '{}': {}",
                config_.database_path, ec.message());
        return false;
    }

    std::filesystem::create_directories(config_.database_path + "/scan_images", ec);
    if (ec){
        LOC_INFO("Failed to create directory '{}': {}",
                config_.database_path+"/scan_images", ec.message());
        return false;
    }

    // 验证路径确实是目录
    if (!std::filesystem::is_directory(config_.database_path, ec) || ec){
        LOC_INFO("Invalid output directory: {}", config_.database_path);
        return false;
    }
    LOC_INFO("Output directory ready: {}", config_.database_path);

    return true;
}



bool OfflineSampler::Initialize(const utils::OfflineSamplerConfig& config){
    config_ = config;
    if (!CreateOutputDirectories())
        return false;

    if (!CreateLog())
        return false;

    PrintOfflineSamplerConfig(config_);
    sc_manager_.PC_MAX_RADIUS = config_.sc2_config.pc_max_radius;

    sampler_ = std::make_unique<map::Sampler>(config_.sample_config);
    scanner_ = std::make_unique<map::ActualMid360Scanner>();
    scanner_ -> Initialize(config_.scanner_config);
    return true;
}


int OfflineSampler::Run(){
    if (!sampler_ || !scanner_)
    {
        LOC_ERROR("Failed to initialize");
        return -1;
    }

    std::vector<ViewpointEntry> viewpoints;
    std::unordered_map<int, ManifestEntry> manifest;
    std::unordered_map<int, fs::path> block_paths;
    std::vector<BlockEntry> blocks;
    try {
        viewpoints = ReadViewpoints(config_.viewpoints_csv);
        manifest = ReadManifest(config_.local_map_manifest_csv);
        blocks = ReadBlockEntries(config_.blocks_index_csv, config_.blocks_dir);
        for (const auto& b : blocks) {
            if (!block_paths.emplace(b.id, b.file).second)
                throw std::runtime_error("Duplicate block ID: " + std::to_string(b.id));
        }
        for (const auto& v : viewpoints) {
            const auto it = manifest.find(v.id);
            if (it == manifest.end())
                throw std::runtime_error("Manifest missing viewpoint ID: " + std::to_string(v.id));
            if (it->second.scan_radius + 1e-9 < config_.scanner_config.max_range)
                throw std::runtime_error("Manifest scan_radius_m < scanner max_range at viewpoint ID: " + std::to_string(v.id));
            for (int block_id : it->second.block_ids) {
                if (block_paths.find(block_id) == block_paths.end())
                    throw std::runtime_error("Manifest references missing block ID: " + std::to_string(block_id));
            }
        }
    } catch (const std::exception& e) {
        LOC_ERROR("Failed to read/validate viewpoints, manifest or blocks: {}", e.what());
        return -2;
    }
    if (viewpoints.empty() || block_paths.empty()) {
        LOC_ERROR("No viewpoints or map blocks");
        return -3;
    }
    LOC_INFO("Loaded {} viewpoints, {} manifest entries, {} map blocks",
             viewpoints.size(), manifest.size(), block_paths.size());
    std::vector<Eigen::Vector3d> viewpoint_positions;
    viewpoint_positions.reserve(viewpoints.size());
    for (const auto& v : viewpoints) viewpoint_positions.push_back(v.position);
    LOC_INFO("Sampling is complete. There are a total of {} points.", viewpoint_positions.size());
    SaveViewpointsTXT(viewpoint_positions, config_.database_path + "/viewpoints.txt");

    if(viewpoint_positions.empty()){
        LOC_INFO("Failed to sample viewpoints");
        return -3;
    }

    // 存关键帧位姿
    std::vector<utils::KeyframePose> keyframe_poses;
    keyframe_poses.reserve(viewpoints.size());


    int skip_num = 0;
    int low_points_num = 0;
    // viewpoints.push_back(Eigen::Vector3d(0.1, 0.1, 0.1));
    // std::size_t processed_count = 0;
    for (const auto& viewpoint : viewpoints)
    {
        // if (processed_count >= 100) {
        //     break;
        // }
        // ++processed_count;
        const auto t_total_start = Clock::now();
        const auto& pt = viewpoint.position;
        const auto& selected = manifest.at(viewpoint.id);
        LOC_INFO("viewpoint id={}, position={}", viewpoint.id, pt.transpose());
        // Build the local cloud entirely in memory. No temporary PCD I/O.
        pcl::PointCloud<pcl::PointXYZI> local_cloud;
        std::size_t selected_blocks = 0;
        try {
            if (!BuildLocalCloud(pt, selected, block_paths,
                                 local_cloud, &selected_blocks)) {
                LOC_WARN("Empty local map for viewpoint {}", pt.transpose());
                ++skip_num;
                continue;
            }
        } catch (const std::exception& e) {
            LOC_ERROR("Local map loading failed: {}", e.what());
            return -5;
        }

        // map::OccupancyGrid3D grid;
        // const auto& m = config_.map_config;
        // bool voxel_ok = map::PclToVoxelGrid(local_cloud, grid,
        //         m.resolution, m.padding, m.min_points_per_voxel);
        // if (!voxel_ok) {
        //     LOC_WARN("Voxel conversion failed at viewpoint {}", pt.transpose());
        //     ++skip_num;
        //     continue;
        // }
        LOC_INFO("Viewpoint blocks loaded: {}", selected_blocks);

        const auto t_ptr_start = Clock::now();
        pcl::PointCloud<pcl::PointXYZI>::Ptr local_cloud_ptr(new pcl::PointCloud<pcl::PointXYZI>(std::move(local_cloud)));
        const auto t_ptr_end = Clock::now();

        const auto t_setmap_start = Clock::now();
        scanner_ -> SetMap(local_cloud_ptr);
        const auto t_setmap_end = Clock::now();

        // Reuse the voxel map, but raycast each heading independently.
        for (int i = 0; i < config_.yaw_samples; ++i) {
            const double yaw_rad = 2.0 * M_PI * i / config_.yaw_samples;
            const std::size_t db_id = sc_manager_.DatabaseSize();
            utils::ScanResult scan_res;
            const auto t_scan_start = Clock::now();
            bool scan_flag = scanner_ -> ScanPcd(pt, &scan_res, yaw_rad);
            const auto t_scan_end = Clock::now();
            LOC_INFO(
                "[Timing] viewpoint={}, move={:.3f} ms, "
                "SetMap={:.3f} ms, ScanPcd={:.3f} ms, "
                "Total={:.3f} ms",
                viewpoint.id,
                elapsed_ms(t_ptr_start, t_ptr_end),
                elapsed_ms(t_setmap_start, t_setmap_end),
                elapsed_ms(t_scan_start, t_scan_end),
                elapsed_ms(t_total_start, t_scan_end));
            if (!scan_flag) {
                LOC_INFO("Skipping sample scan {}", db_id);
                skip_num++;
                continue;
            }

            const std::size_t point_num = scan_res.points_sensor.size();
            if (point_num < config_.scanner_config.min_point_num)
            {
                LOC_INFO(
                    "Skipping scan: viewpoint={}, point_num={} < {}",
                    EigenToString(pt.transpose()),
                    point_num,
                    config_.scanner_config.min_point_num);

                skip_num++;
                low_points_num++;
                continue;
            }

            std::ostringstream filename;
            // filename << database_path << "/scan_" << std::setw(6) << std::setfill('0') << id << ".pcd";
            filename << config_.database_path << "/scans/scan_" << std::setw(6) << std::setfill('0') << db_id;
            // LOC_INFO("Save pcd path: {}", filename.str());
            if (!scanner_ -> SavePcd(filename.str(), scan_res)) {
                LOC_INFO("savePcd error");
                skip_num++;
                continue;
            }
            LOC_INFO("id={}, viewpoint={}, yaw_deg={}", db_id, viewpoint.id, yaw_rad * 180.0 / M_PI);

            utils::CloudT tmp_cloud;
            EigenToPcl(scan_res.points_sensor, tmp_cloud);
            // =========================================================
            // 将雷达点云恢复到水平坐标系，再计算 Scan Context
            // =========================================================
            double DEG2RAD = M_PI / 180.0;
            double pitch = config_.scanner_config.mount_pitch_deg * DEG2RAD;
            const Eigen::Matrix3d R_body_lidar =
                Eigen::AngleAxisd(
                    pitch,
                    Eigen::Vector3d::UnitY()
                ).toRotationMatrix();

            // 逆旋转：恢复水平坐标系
            Eigen::Matrix4f T_level = Eigen::Matrix4f::Identity();
            T_level.block<3, 3>(0, 0) = R_body_lidar.cast<float>();
            utils::CloudT level_cloud;
            pcl::transformPointCloud(
                tmp_cloud,
                level_cloud,
                T_level
            );
            const std::string sensor_path = filename.str() + "_sensor.pcd";
            if (pcl::io::savePCDFileBinary(sensor_path, level_cloud) < 0){
                LOC_ERROR("Failed to save sensor PCD: {}", sensor_path);
            }
            sc_manager_.makeAndSaveScancontextAndKeys(level_cloud);
            // LOC_INFO("UpdateScancontext");
            // LOC_INFO("eigrn: \n {}", scan_res.points_sensor[0].transpose().eval());

            utils::KeyframePose pose;
            pose.db_id = db_id;
            pose.position = pt;

            // 必须与 scanner_ 实际使用的姿态一致
            pose.orientation = Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ());
            keyframe_poses.push_back(pose);


            std::ostringstream save_sc_image_path;
            save_sc_image_path << config_.database_path << "/scan_images/scan_" << std::setw(6) << std::setfill('0') << db_id << ".jpg";
            if(!utils::SaveScanContextImage(save_sc_image_path.str(), sc_manager_.getConstRefRecentSCD())){
                LOC_ERROR("Save scan context image error");
                // return -5;
            }
        }
    }

    const std::string pose_path = config_.database_path + "/keyframe_poses.txt";

    if (!utils::SaveKeyframePoses(pose_path, keyframe_poses)) {
        LOC_ERROR("Failed to save keyframe poses");
        return -6;
    }

    sc_manager_.SaveDatabase(config_.database_path + "/scan_context.bin");

    if (keyframe_poses.size() != sc_manager_.DatabaseSize()) {
        LOC_ERROR(
            "Pose count {} != SC database size {}",
            keyframe_poses.size(),
            sc_manager_.DatabaseSize());
        return -6;
    }
    LOC_INFO("DatabaseSize: {}", sc_manager_.DatabaseSize());
    LOC_INFO("Skip num: {}", skip_num);
    LOC_INFO("Skipped scans (<2000 points): {}", low_points_num);

    return 0;
}




void OfflineSampler::UpdateScancontext(const utils::CloudT& cloud){
    sc_manager_.makeAndSaveScancontextAndKeys(cloud);
}


void OfflineSampler::EigenToPcl(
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


bool OfflineSampler::SaveViewpointsTXT(
    const std::vector<Eigen::Vector3d>& viewpoints,
    const std::string& path)
{
    std::ofstream ofs(path, std::ios::trunc);

    if (!ofs.is_open())
        return false;

    ofs << std::fixed << std::setprecision(9);

    for (const auto& p : viewpoints)
    {
        ofs << p.x() << " "
            << p.y() << " "
            << p.z() << '\n';
    }

    ofs.flush();
    return ofs.good();
}



bool OfflineSampler::SaveViewpointsPCD(
    const std::vector<Eigen::Vector3d>& viewpoints,
    const std::string& path)
{
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.reserve(viewpoints.size());

    for (const auto& p : viewpoints)
    {
        pcl::PointXYZ pt;
        pt.x = static_cast<float>(p.x());
        pt.y = static_cast<float>(p.y());
        pt.z = static_cast<float>(p.z());
        cloud.push_back(pt);
    }

    return pcl::io::savePCDFileBinary(path, cloud) == 0;
}


void OfflineSampler::PrintOfflineSamplerConfig(
    const utils::OfflineSamplerConfig& config)
{
    const auto& m = config.map_config;
    const auto& s = config.sample_config;
    const auto& sc = config.scanner_config;
    const auto& sc2 = config.sc2_config;

    LOC_INFO("========== Offline Sampler Config ==========");

    LOC_INFO("[offline_sampler]");
    LOC_INFO("map_pcd_path: {}", config.map_pcd_path);
    LOC_INFO("database_path: {}", config.database_path);
    LOC_INFO("log_path: {}", config.log_path);
    LOC_INFO("save_scan_pcd: {}", config.save_scan_pcd);

    LOC_INFO("[map]");
    LOC_INFO("resolution: {}", m.resolution);
    LOC_INFO("padding: {}", m.padding);
    LOC_INFO("min_points_per_voxel: {}", m.min_points_per_voxel);

    LOC_INFO("[sampler]");
    LOC_INFO("r_clearance: {}", s.r_clearance);
    LOC_INFO("r_separation: {}", s.r_separation);
    LOC_INFO("ray_directions: {}", s.ray_directions);
    LOC_INFO("ray_max_range: {}", s.ray_max_range);
    LOC_INFO("min_ray_hits: {}", s.min_ray_hits);
    LOC_INFO("min_expand_dist: {}", s.min_expand_dist);
    LOC_INFO("max_expand_dist: {}", s.max_expand_dist);
    LOC_INFO("reference_window_start: {}", s.reference_window_start);
    LOC_INFO("reference_window_end: {}", s.reference_window_end);
    LOC_INFO("stop_ratio: {}", s.stop_ratio);
    LOC_INFO("window_size: {}", s.window_size);
    LOC_INFO("max_iterations: {}", s.max_iterations);
    LOC_INFO("random_seed: {}", s.random_seed);

    LOC_INFO("[scanner]");
    LOC_INFO("min_range: {}", sc.min_range);
    LOC_INFO("max_range: {}", sc.max_range);
    LOC_INFO("mount_roll_deg: {}", sc.mount_roll_deg);
    LOC_INFO("mount_pitch_deg: {}", sc.mount_pitch_deg);
    LOC_INFO("mount_yaw_deg: {}", sc.mount_yaw_deg);

    LOC_INFO("[scancontext]");
    LOC_INFO("lidar_height_offset: {}", sc2.lidar_height_offset);
    LOC_INFO("pc_max_radius: {}", sc2.pc_max_radius);
    LOC_INFO("top_k: {}", sc2.top_k);

    LOC_INFO("============================================");
}

}  // namespace loc
}  // namespace reloc
