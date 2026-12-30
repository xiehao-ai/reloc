#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <fstream>
#include <filesystem>
#include <iomanip>

#include "reloc/map/grid_map.hpp"
#include "reloc/map/sampling_3d.hpp"
#include "reloc/map/virtual_mid360_scanner.hpp"
#include "reloc/matcher/map_matcher.hpp"
#include "Scancontext.h"

#include "reloc/utils/utils_log.hpp"
#include "reloc/utils/types.hpp"

#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>


void savePointsPLY(const std::string& filename,
                   const std::vector<Eigen::Vector3d>& points,
                   const std::vector<std::vector<double>>& colors = {}) {
    std::ofstream out(filename);
    if (!out.is_open()) {
        std::cerr << "Cannot open " << filename << "\n";
        return;
    }
    out << "ply\n"
        << "format ascii 1.0\n"
        << "element vertex " << points.size() << "\n"
        << "property float x\n"
        << "property float y\n"
        << "property float z\n";
    if (!colors.empty()) {
        out << "property uchar red\n"
            << "property uchar green\n"
            << "property uchar blue\n";
    }
    out << "end_header\n";
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (!colors.empty()) {
            out << std::fixed << std::setprecision(6)
                << points[i].x() << " " << points[i].y() << " " << points[i].z() << " "
                << static_cast<int>(colors[i][0]) << " "
                << static_cast<int>(colors[i][1]) << " "
                << static_cast<int>(colors[i][2]) << "\n";
        } else {
            out << std::fixed << std::setprecision(6)
                << points[i].x() << " " << points[i].y() << " " << points[i].z() << "\n";
        }
    }
    out.close();
    std::cout << "  Saved " << points.size() << " points to " << filename << "\n";
}


void EigenToPcl(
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


int main(int argc, char** argv){

    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("test_grid");
    auto voxel_pub = node->create_publisher<visualization_msgs::msg::Marker>(
        "/voxel_map", rclcpp::QoS(1).transient_local());

    std::string map_pcd_path, output_dir;
    double resolution, padding;
    int min_count_per_voxel;

    reloc::utils::ScannerConfig scan_cfg;
    // scan_cfg.max_range = max_range; scan_cfg.min_range = min_range;
    // scan_cfg.azimuth_min_deg = az_min; scan_cfg.azimuth_max_deg = az_max; scan_cfg.azimuth_step_deg = az_step;
    // scan_cfg.elevation_min_deg = el_min; scan_cfg.elevation_max_deg = el_max; scan_cfg.elevation_step_deg = el_step;
    // scan_cfg.mount_roll_deg = roll; scan_cfg.mount_pitch_deg = pitch; scan_cfg.mount_yaw_deg = yaw;
    

    // Load parameters
    map_pcd_path = node->declare_parameter<std::string>("map.map_pcd_path", "map.pcd");
    resolution = node->declare_parameter<double>("map.resolution", 0.5);
    padding = node->declare_parameter<double>("map.padding", 1.0);
    min_count_per_voxel = node->declare_parameter<int>("map.min_count_per_voxel", 1);
    output_dir = node->declare_parameter<std::string>("scanner.output_dir", "data");

    // scan param
    scan_cfg.min_range = node->declare_parameter<double>("scanner.min_range", 0);
    scan_cfg.max_range = node->declare_parameter<double>("scanner.max_range", 0);
    scan_cfg.azimuth_min_deg = node->declare_parameter<double>("scanner.azimuth_min_deg", 0);
    scan_cfg.azimuth_max_deg = node->declare_parameter<double>("scanner.azimuth_max_deg", 0);
    scan_cfg.azimuth_step_deg = node->declare_parameter<double>("scanner.azimuth_step_deg", 0);
    scan_cfg.elevation_min_deg = node->declare_parameter<double>("scanner.elevation_min_deg", 0);
    scan_cfg.elevation_max_deg = node->declare_parameter<double>("scanner.elevation_max_deg", 0);
    scan_cfg.elevation_step_deg = node->declare_parameter<double>("scanner.elevation_step_deg", 0);
    scan_cfg.mount_roll_deg = node->declare_parameter<double>("scanner.mount_roll_deg", 0);
    scan_cfg.mount_pitch_deg = node->declare_parameter<double>("scanner.mount_pitch_deg", 0);
    scan_cfg.mount_yaw_deg = node->declare_parameter<double>("scanner.mount_yaw_deg", 0);

    std::filesystem::create_directories(output_dir);
    std::cout << "输出目录创建成功: " << output_dir << std::endl;

    reloc::map::OccupancyGrid3D grid;
    if (!reloc::map::PcdToVoxelGrid(map_pcd_path, grid, resolution, padding, min_count_per_voxel))
        return 1;

    std::cout << "Voxelization completed.\n";

    reloc::map::PublishVoxelMap(grid, *voxel_pub, "map", node->now());


    // log
    reloc::utils::Logger::instance().Init("Global_reloc", output_dir + "/reloc.log");
    LOC_INFO("Log name: {}", "Global_reloc");
    

    reloc::utils::SampleConfig params;
    params.r_clearance = 1.5;   
    params.r_separation = 1.5;  
    params.ray_directions = 64;
    params.min_ray_hits = 10;
    params.min_expand_dist = 0.5;
    params.max_expand_dist = 2.0;
    params.ray_max_range = 30.0;
    params.window_size = 10000;
    params.max_iterations = 200000;
    params.random_seed = 7;


    LOC_INFO("random_seed: {}",  params.random_seed );
    reloc::map::Sampler sampler(params);
    // reloc::map::OccupancyGrid3D grid = createRoomGrid();

    if(!sampler.Initialize(grid)){
        std::cout << "Sampler init is failed" << std::endl;
        return -1;
    }

    std::vector<Eigen::Vector3d> viewpoints;
    bool success = sampler.SampleRrt(viewpoints);
    if(!success || viewpoints.empty()){
        std::cout << "Sample is failed" << std::endl;
        return -1;
    }

    

    // 验证所有采样点都在网格范围内且为自由空间
    // for (const auto& p : viewpoints) {
    //     int gx, gy, gz;
    //     TEST_ASSERT(grid.worldToGrid(p, gx, gy, gz), "Viewpoint should be within grid bounds");
    //     TEST_ASSERT(grid.isFree(gx, gy, gz), "Viewpoint should be in free space");

    //     // 验证坐标在合理范围内
    //     double x_max = grid.origin.x() + grid.nx * grid.resolution;
    //     double y_max = grid.origin.y() + grid.ny * grid.resolution;
    //     double z_max = grid.origin.z() + grid.nz * grid.resolution;
    //     TEST_ASSERT(p.x() >= grid.origin.x() - 0.01 && p.x() <= x_max, "Point x out of range");
    //     TEST_ASSERT(p.y() >= grid.origin.y() - 0.01 && p.y() <= y_max, "Point y out of range");
    //     TEST_ASSERT(p.z() >= grid.origin.z() - 0.01 && p.z() <= z_max, "Point z out of range");
    // }

    // 验证分离距离
    int sep_violations = 0;
    for (std::size_t i = 0; i < viewpoints.size(); ++i) {
        for (std::size_t j = i + 1; j < viewpoints.size(); ++j) {
            double d = (viewpoints[i] - viewpoints[j]).norm();
            if (d < params.r_separation - 0.01) {
                sep_violations++;
            }
        }
    }
    if (sep_violations > 0) {
        LOC_ERROR(" Warning: {} separation violations", sep_violations);
    }


    std::cout << "Sampling is completed";

    savePointsPLY(output_dir + "/sampling_points.ply", viewpoints,
                  std::vector<std::vector<double>>(viewpoints.size(), {0, 0, 255}));

    // printPoints("Room scene viewpoints", viewpoints);
    // std::cout << "  Passed: " << tests_passed << "/" << (tests_passed + tests_failed) << "\n";

    reloc::map::VirtualMid360Scanner scanner(scan_cfg);
    std::string error;
    if (!scanner.Initialize(&error)) {
        LOC_ERROR("Scanner initialization failed: {}", error);
        return 2;
    }

    // match
    reloc::utils::MapMatcherConfig mm_config;
    mm_config.enable_quatro = true;
    reloc::matcher::MapMatcher map_matcher(mm_config);
    SCManager scan_context;
    const int query_id = node->declare_parameter<int>("query_scan_id", 2615);
    const int target_id = node->declare_parameter<int>("target_scan_id", 509);

    reloc::utils::ScanResult query;
    reloc::utils::ScanResult dst;
    int id = 0;
    int skip_num = 0;
    for (const auto& pt : viewpoints)
    {
        reloc::utils::ScanResult scan_res;
        if (!scanner.Scan(grid, pt, &scan_res, &error)) {
            LOC_INFO("Skipping sample scan {}", id);
            // id++;
            skip_num++;
            continue;
        }
        std::ostringstream filename;
        // filename << output_dir << "/scan_" << std::setw(6) << std::setfill('0') << id << ".pcd";
        filename << output_dir << "/scan_" << std::setw(6) << std::setfill('0') << id;
        // LOC_INFO("save_path: {}", filename.str());
        if (!scanner.SavePcd(filename.str(), scan_res, &error)) {
            LOC_INFO("savePcd error");
            // id++;
            skip_num++;
            continue;
        }
        

        const int scan_id = id++;
        LOC_INFO("id: {}", scan_id);
        if (scan_id == target_id)
            dst = scan_res;
        if (scan_id == query_id) {
            query = scan_res;
            continue;
        }

        reloc::utils::CloudT tmp_cloud;
        EigenToPcl(scan_res.points_sensor, tmp_cloud);
        scan_context.makeAndSaveScancontextAndKeys(tmp_cloud);
    }

    LOC_INFO("Skipped scans: {}, Scan Context descriptors: {}", skip_num, scan_context.DatabaseSize());
    if (!query.points_sensor.empty() && !dst.points_sensor.empty() && scan_context.DatabaseSize() > 0) {
        scan_context.buildSearchTree();
        reloc::utils::CloudT query_cloud, dst_cloud;
        EigenToPcl(query.points_sensor, query_cloud);
        EigenToPcl(dst.points_sensor, dst_cloud);
        const auto [candidate, yaw] = scan_context.QueryClosestKeyframeID(query_cloud);
        LOC_INFO("Candidate keyframe: {}, yaw: {}", candidate, yaw);
        const auto result = map_matcher.PerformMapMatcher(query_cloud, dst_cloud, target_id);
        if (result.is_converged_) {
            reloc::utils::CloudT aligned;
            pcl::transformPointCloud(query_cloud, aligned, result.pose_between_eig_);
            const auto output = std::filesystem::path(output_dir) / "res_reloc.pcd";
            if (pcl::io::savePCDFileBinary(output.string(), aligned) != 0)
                LOC_ERROR("Failed to save {}", output.string());
        }
    }

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
