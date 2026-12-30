#include "reloc/utils/types.hpp"
#include "reloc/utils/common.hpp"
#include "reloc/utils/utils_log.hpp"
#include <filesystem>


namespace reloc {
namespace utils {



bool DownsampleCloud(
    const CloudConstPtr& input,
    CloudPtr& output,
    float leaf_size)
{
    if (!input || input->empty() || leaf_size <= 0.0f) {
        return false;
    }

    if (!output) {
        output.reset(new reloc::utils::CloudT);
    }

    output->clear();

    pcl::VoxelGrid<pcl::PointXYZI> voxel;
    voxel.setInputCloud(input);
    voxel.setLeafSize(leaf_size, leaf_size, leaf_size);
    voxel.setDownsampleAllData(true);

    voxel.filter(*output);

    return !output->empty();
}


bool SaveScanContextImage(
    const std::string& output_path,
    const Eigen::MatrixXd& sc,
    int scale)
{
    if (sc.rows() == 0 || sc.cols() == 0 || scale <= 0) {
        return false;
    }

    // 1. Eigen MatrixXd -> OpenCV Mat
    cv::Mat sc_mat(sc.rows(), sc.cols(), CV_64FC1);

    for (int r = 0; r < sc.rows(); ++r) {
        for (int c = 0; c < sc.cols(); ++c) {
            sc_mat.at<double>(r, c) = sc(r, c);
        }
    }

    // 2. 归一化到 [0, 255]，用于可视化
    cv::Mat sc_8u;
    // cv::normalize(
    //     sc_mat,
    //     sc_8u,
    //     0,
    //     255,
    //     cv::NORM_MINMAX,
    //     CV_8UC1
    // );
    sc_mat.convertTo(sc_8u, CV_8UC1, 255.0 / 20.0);

    // 3. 放大图像，方便观察
    // cv::Mat sc_large;
    // cv::resize(
    //     sc_8u,
    //     sc_large,
    //     cv::Size(),
    //     scale,
    //     scale,
    //     cv::INTER_NEAREST
    // );
    cv::Mat sc_color;
    cv::applyColorMap(sc_8u, sc_color, cv::COLORMAP_VIRIDIS);

    cv::resize(
        sc_color,
        sc_color,
        cv::Size(600, 200),
        0, 0,
        cv::INTER_NEAREST
    );


    // 4. 保存灰度图
    if (!cv::imwrite(output_path, sc_color)) {
        LOC_ERROR("Failed to save Scan Context: {}", output_path);
        return false;
    }

    return true;
}



bool SaveKeyframePoses(
    const std::string& filename,
    const std::vector<KeyframePose>& poses)
{
    std::ofstream ofs(filename);

    if (!ofs.is_open()) {
        return false;
    }

    ofs << "# db_id x y z qx qy qz qw\n";
    ofs << std::setprecision(17);

    for (const auto& pose : poses)
    {
        const auto& p = pose.position;
        const auto& q = pose.orientation;

        ofs << pose.db_id << " "
            << p.x() << " "
            << p.y() << " "
            << p.z() << " "
            << q.x() << " "
            << q.y() << " "
            << q.z() << " "
            << q.w() << "\n";
    }

    return ofs.good();
}



bool LoadKeyframePoses(
    const std::string& filename,
    std::vector<KeyframePose>& poses)
{
    std::ifstream ifs(filename);

    if (!ifs.is_open()) {
        return false;
    }

    std::vector<KeyframePose> loaded_poses;

    std::string line;
    std::size_t line_number = 0;

    while (std::getline(ifs, line))
    {
        ++line_number;

        // 跳过空行和注释
        const auto first = line.find_first_not_of(" \t\r\n");

        if (first == std::string::npos ||
            line[first] == '#') {
            continue;
        }

        std::istringstream iss(line);

        KeyframePose pose;

        double x, y, z;
        double qx, qy, qz, qw;

        if (!(iss >> pose.db_id
                  >> x >> y >> z
                  >> qx >> qy >> qz >> qw))
        {
            return false;
        }

        // 不允许存在多余字段
        std::string extra;
        if (iss >> extra) {
            return false;
        }

        // 检查位置和四元数是否有效
        if (!std::isfinite(x) ||
            !std::isfinite(y) ||
            !std::isfinite(z) ||
            !std::isfinite(qx) ||
            !std::isfinite(qy) ||
            !std::isfinite(qz) ||
            !std::isfinite(qw))
        {
            return false;
        }

        pose.position = Eigen::Vector3d(x, y, z);

        // Eigen 构造顺序是 w, x, y, z
        pose.orientation =
            Eigen::Quaterniond(qw, qx, qy, qz);

        if (pose.orientation.norm() < 1e-12) {
            return false;
        }

        pose.orientation.normalize();

        // 确保 db_id 与 vector 下标一致
        if (pose.db_id != loaded_poses.size()) {
            return false;
        }

        loaded_poses.push_back(std::move(pose));
    }

    if (ifs.bad() || loaded_poses.empty()) {
        return false;
    }

    // 全部加载成功后再更新输出
    poses = std::move(loaded_poses);

    return true;
}


bool LoadOfflineSamplerConfig(
    const std::string& yaml_path,
    OfflineSamplerConfig& config)
{
    try
    {
        YAML::Node root = YAML::LoadFile(yaml_path);

        // 先解析到临时配置，全部成功后再赋值
        OfflineSamplerConfig tmp{};

        // ================= offline_sampler =================
        const auto offline = root["offline_sampler"];
        tmp.map_pcd_path =
            offline["map_pcd_path"].as<std::string>();
        tmp.database_path =
            offline["database_path"].as<std::string>();
        tmp.log_path =
            offline["log_path"].as<std::string>();
        tmp.viewpoints_csv =
            offline["viewpoints_csv"].as<std::string>();
        tmp.local_map_manifest_csv =
            offline["local_map_manifest_csv"].as<std::string>();
        tmp.blocks_index_csv =
            offline["blocks_index_csv"].as<std::string>();
        tmp.blocks_dir =
            offline["blocks_dir"].as<std::string>();
        if (offline["yaw_samples"])
            tmp.yaw_samples = offline["yaw_samples"].as<int>();
        if (tmp.yaw_samples < 1) {
            std::cerr << "offline_sampler.yaw_samples must be positive" << std::endl;
            return false;
        }
        tmp.save_scan_pcd =
            offline["save_scan_pcd"].as<bool>();

        // ================= map =================
        const auto map = root["map"];
        tmp.map_config.resolution =
            map["resolution"].as<double>();
        tmp.map_config.padding =
            map["padding"].as<double>();
        tmp.map_config.min_points_per_voxel =
            map["min_points_per_voxel"].as<int>();

        // ================= scancontext =================
        const auto scancontext = root["scancontext"];
        tmp.sc2_config.lidar_height_offset =
            scancontext["lidar_height_offset"].as<double>();
        tmp.sc2_config.pc_max_radius =
            scancontext["pc_max_radius"].as<double>();
        tmp.sc2_config.top_k =
            scancontext["top_k"].as<int>();

        // ================= sampler =================
        const auto sampler = root["sampler"];
        auto& s = tmp.sample_config;

        s.r_clearance =
            sampler["r_clearance"].as<double>();
        s.r_separation =
            sampler["r_separation"].as<double>();
        s.ray_directions =
            sampler["ray_directions"].as<int>();
        s.ray_max_range =
            sampler["ray_max_range"].as<double>();
        s.min_ray_hits =
            sampler["min_ray_hits"].as<int>();
        s.min_expand_dist =
            sampler["min_expand_dist"].as<double>();
        s.max_expand_dist =
            sampler["max_expand_dist"].as<double>();
        s.reference_window_start =
            sampler["reference_window_start"].as<int>();
        s.reference_window_end =
            sampler["reference_window_end"].as<int>();
        s.stop_ratio =
            sampler["stop_ratio"].as<double>();
        s.window_size =
            sampler["window_size"].as<int>();
        s.max_iterations =
            sampler["max_iterations"].as<std::size_t>();
        s.random_seed =
            sampler["random_seed"].as<std::uint32_t>();

        // ================= scanner =================
        const auto scanner = root["actual_scanner"];
        auto& sc = tmp.scanner_config;
        sc.csv_path =
            (std::filesystem::path(yaml_path).parent_path() /
             scanner["sample_csv_file"].as<std::string>()).string();
        sc.min_range =
            scanner["min_range"].as<double>();
        sc.max_range =
            scanner["max_range"].as<double>();
        sc.mount_roll_deg =
            scanner["mount_roll_deg"].as<double>();
        sc.mount_pitch_deg =
            scanner["mount_pitch_deg"].as<double>();
        sc.mount_yaw_deg =
            scanner["mount_yaw_deg"].as<double>();
        sc.min_point_num =
            scanner["min_point_num"].as<int>();
        sc.duration =
            scanner["duration"].as<double>();
        sc.point_rate =
            scanner["point_rate"].as<double>();
        sc.voxel =
            scanner["voxel"].as<double>();
        sc.start_index =
            scanner["start_index"].as<int>();
        sc.stride =
            scanner["stride"].as<int>();
        sc.threads =
            scanner["threads"].as<int>();

        // ================= 基本参数检查 =================

        if (tmp.map_pcd_path.empty() ||
            tmp.database_path.empty() ||
            tmp.map_config.resolution <= 0.0 ||
            tmp.map_config.min_points_per_voxel <= 0 ||
            s.r_clearance < 0.0 ||
            s.r_separation <= 0.0 ||
            s.ray_directions <= 0 ||
            s.ray_max_range <= 0.0 ||
            s.min_ray_hits < 0 ||
            s.min_expand_dist <= 0.0 ||
            s.max_expand_dist < s.min_expand_dist ||
            s.reference_window_start < 0 ||
            s.reference_window_end < s.reference_window_start ||
            s.stop_ratio < 0.0 ||
            s.stop_ratio > 1.0 ||
            s.window_size <= 0 ||
            s.max_iterations == 0 ||
            sc.min_range < 0.0 ||
            sc.max_range <= sc.min_range)
        {
            std::cerr << "Invalid offline sampler config"
                      << std::endl;
            return false;
        }

        config = std::move(tmp);

        return true;
    }
    catch (const YAML::Exception& e)
    {
        std::cerr
            << "Failed to load YAML config: "
            << yaml_path
            << "\nReason: "
            << e.what()
            << std::endl;

        return false;
    }
    catch (const std::exception& e)
    {
        std::cerr
            << "Config error: "
            << e.what()
            << std::endl;

        return false;
    }
}



bool LoadOnlineLocConfig(
    const std::string& yaml_path,
    OnlineLocConfig& config)
{
    try
    {
        YAML::Node root = YAML::LoadFile(yaml_path);

        // 临时对象：全部解析成功后再更新 config
        OnlineLocConfig tmp{};

        // =====================================
        // 1. online_loc
        // =====================================
        const YAML::Node online = root["online_loc"];

        if (!online || !online.IsMap())
        {
            std::cerr << "[Config] Missing online_loc section\n";
            return false;
        }

        tmp.map_path =
            online["map_path"].as<std::string>();
        if (online["query_pcd_path"])
            tmp.query_pcd_path = online["query_pcd_path"].as<std::string>();

        tmp.database_path =
            online["database_path"].as<std::string>();

        tmp.save_log_path =
            online["save_log_path"].as<std::string>();

        tmp.save_scan_pcd =
            online["save_scan_pcd"].as<bool>();
        tmp.restore_pitch_to_horizon =
            online["restore_pitch_to_horizon"].as<double>();
        if (online["registration_voxel_size"])
            tmp.registration_voxel_size = online["registration_voxel_size"].as<float>();
        if (!std::isfinite(tmp.registration_voxel_size) || tmp.registration_voxel_size <= 0.0f) {
            std::cerr << "[Config] registration_voxel_size must be finite and positive\n";
            return false;
        }
        if (online["use_raw_query_cloud"])
            tmp.use_raw_query_cloud = online["use_raw_query_cloud"].as<bool>();
        if (online["use_coarse_registration"])
            tmp.use_coarse_registration = online["use_coarse_registration"].as<bool>();
        if (online["early_stop_fitness_threshold"])
            tmp.early_stop_fitness_threshold = online["early_stop_fitness_threshold"].as<double>();
        if (!std::isfinite(tmp.early_stop_fitness_threshold) || tmp.early_stop_fitness_threshold < 0.0) {
            std::cerr << "[Config] early_stop_fitness_threshold must be finite and non-negative\n";
            return false;
        }

        const YAML::Node yaw_search = root["yaw_search"];
        if (yaw_search) {
            if (!yaw_search.IsMap()) {
                std::cerr << "[Config] yaw_search must be a mapping\n";
                return false;
            }
            auto& cfg = tmp.yaw_search;
            if (yaw_search["enabled"])
                cfg.enabled = yaw_search["enabled"].as<bool>();
            if (yaw_search["max_fitness"])
                cfg.max_fitness = yaw_search["max_fitness"].as<double>();
            if (yaw_search["overlap_distance"])
                cfg.overlap_distance = yaw_search["overlap_distance"].as<double>();
            if (yaw_search["min_overlap"])
                cfg.min_overlap = yaw_search["min_overlap"].as<double>();
            if (!std::isfinite(cfg.max_fitness) || cfg.max_fitness <= 0 ||
                !std::isfinite(cfg.overlap_distance) || cfg.overlap_distance <= 0 ||
                !std::isfinite(cfg.min_overlap) || cfg.min_overlap < 0 || cfg.min_overlap > 1) {
                std::cerr << "[Config] yaw_search requires positive finite max_fitness and overlap_distance, "
                             "and min_overlap in [0, 1]\n";
                return false;
            }
        }

        const YAML::Node gicp = root["small_gicp"];
        if (gicp) {
            if (!gicp.IsMap()) {
                std::cerr << "[Config] small_gicp must be a mapping\n";
                return false;
            }
            auto& cfg = tmp.small_gicp;
            if (gicp["covariance_neighbors"])
                cfg.covariance_neighbors = gicp["covariance_neighbors"].as<int>();
            if (gicp["max_correspondence_distance"])
                cfg.max_correspondence_distance = gicp["max_correspondence_distance"].as<double>();
            if (gicp["max_iterations"])
                cfg.max_iterations = gicp["max_iterations"].as<int>();
            if (gicp["translation_eps"])
                cfg.translation_eps = gicp["translation_eps"].as<double>();
            if (gicp["rotation_eps_deg"])
                cfg.rotation_eps_deg = gicp["rotation_eps_deg"].as<double>();
            if (gicp["num_threads"])
                cfg.num_threads = gicp["num_threads"].as<int>();
            if (gicp["min_inliers"])
                cfg.min_inliers = gicp["min_inliers"].as<int>();
            if (gicp["verbose"])
                cfg.verbose = gicp["verbose"].as<bool>();
            if (cfg.covariance_neighbors < 5 || cfg.min_inliers < 3 ||
                cfg.max_iterations < 1 || cfg.num_threads < 1) {
                std::cerr << "[Config] small_gicp requires covariance_neighbors >= 5, min_inliers >= 3, "
                             "and positive max_iterations and num_threads\n";
                return false;
            }
            if (!std::isfinite(cfg.max_correspondence_distance) || cfg.max_correspondence_distance <= 0 ||
                !std::isfinite(cfg.translation_eps) || cfg.translation_eps < 0 ||
                !std::isfinite(cfg.rotation_eps_deg) || cfg.rotation_eps_deg < 0) {
                std::cerr << "[Config] small_gicp requires a finite positive correspondence distance "
                             "and finite non-negative convergence tolerances\n";
                return false;
            }
        }

        // =====================================
        // 2. map
        // =====================================
        const YAML::Node map = root["map"];

        if (!map || !map.IsMap())
        {
            std::cerr << "[Config] Missing map section\n";
            return false;
        }

        tmp.map_config.resolution =
            map["resolution"].as<double>();

        tmp.map_config.padding =
            map["padding"].as<double>();

        tmp.map_config.min_points_per_voxel =
            map["min_points_per_voxel"].as<int>();

        // =====================================
        // 3. scanner
        // =====================================
        if (!tmp.use_raw_query_cloud) {
            const YAML::Node scanner = root["actual_scanner"];

            if (!scanner || !scanner.IsMap())
            {
                std::cerr << "[Config] Missing scanner section\n";
                return false;
            }

            auto& sc = tmp.scanner_config;
            sc.csv_path =
                (std::filesystem::path(yaml_path).parent_path() /
                 scanner["sample_csv_file"].as<std::string>()).string();
            sc.min_range =
                scanner["min_range"].as<double>();

            sc.max_range =
                scanner["max_range"].as<double>();

            sc.mount_roll_deg =
                scanner["mount_roll_deg"].as<double>();

            sc.mount_pitch_deg =
                scanner["mount_pitch_deg"].as<double>();

            sc.mount_yaw_deg =
                scanner["mount_yaw_deg"].as<double>();
            sc.min_point_num =
                scanner["min_point_num"].as<int>();

            sc.duration =
                scanner["duration"].as<double>();
            sc.point_rate =
                scanner["point_rate"].as<double>();
            sc.voxel =
                scanner["voxel"].as<double>();
            sc.start_index =
                scanner["start_index"].as<int>();
            sc.stride =
                scanner["stride"].as<int>();
            sc.threads =
                scanner["threads"].as<int>();

            if (sc.min_range < 0.0 ||
                sc.max_range <= sc.min_range)
            {
                std::cerr << "[Config] Invalid scanner parameters\n";
                return false;
            }
        }
        // =====================================
        // 4. scancontext
        // =====================================
        const YAML::Node scancontext = root["scancontext"];

        if (!scancontext || !scancontext.IsMap())
        {
            std::cerr << "[Config] Missing scancontext section\n";
            return false;
        }

        tmp.sc2_config.lidar_height_offset =
            scancontext["lidar_height_offset"].as<double>();

        tmp.sc2_config.pc_max_radius =
            scancontext["pc_max_radius"].as<double>();
        tmp.sc2_config.top_k =
            scancontext["top_k"].as<int>();

        // =====================================
        // 5. quatro
        // =====================================
        const YAML::Node quatro = root["quatro"];

        if (!quatro || !quatro.IsMap())
        {
            std::cerr << "[Config] Missing quatro section\n";
            return false;
        }

        auto& q = tmp.matcher_config.quatro_config;

        q.use_optimized_matching =
            quatro["use_optimized_matching"].as<bool>();

        q.estimat_scale =
            quatro["estimat_scale"].as<bool>();

        q.quatro_max_num_corres =
            quatro["quatro_max_num_corres"].as<int>();

        q.quatro_max_iter =
            quatro["quatro_max_iter"].as<int>();

        q.quatro_distance_threshold =
            quatro["quatro_distance_threshold"].as<double>();

        q.fpfh_normal_radius =
            quatro["fpfh_normal_radius"].as<double>();

        q.fpfh_radius =
            quatro["fpfh_radius"].as<double>();

        q.noise_bound =
            quatro["noise_bound"].as<double>();

        q.rot_gnc_factor =
            quatro["rot_gnc_factor"].as<double>();

        q.rot_cost_diff_thr =
            quatro["rot_cost_diff_thr"].as<double>();

        // =====================================
        // 6. nano_gicp
        // =====================================
        const YAML::Node nano = root["nano_gicp"];

        if (!nano || !nano.IsMap())
        {
            std::cerr << "[Config] Missing nano_gicp section\n";
            return false;
        }

        auto& g = tmp.matcher_config.gicp_config;

        g.nano_thread_number =
            nano["nano_thread_number"].as<int>();

        g.nano_correspondences_number =
            nano["nano_correspondences_number"].as<int>();

        g.nano_max_iter =
            nano["nano_max_iter"].as<int>();

        g.nano_ransac_max_iter =
            nano["nano_ransac_max_iter"].as<int>();

        g.max_corr_dist =
            nano["max_corr_dist"].as<double>();

        g.icp_score_thr =
            nano["icp_score_thr"].as<double>();

        g.transformation_epsilon =
            nano["transformation_epsilon"].as<double>();

        g.euclidean_fitness_epsilon =
            nano["euclidean_fitness_epsilon"].as<double>();

        g.ransac_outlier_rejection_threshold =
            nano["ransac_outlier_rejection_threshold"].as<double>();

        // =====================================
        // 7. map_matcher（可选）
        // =====================================
        const YAML::Node matcher = root["map_matcher"] ? root["map_matcher"] : root["matcher"];

        if (matcher)
        {
            if (!matcher.IsMap())
            {
                std::cerr << "[Config] map_matcher must be a map\n";
                return false;
            }

            auto& m = tmp.matcher_config;

            if (matcher["enable_quatro"])
                m.enable_quatro =
                    matcher["enable_quatro"].as<bool>();
        }

        // =====================================
        // 8. 参数合法性检查
        // =====================================
        if (tmp.map_path.empty() ||
            tmp.database_path.empty() ||
            tmp.save_log_path.empty())
        {
            std::cerr << "[Config] Path cannot be empty\n";
            return false;
        }

        if (tmp.map_config.resolution <= 0.0 ||
            tmp.map_config.padding < 0.0 ||
            tmp.map_config.min_points_per_voxel <= 0)
        {
            std::cerr << "[Config] Invalid map parameters\n";
            return false;
        }

        if (tmp.sc2_config.pc_max_radius <= 0.0)
        {
            std::cerr << "[Config] Invalid Scan Context radius\n";
            return false;
        }

        // 全部成功后提交
        config = std::move(tmp);

        std::cout << "[Config] Online localization config loaded: "
                  << yaml_path << '\n';

        return true;
    }
    catch (const YAML::Exception& e)
    {
        std::cerr << "[Config] YAML error: "
                  << e.what() << '\n';
        return false;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[Config] Error: "
                  << e.what() << '\n';
        return false;
    }
}


}  // namespace utils
}  // namespace reloc
