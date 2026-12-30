#include "reloc/matcher/map_matcher.hpp"
#include "reloc/utils/utils_log.hpp"


namespace reloc{
namespace matcher{

MapMatcher::MapMatcher(const utils::MapMatcherConfig &config)
{
    config_ = config;
    src_cloud_.reset(new utils::CloudT);
    dst_cloud_.reset(new utils::CloudT);

    const auto &gc = config_.gicp_config;
    const auto &qc = config_.quatro_config;
    //// nano_gicp init
    nano_gicp_.setNumThreads(gc.nano_thread_number);
    nano_gicp_.setCorrespondenceRandomness(gc.nano_correspondences_number);
    nano_gicp_.setMaximumIterations(gc.nano_max_iter);
    nano_gicp_.setRANSACIterations(gc.nano_ransac_max_iter);
    nano_gicp_.setMaxCorrespondenceDistance(gc.max_corr_dist);
    nano_gicp_.setTransformationEpsilon(gc.transformation_epsilon);
    nano_gicp_.setEuclideanFitnessEpsilon(gc.euclidean_fitness_epsilon);
    nano_gicp_.setRANSACOutlierRejectionThreshold(gc.ransac_outlier_rejection_threshold);
    //// quatro init
    quatro_handler_ = std::make_shared<quatro<pcl::PointXYZI>>(qc.fpfh_normal_radius,
                                                          qc.fpfh_radius,
                                                          qc.noise_bound,
                                                          qc.rot_gnc_factor,
                                                          qc.rot_cost_diff_thr,
                                                          qc.quatro_max_iter,
                                                          qc.estimat_scale,
                                                          qc.use_optimized_matching,
                                                          qc.quatro_distance_threshold,
                                                          qc.quatro_max_num_corres);
}

MapMatcher::~MapMatcher() {}

// void MapMatcher::UpdateScancontext(const utils::CloudT& cloud)
// {
//     sc_manager_.makeAndSaveScancontextAndKeys(cloud);
// }

// void MapMatcher::BuildScancontextIndex()
// {
//     sc_manager_.buildSearchTree();
// }



// int MapMatcher::FetchClosestKeyframeIdx(const utils::CloudT& cloud)
// {
//     auto [idx, yaw] = sc_manager_.queryClosestKeyframeID(cloud);
//     if (idx >= 0){
//         closest_keyframe_idx_ = idx;
//         return idx;
//     }
//     return -1;   
// }


RegistrationOutput MapMatcher::IcpAlignment(const pcl::PointCloud<pcl::PointXYZI> &src,
                                            const pcl::PointCloud<pcl::PointXYZI> &dst)
{
    RegistrationOutput reg_output;
    aligned_.clear();
    // merge subkeyframes before ICP
    pcl::PointCloud<pcl::PointXYZI>::Ptr src_cloud(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::PointCloud<pcl::PointXYZI>::Ptr dst_cloud(new pcl::PointCloud<pcl::PointXYZI>());
    *src_cloud = src;
    *dst_cloud = dst;
    nano_gicp_.setInputSource(src_cloud);
    nano_gicp_.calculateSourceCovariances();
    nano_gicp_.setInputTarget(dst_cloud);
    nano_gicp_.calculateTargetCovariances();
    nano_gicp_.align(aligned_);

    // handle results
    reg_output.score_ = nano_gicp_.getFitnessScore();
    // if matchness score is lower than threshold, (lower is better)
    if (nano_gicp_.hasConverged() && reg_output.score_ < config_.gicp_config.icp_score_thr)
    {
        reg_output.is_valid_ = true;
        reg_output.is_converged_ = true;
        reg_output.pose_between_eig_ = nano_gicp_.getFinalTransformation().cast<double>();
    }
    return reg_output;
}


RegistrationOutput MapMatcher::IcpAlignment(
    const utils::CloudT& src,
    const utils::CloudT& dst,
    const Eigen::Matrix4d& initial_pose)
{
    RegistrationOutput reg_output;
    aligned_.clear();

    if (src.empty() ||
        dst.empty() ||
        !initial_pose.allFinite()) {
        return reg_output;
    }

    utils::CloudT::Ptr src_cloud(new utils::CloudT(src));
    utils::CloudT::Ptr dst_cloud(new utils::CloudT(dst));

    nano_gicp_.setInputSource(src_cloud);
    nano_gicp_.calculateSourceCovariances();

    nano_gicp_.setInputTarget(dst_cloud);
    nano_gicp_.calculateTargetCovariances();

    // Nano-GICP 使用初始位姿
    nano_gicp_.align(
        aligned_,
        initial_pose.cast<float>());

    reg_output.is_converged_ =
        nano_gicp_.hasConverged();

    if (!reg_output.is_converged_) {
        return reg_output;
    }

    reg_output.score_ =
        nano_gicp_.getFitnessScore();

    reg_output.pose_between_eig_ =
        nano_gicp_.getFinalTransformation().cast<double>();

    reg_output.is_valid_ =
        std::isfinite(reg_output.score_) &&
        reg_output.pose_between_eig_.allFinite() &&
        reg_output.score_ < config_.gicp_config.icp_score_thr;

    return reg_output;
}


RegistrationOutput MapMatcher::CoarseToFineAlignment(const utils::CloudT& src, const utils::CloudT& dst)
{
    RegistrationOutput reg_output;
    coarse_aligned_.clear();

    reg_output.pose_between_eig_ = (quatro_handler_->align(src, dst, reg_output.is_converged_));
    if (!reg_output.is_converged_)
    {
        return reg_output;
    }
    else // if valid,
    {
        // coarse align with the result of Quatro
        // coarse_aligned_ = transformPcd(src, reg_output.pose_between_eig_);
        const auto &fine_output = IcpAlignment(coarse_aligned_, dst);
        const auto quatro_tf_ = reg_output.pose_between_eig_;
        reg_output = fine_output;
        reg_output.pose_between_eig_ = fine_output.pose_between_eig_ * quatro_tf_;
    }
    return reg_output;
}

RegistrationOutput MapMatcher::PerformMapMatcher(const utils::CloudT& src_cloud,
                                                 const utils::CloudT& dst_cloud,
                                                 const int closest_keyframe_idx)
{
    RegistrationOutput reg_output;
    closest_keyframe_idx_ = closest_keyframe_idx;
    if (closest_keyframe_idx_ >= 0)
    {
        // Quatro + NANO-GICP to check loop (from front_keyframe to closest
        // keyframe's neighbor)
        // const auto &[src_cloud, dst_cloud] = setSrcAndDstCloud(query_keyframe,
        //                                                        saved_keyframes,
        //                                                        closest_keyframe_idx_,
        //                                                        config_.num_submap_keyframes_,
        //                                                        config_.voxel_res_,
        //                                                        config_.enable_quatro_);
        // Only for visualization
        // *src_cloud_ = src_cloud;
        // *dst_cloud_ = dst_cloud;

        if (config_.enable_quatro)
        {
            LOC_INFO("Execute coarse-to-fine alignment: {} vs {}", src_cloud.size(), dst_cloud.size());
            return CoarseToFineAlignment(src_cloud, dst_cloud);
        }
        else
        {
            LOC_INFO("Execute GICP alignment: {} vs {}", src_cloud.size(), dst_cloud.size());
            return IcpAlignment(src_cloud, dst_cloud);
        }
    }
    else
    {
        return reg_output; // dummy output whose `is_valid` is false
    }
}


int MapMatcher::GetClosestKeyframeidx()
{
    return closest_keyframe_idx_;
}


RegistrationOutput MapMatcher::CoarseAlignment(const utils::CloudT& src, const utils::CloudT& dst){
    RegistrationOutput reg_output;
    coarse_aligned_.clear();
    reg_output.pose_between_eig_ = (quatro_handler_->align(src, dst, reg_output.is_converged_));
    return reg_output;
}


}  // namespace matcher
}  // namespace reloc
