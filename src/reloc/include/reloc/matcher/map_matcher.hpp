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

// Nano-GICP
#include <nano_gicp/point_type_nano_gicp.hpp>
#include <nano_gicp/nano_gicp.hpp>
// Quatro
#include "quatro/quatro_module.h"

#include "reloc/utils/types.hpp"


namespace reloc{
namespace matcher{


// using utils::PointT = pcl::PointXYZI;
// using utils::CloudT = pcl::PointCloud<utils::PointT>;
// using utils::CloudPtr = utils::CloudT::Ptr;
// using utils::CloudConstPtr = utils::CloudT::ConstPtr;




struct RegistrationOutput
{
    bool is_valid_ = false;
    bool is_converged_ = false;
    double score_ = std::numeric_limits<double>::max();
    Eigen::Matrix4d pose_between_eig_ = Eigen::Matrix4d::Identity();
};

class MapMatcher
{
private:
    // SCManager sc_manager_;
    nano_gicp::NanoGICP<utils::PointT, utils::PointT> nano_gicp_;
    std::shared_ptr<quatro<utils::PointT>> quatro_handler_ = nullptr;
    int closest_keyframe_idx_ = -1;
    utils::CloudPtr src_cloud_;
    utils::CloudConstPtr dst_cloud_;   // 从已经保存的地图关键帧中选出来的目标点云
    utils::CloudT coarse_aligned_;
    utils::CloudT aligned_;
    utils::MapMatcherConfig config_;

    // std::vector<utils::CloudConstPtr> saved_map_pcd_;

public:
    explicit MapMatcher(const utils::MapMatcherConfig &config);
    ~MapMatcher();
    // void UpdateScancontext(const utils::CloudT& cloud);
    // void BuildScancontextIndex();
    // int FetchClosestKeyframeIdx(const utils::CloudT& query_pcd);
    // PcdPair setSrcAndDstCloud(const PosePcd &query_keyframe,
    //                           const std::vector<PosePcdReduced> &saved_keyframes,
    //                           const int dst_idx,
    //                           const int submap_range,
    //                           const double voxel_res,
    //                           const bool enable_quatro);
    RegistrationOutput IcpAlignment(const utils::CloudT& src,
                                    const utils::CloudT& dst);
    RegistrationOutput IcpAlignment(
        const utils::CloudT& src,
        const utils::CloudT& dst,
        const Eigen::Matrix4d& initial_pose);

    RegistrationOutput CoarseToFineAlignment(const utils::CloudT& src,
                                             const utils::CloudT& dst);
    RegistrationOutput PerformMapMatcher(const utils::CloudT& query_pcd,
                                         const utils::CloudT& map,
                                         const int closest_keyframe_idx);
    // RegistrationOutput PerformCoarseMatch(const utils::CloudT& query_pcd,
    //                                      const utils::CloudT& map,
    //                                      const int closest_keyframe_idx);

    int GetClosestKeyframeidx();

    RegistrationOutput CoarseAlignment(const utils::CloudT& src,
                                        const utils::CloudT& dst);

};

}  // namespace matcher
}  // namespace reloc


