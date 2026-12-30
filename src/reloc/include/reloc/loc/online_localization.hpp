#pragma once

#include "reloc/map/sampling_3d.hpp"
#include "reloc/map/actual_mid360_scanner.hpp"
#include "reloc/matcher/map_matcher.hpp"
#include "reloc/loc/panorama_index.hpp"
#include "Scancontext.h"


namespace reloc {
namespace loc{

struct OnlineLocResult
{
    Eigen::Matrix4d T_map_lidar = Eigen::Matrix4d::Identity();
    int candidate_idx = -1;
    double fitness = 0.0;
    double overlap = 0.0;
};

class OnlineLoc
{
private:
    struct RegistrationQuality
    {
        double fitness = 0.0;
        double clipped_fitness = 0.0;
        double overlap = 0.0;
    };

    SCManager sc_manager_;
    PanoramaIndex panorama_index_;
    bool panorama_available_ = false;
    utils::OnlineLocConfig config_;
    std::unique_ptr<matcher::MapMatcher> matcher_;
    std::unique_ptr<map::ActualMid360Scanner> scanner_;
    int VerifyCandidates(const std::vector<std::pair<int, float>>& candidates,
                          const std::vector<utils::KeyframePose>& keyframe_poses,
                          const utils::CloudT& query_local_map, const Eigen::Matrix4d& T_body_lidar,
                          bool require_geometry, bool save_pcd, const std::string& res_dir,
                          OnlineLocResult& result);
    bool RegisterGICP(const utils::CloudT& real_scan, const utils::CloudT& local_map,
                      const Eigen::Matrix4d& initial_pose, Eigen::Matrix4d& final_pose,
                      RegistrationQuality& quality);

public:
    OnlineLoc() = default;
    ~OnlineLoc() = default;

    bool Initialize(const utils::OnlineLocConfig& config);
    bool CreateOutputDirectories();
    bool CreateLog();
    void EigenToPcl(const std::vector<Eigen::Vector3d>& points, utils::CloudT& cloud);
    void PrintOnlineLocConfig(const utils::OnlineLocConfig& config);
    int Run();
    int Run(const utils::CloudConstPtr& query_pcd, OnlineLocResult& result, bool require_geometry = false,
            const std::string& output_dir = {});
    bool RegisterQuatro(const utils::CloudT& source, const utils::CloudT& target,
                        Eigen::Matrix4d& correction) const;

};

}  // namespace loc
}  // namespace reloc
