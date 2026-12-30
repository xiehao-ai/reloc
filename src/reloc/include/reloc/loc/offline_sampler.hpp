#pragma once

#include "reloc/map/sampling_3d.hpp"
#include "reloc/map/actual_mid360_scanner.hpp"
#include "Scancontext.h"
#include <fstream>
#include <iomanip>
#include <vector>

namespace reloc {
namespace loc{



class OfflineSampler
{
private:
    SCManager sc_manager_;
    utils::OfflineSamplerConfig config_;
    std::unique_ptr<map::Sampler> sampler_;
    std::unique_ptr<map::ActualMid360Scanner> scanner_;

public:
    OfflineSampler() = default;
    ~OfflineSampler() = default;

    bool Initialize(const utils::OfflineSamplerConfig& config);
    bool CreateOutputDirectories();
    bool CreateLog();
    void UpdateScancontext(const utils::CloudT& cloud);
    void EigenToPcl(const std::vector<Eigen::Vector3d>& points, utils::CloudT& cloud);
    bool SaveViewpointsTXT(const std::vector<Eigen::Vector3d>& viewpoints, const std::string& path);
    bool SaveViewpointsPCD(const std::vector<Eigen::Vector3d>& viewpoints, const std::string& path);
    void PrintOfflineSamplerConfig(const utils::OfflineSamplerConfig& config);
    int Run();

};

}  // namespace loc
}  // namespace reloc
