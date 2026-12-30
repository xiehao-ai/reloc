#pragma once

#include <string>
#include <yaml-cpp/yaml.h>
#include <exception>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <Eigen/Dense>
#include <fstream>
#include <iomanip>
#include <vector>
#include <pcl/filters/voxel_grid.h>

#include "reloc/utils/types.hpp"


namespace reloc {
namespace utils {


bool DownsampleCloud(
    const CloudConstPtr& input,
    CloudPtr& output,
    float leaf_size);

bool SaveScanContextImage(
    const std::string& output_path,
    const Eigen::MatrixXd& sc,
    int scale = 10);


bool LoadOfflineSamplerConfig(
    const std::string& yaml_path,
    OfflineSamplerConfig& config);

bool LoadOnlineLocConfig(
    const std::string& yaml_path,
    OnlineLocConfig& config);

bool SaveKeyframePoses(
    const std::string& filename,
    const std::vector<KeyframePose>& poses);

bool LoadKeyframePoses(
    const std::string& filename,
    std::vector<KeyframePose>& poses);

}  // namespace utils
}  // namespace reloc