#pragma once

#include "reloc/utils/types.hpp"

#include <filesystem>
#include <opencv2/core.hpp>
#include <utility>
#include <vector>

namespace reloc::loc {

class PanoramaIndex
{
public:
    static bool Build(const std::filesystem::path& database_path);
    bool Load(const std::filesystem::path& database_path, std::size_t expected_keyframes);

    // Ranked keyframe IDs. Yaw is filled by the caller using the existing alignment.
    std::vector<std::pair<int, float>> Rank(const utils::CloudT& cloud) const;

private:
    cv::Mat spectra_;
};

}  // namespace reloc::loc
