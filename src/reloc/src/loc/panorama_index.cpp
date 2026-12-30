#include "reloc/loc/panorama_index.hpp"
#include "reloc/utils/common.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <pcl/io/pcd_io.h>
#include <sstream>
#include <unistd.h>

namespace reloc::loc {
namespace {

constexpr int kAzimuthBins = 90;
constexpr int kElevationBins = 16;
constexpr int kRangeBins = 7;
constexpr int kDepthChannels = 2;
constexpr int kFrequencies = kAzimuthBins / 2 + 1;
constexpr int kSpectrumColumns = (kRangeBins + kDepthChannels) * kElevationBins * kFrequencies;
constexpr std::array<double, kRangeBins - 1> kRangeEdges{2.0, 4.0, 7.0, 11.0, 16.0, 23.0};
constexpr std::uint32_t kMagic = 0x50414e4f;
constexpr std::uint32_t kVersion = 1;
constexpr double kDegrees = 180.0 / 3.14159265358979323846;
constexpr auto kIndexName = "panorama_index.bin";
constexpr std::size_t kRowBytes = kSpectrumColumns * sizeof(cv::Vec2f);

struct IndexHeader
{
    std::uint32_t magic;
    std::uint32_t version;
    std::uint64_t count;
};
static_assert(sizeof(IndexHeader) == 16);

cv::Mat Describe(const utils::CloudT& cloud)
{
    std::vector<cv::Mat> occupancy;
    for (int i = 0; i < kRangeBins; ++i)
        occupancy.push_back(cv::Mat::zeros(kElevationBins, kAzimuthBins, CV_32F));
    cv::Mat depth(kElevationBins, kAzimuthBins, CV_32F,
                  cv::Scalar(std::numeric_limits<float>::infinity()));
    for (const auto& p : cloud) {
        const double horizontal = std::hypot(p.x, p.y);
        const double range = std::hypot(horizontal, p.z);
        const double elevation = std::atan2(p.z, horizontal) * kDegrees;
        if (!std::isfinite(range) || range < 0.5 || range > 30.0 || std::abs(elevation) >= 40.0)
            continue;
        const double azimuth = std::atan2(p.y, p.x) * kDegrees;
        const double wrapped = azimuth < 0 ? azimuth + 360.0 : azimuth;
        const int col = std::min(static_cast<int>(wrapped * kAzimuthBins / 360.0), kAzimuthBins - 1);
        const int row = std::min(static_cast<int>((elevation + 40.0) * kElevationBins / 80.0),
                                 kElevationBins - 1);
        const auto band = std::lower_bound(kRangeEdges.begin(), kRangeEdges.end(), range) - kRangeEdges.begin();
        occupancy[band].at<float>(row, col) = 1.0f;
        auto& nearest = depth.at<float>(row, col);
        nearest = std::min(nearest, static_cast<float>(range));
    }

    const cv::Mat azimuth_kernel = cv::getGaussianKernel(11, 1.3, CV_32F);
    const cv::Mat elevation_kernel = cv::getGaussianKernel(7, 0.7, CV_32F);
    const cv::Mat channel_kernel = cv::getGaussianKernel(5, 0.45, CV_32F);
    auto spectrum = [&](const std::vector<cv::Mat>& channels) {
        cv::Mat spatial;
        for (int channel = 0; channel < static_cast<int>(channels.size()); ++channel) {
            cv::Mat mixed = cv::Mat::zeros(kElevationBins, kAzimuthBins, CV_32F);
            for (int offset = -2; offset <= 2; ++offset) {
                const int source = std::clamp(channel + offset, 0, static_cast<int>(channels.size()) - 1);
                mixed += channel_kernel.at<float>(offset + 2) * channels[source];
            }
            cv::Mat padded, filtered;
            cv::copyMakeBorder(mixed, padded, 0, 0, 5, 5, cv::BORDER_WRAP);
            cv::sepFilter2D(padded, filtered, CV_32F, azimuth_kernel, elevation_kernel,
                            cv::Point(-1, -1), 0.0, cv::BORDER_REPLICATE);
            cv::Mat central = filtered.colRange(5, 5 + kAzimuthBins);
            cv::Mat mean;
            cv::reduce(central, mean, 1, cv::REDUCE_AVG);
            central -= cv::repeat(mean, 1, kAzimuthBins);
            spatial.push_back(central);
        }
        spatial /= std::max(cv::norm(spatial), 1e-8);
        cv::Mat frequency;
        cv::dft(spatial, frequency, cv::DFT_ROWS | cv::DFT_COMPLEX_OUTPUT);
        return frequency.colRange(0, kFrequencies).clone().reshape(2, 1);
    };

    cv::Mat visible, depth_feature;
    cv::compare(depth, std::numeric_limits<float>::infinity(), visible, cv::CMP_LT);
    visible.convertTo(visible, CV_32F, 1.0 / 255.0);
    cv::exp(-depth * 0.1f, depth_feature);
    cv::Mat output;
    cv::hconcat(spectrum(occupancy), spectrum({visible, depth_feature}), output);
    return output;
}

float BestCorrelation(const cv::Vec2f* query, const cv::Vec2f* candidate, int rows)
{
    std::array<cv::Vec2f, kAzimuthBins> cross{};
    for (int row = 0; row < rows; ++row) {
        for (int bin = 0; bin < kFrequencies; ++bin) {
            const auto& q = query[row * kFrequencies + bin];
            const auto& c = candidate[row * kFrequencies + bin];
            cross[bin][0] += q[0] * c[0] + q[1] * c[1];
            cross[bin][1] += q[1] * c[0] - q[0] * c[1];
        }
    }
    for (int bin = kFrequencies; bin < kAzimuthBins; ++bin) {
        const auto& positive = cross[kAzimuthBins - bin];
        cross[bin] = {positive[0], -positive[1]};
    }
    const cv::Mat input(1, kAzimuthBins, CV_32FC2, cross.data());
    cv::Mat correlation;
    cv::dft(input, correlation, cv::DFT_INVERSE | cv::DFT_SCALE | cv::DFT_REAL_OUTPUT);
    double best = 0.0;
    cv::minMaxLoc(correlation, nullptr, &best);
    return static_cast<float>(best);
}

bool BuildFile(const std::filesystem::path& database, const std::filesystem::path& temporary,
               std::size_t count)
{
    std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
    const IndexHeader header{kMagic, kVersion, count};
    output.write(reinterpret_cast<const char*>(&header), sizeof(header));
    for (std::size_t id = 0; id < count && output; ++id) {
        std::ostringstream name;
        name << "scan_" << std::setw(6) << std::setfill('0') << id << "_sensor.pcd";
        const auto scan_path = database / "scans" / name.str();
        utils::CloudT cloud;
        if (pcl::io::loadPCDFile(scan_path.string(), cloud) < 0 || cloud.empty()) {
            std::cerr << "Cannot read virtual scan " << scan_path << '\n';
            return false;
        }
        const cv::Mat descriptor = Describe(cloud);
        output.write(reinterpret_cast<const char*>(descriptor.data), kRowBytes);
    }
    output.close();
    return output.good();
}

}  // namespace

bool PanoramaIndex::Build(const std::filesystem::path& database)
{
    const auto index = database / kIndexName;
    auto temporary = index;
    temporary += ".tmp." + std::to_string(getpid());
    const auto poses_path = database / "keyframe_poses.txt";
    const auto sc_path = database / "scan_context.bin";
    try {
        const auto poses_time = std::filesystem::last_write_time(poses_path);
        const auto sc_time = std::filesystem::last_write_time(sc_path);
        std::vector<utils::KeyframePose> poses;
        if (utils::LoadKeyframePoses(poses_path.string(), poses) && !poses.empty() &&
            BuildFile(database, temporary, poses.size()) &&
            poses_time == std::filesystem::last_write_time(poses_path) &&
            sc_time == std::filesystem::last_write_time(sc_path)) {
            std::filesystem::rename(temporary, index);
            return true;
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
    }
    std::error_code ec;
    std::filesystem::remove(temporary, ec);
    return false;
}

bool PanoramaIndex::Load(const std::filesystem::path& database, std::size_t expected_keyframes)
{
    spectra_.release();
    const auto path = database / kIndexName;
    std::ifstream input(path, std::ios::binary);
    IndexHeader header{};
    if (!input.read(reinterpret_cast<char*>(&header), sizeof(header)) ||
        header.magic != kMagic || header.version != kVersion || header.count != expected_keyframes ||
        expected_keyframes == 0 || expected_keyframes > static_cast<std::size_t>(std::numeric_limits<int>::max()))
        return false;
    std::error_code ec;
    if (std::filesystem::file_size(path, ec) != sizeof(header) + expected_keyframes * kRowBytes || ec)
        return false;
    const auto index_time = std::filesystem::last_write_time(path, ec);
    if (ec || index_time < std::filesystem::last_write_time(database / "keyframe_poses.txt", ec) || ec ||
        index_time < std::filesystem::last_write_time(database / "scan_context.bin", ec) || ec)
        return false;
    cv::Mat spectra(static_cast<int>(expected_keyframes), kSpectrumColumns, CV_32FC2);
    if (!input.read(reinterpret_cast<char*>(spectra.data), expected_keyframes * kRowBytes) ||
        !cv::checkRange(spectra))
        return false;
    spectra_ = std::move(spectra);
    return true;
}

std::vector<std::pair<int, float>> PanoramaIndex::Rank(const utils::CloudT& cloud) const
{
    const auto descriptor = Describe(cloud);
    if (cv::norm(descriptor) == 0.0)
        return {};
    const auto* query = descriptor.ptr<cv::Vec2f>();
    std::vector<float> scores(spectra_.rows);
    constexpr int occupancy_rows = kRangeBins * kElevationBins;
    constexpr int occupancy_dimensions = occupancy_rows * kFrequencies;
    #pragma omp parallel for num_threads(4)
    for (int id = 0; id < spectra_.rows; ++id) {
        const auto* candidate = spectra_.ptr<cv::Vec2f>(id);
        scores[id] = 0.65f * BestCorrelation(query, candidate, occupancy_rows) +
            0.35f * BestCorrelation(query + occupancy_dimensions, candidate + occupancy_dimensions,
                                    kDepthChannels * kElevationBins);
    }
    std::vector<std::pair<int, float>> ranked;
    ranked.reserve(scores.size());
    for (int id = 0; id < spectra_.rows; ++id)
        ranked.emplace_back(id, 0.0f);
    std::sort(ranked.begin(), ranked.end(), [&](const auto& first, const auto& second) {
        return scores[first.first] == scores[second.first]
            ? first.first > second.first
            : scores[first.first] > scores[second.first];
    });
    return ranked;
}

}  // namespace reloc::loc
