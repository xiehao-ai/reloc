#include "reloc/loc/offline_sampler.hpp"
#include "reloc/utils/common.hpp"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<rclcpp::Node>("reloc_offline");
    const auto config_file = node->declare_parameter<std::string>("config_file", "");
    reloc::utils::OfflineSamplerConfig config;
    reloc::loc::OfflineSampler localizer;
    const bool success = reloc::utils::LoadOfflineSamplerConfig(config_file, config) &&
                         localizer.Initialize(config) && localizer.Run() == 0;
    rclcpp::shutdown();
    return success ? 0 : 1;
}
