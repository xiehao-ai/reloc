#include "reloc/loc/online_localization.hpp"
#include "reloc/utils/common.hpp"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<rclcpp::Node>("reloc_online");
    const auto config_file = node->declare_parameter<std::string>("config_file", "");
    reloc::utils::OnlineLocConfig config;
    reloc::loc::OnlineLoc localizer;
    const bool success = reloc::utils::LoadOnlineLocConfig(config_file, config) &&
                         localizer.Initialize(config) && localizer.Run() == 0;
    rclcpp::shutdown();
    return success ? 0 : 1;
}
