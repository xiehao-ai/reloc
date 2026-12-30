#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

namespace {

using sensor_msgs::msg::NavSatFix;
constexpr double kDegreesToRadians = 0.017453292519943295;
constexpr double kWgs84Radius = 6378137.0;
constexpr double kWgs84Flattening = 1.0 / 298.257223563;
constexpr double kWgs84EccentricitySquared = kWgs84Flattening * (2.0 - kWgs84Flattening);

Eigen::Vector3d ToEcef(double latitude, double longitude, double altitude)
{
    const double sin_lat = std::sin(latitude);
    const double cos_lat = std::cos(latitude);
    const double radius = kWgs84Radius / std::sqrt(1.0 - kWgs84EccentricitySquared * sin_lat * sin_lat);
    return {(radius + altitude) * cos_lat * std::cos(longitude),
            (radius + altitude) * cos_lat * std::sin(longitude),
            (radius * (1.0 - kWgs84EccentricitySquared) + altitude) * sin_lat};
}

struct EnuOrigin
{
    Eigen::Vector3d ecef;
    Eigen::Matrix3d ecef_to_enu;
};

class RtkTrajectoryNode : public rclcpp::Node
{
public:
    RtkTrajectoryNode() : Node("rtk_trajectory")
    {
        const std::filesystem::path directory = declare_parameter<std::string>("pose_output_dir", "");
        if (directory.empty())
            throw std::runtime_error("Set pose_output_dir to the trajectory output directory");

        const auto raw_path = directory / "rtk_wgs84.txt";
        const auto enu_path = directory / "rtk_enu_xyz.txt";
        if (std::filesystem::exists(raw_path) || std::filesystem::exists(enu_path))
            throw std::runtime_error("RTK trajectory files already exist in " + directory.string());
        raw_.open(raw_path);
        enu_.open(enu_path);
        if (!raw_ || !enu_)
            throw std::runtime_error("Cannot open RTK trajectory files in " + directory.string());
        raw_.exceptions(std::ios::failbit | std::ios::badbit);
        enu_.exceptions(std::ios::failbit | std::ios::badbit);
        raw_ << "# timestamp_ns latitude_deg longitude_deg ellipsoid_height_m navsat_status" << std::endl;
        raw_ << std::setprecision(std::numeric_limits<double>::max_digits10);
        enu_ << std::fixed << std::setprecision(9);

        subscription_ = create_subscription<NavSatFix>(
            "fix", rclcpp::SensorDataQoS().keep_last(100),
            [this](const NavSatFix& fix) { Record(fix); });
        RCLCPP_INFO(get_logger(), "Recording %s in %s", subscription_->get_topic_name(), directory.c_str());
    }

private:
    void Record(const NavSatFix& fix)
    {
        const auto& stamp = fix.header.stamp;
        const std::int64_t timestamp_ns = static_cast<std::int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
        raw_ << timestamp_ns << ' ' << fix.latitude << ' ' << fix.longitude << ' '
             << fix.altitude << ' ' << static_cast<int>(fix.status.status) << std::endl;

        if (fix.status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX ||
            !std::isfinite(fix.latitude) || !std::isfinite(fix.longitude) || !std::isfinite(fix.altitude) ||
            std::abs(fix.latitude) > 90.0 || std::abs(fix.longitude) > 180.0)
            return;

        const double latitude = fix.latitude * kDegreesToRadians;
        const double longitude = fix.longitude * kDegreesToRadians;
        const auto ecef = ToEcef(latitude, longitude, fix.altitude);
        if (!origin_) {
            auto& origin = origin_.emplace();
            origin.ecef = ecef;
            const double sin_lat = std::sin(latitude);
            const double cos_lat = std::cos(latitude);
            const double sin_lon = std::sin(longitude);
            const double cos_lon = std::cos(longitude);
            origin.ecef_to_enu << -sin_lon, cos_lon, 0.0,
                                  -sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat,
                                   cos_lat * cos_lon, cos_lat * sin_lon, sin_lat;
        }
        const Eigen::Vector3d point = origin_->ecef_to_enu * (ecef - origin_->ecef);
        enu_ << point.x() << ' ' << point.y() << ' ' << point.z() << std::endl;
    }

    std::ofstream raw_;
    std::ofstream enu_;
    std::optional<EnuOrigin> origin_;
    rclcpp::Subscription<NavSatFix>::SharedPtr subscription_;
};

}  // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<RtkTrajectoryNode>());
    } catch (const std::exception& error) {
        RCLCPP_ERROR(rclcpp::get_logger("rtk_trajectory"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
