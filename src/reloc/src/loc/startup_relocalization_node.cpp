#include <sstream>
#include <fstream>
#include <iomanip>
#include "reloc/loc/online_localization.hpp"
#include "reloc/utils/common.hpp"

#include <cmath>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <pcl/filters/filter.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<rclcpp::Node>("startup_relocalization");
    const auto config_file = node->declare_parameter<std::string>("config_file", "");
    const auto query_topic = node->declare_parameter<std::string>("query_topic", "/relocalization/startup_cloud");
    const auto pose_topic = node->declare_parameter<std::string>("pose_topic", "/relocalization/startup_pose");
    const auto failure_topic = node->declare_parameter<std::string>("failure_topic", "/relocalization/startup_failure");

    reloc::utils::OnlineLocConfig config;
    if (!reloc::utils::LoadOnlineLocConfig(config_file, config))
        return 1;
    config.yaw_search.max_fitness = node->declare_parameter<double>("max_fitness", config.yaw_search.max_fitness);
    if (!std::isfinite(config.yaw_search.max_fitness) || config.yaw_search.max_fitness <= 0.0) {
        RCLCPP_ERROR(node->get_logger(), "max_fitness must be positive and finite");
        return 1;
    }
    reloc::loc::OnlineLoc localizer;
    if (!localizer.Initialize(config))
        return 1;

    const auto output_dir = node->declare_parameter<std::string>("pose_output_dir", "");
    std::size_t attempt = 0;
    std::ofstream matches;
    if (!output_dir.empty()) {
        matches.open(output_dir + "/matches.csv");
        matches << "timestamp_ns,success,candidate_idx,fitness,overlap" << std::endl;
        if (!matches) {
            RCLCPP_ERROR(node->get_logger(), "Cannot write matches.csv in %s", output_dir.c_str());
            return 1;
        }
    }

    const auto pose_pub = node->create_publisher<geometry_msgs::msg::PoseStamped>(pose_topic, 1);
    const auto failure_pub = node->create_publisher<std_msgs::msg::Header>(failure_topic, 1);
    const auto query_sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
        query_topic, 1, [&](const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
            if (rclcpp::Time(msg->header.stamp).nanoseconds() == 0 || pose_pub->get_subscription_count() == 0)
                return;

            reloc::utils::CloudPtr cloud(new reloc::utils::CloudT);
            pcl::fromROSMsg(*msg, *cloud);
            cloud->is_dense = false;
            std::vector<int> finite_indices;
            pcl::removeNaNFromPointCloud(*cloud, *cloud, finite_indices);

            reloc::loc::OnlineLocResult result;
            ++attempt;
            std::string attempt_dir;
            if (config.save_scan_pcd && !output_dir.empty()) {
                std::ostringstream path;
                path << output_dir << "/attempt_" << std::setfill('0') << std::setw(3) << attempt;
                attempt_dir = path.str();
                RCLCPP_INFO_STREAM(node->get_logger(), "Scan " << rclcpp::Time(msg->header.stamp).nanoseconds()
                                   << " output directory " << attempt_dir);
            }
            const bool success = localizer.Run(cloud, result, true, attempt_dir) == 0;
            if (matches.is_open()) {
                matches << rclcpp::Time(msg->header.stamp).nanoseconds() << ',' << success << ',';
                if (success)
                    matches << result.candidate_idx << ',' << std::setprecision(17)
                            << result.fitness << ',' << result.overlap;
                else
                    matches << ",,";
                matches << std::endl;
                if (!matches) {
                    RCLCPP_ERROR(node->get_logger(), "Failed to write matches.csv");
                    matches.close();
                }
            }
            if (!success) {
                failure_pub->publish(msg->header);
                RCLCPP_WARN_STREAM(node->get_logger(), "Startup relocalization failed for scan " << rclcpp::Time(msg->header.stamp).nanoseconds());
                return;
            }

            const auto& T = result.T_map_lidar;
            const Eigen::Quaterniond q = Eigen::Quaterniond(T.block<3, 3>(0, 0)).normalized();
            geometry_msgs::msg::PoseStamped pose;
            pose.header.stamp = msg->header.stamp;
            pose.header.frame_id = "camera_init";
            pose.pose.position.x = T(0, 3);
            pose.pose.position.y = T(1, 3);
            pose.pose.position.z = T(2, 3);
            pose.pose.orientation.x = q.x();
            pose.pose.orientation.y = q.y();
            pose.pose.orientation.z = q.z();
            pose.pose.orientation.w = q.w();
            pose_pub->publish(pose);
            RCLCPP_INFO_STREAM(node->get_logger(), "Published initial LiDAR pose from candidate " << result.candidate_idx
                            << ", fitness=" << result.fitness << ", overlap=" << result.overlap);
        });
    RCLCPP_INFO_STREAM(node->get_logger(), "Waiting for startup clouds on " << query_topic);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
