#include "tools/livox_cloud.hpp"

#include <algorithm>
#include <iostream>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

int main(int argc, char** argv)
{
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    if (args.size() < 3 || args.size() > 5) {
        std::cerr << "Usage: bag_to_pcd input_bag output.pcd [topic] [num_frames]\n";
        return 1;
    }
    try {
        const auto topic = args.size() >= 4 ? args[3] : "/livox/lidar";
        const int max_frames = args.size() >= 5 ? std::stoi(args[4]) : 20;
        if (max_frames <= 0)
            throw std::invalid_argument("num_frames must be positive");

        rosbag2_cpp::Reader reader;
        reader.open(args[1]);
        const auto topics = reader.get_all_topics_and_types();
        const auto entry = std::find_if(topics.begin(), topics.end(), [&](const auto& info) {
            return info.name == topic;
        });
        if (entry == topics.end())
            throw std::runtime_error("Topic not found: " + topic);
        const bool livox = entry->type == "livox_ros_driver2/msg/CustomMsg";
        if (!livox && entry->type != "sensor_msgs/msg/PointCloud2")
            throw std::runtime_error("Unsupported point cloud topic type: " + entry->type);

        rosbag2_storage::StorageFilter filter;
        filter.topics = {topic};
        reader.set_filter(filter);
        pcl::PointCloud<pcl::PointXYZI> merged;
        int frames = 0;
        rclcpp::Serialization<livox_ros_driver2::msg::CustomMsg> livox_decoder;
        rclcpp::Serialization<sensor_msgs::msg::PointCloud2> cloud_decoder;
        while (frames < max_frames && reader.has_next()) {
            const auto record = reader.read_next();
            rclcpp::SerializedMessage serialized(*record->serialized_data);
            if (livox) {
                livox_ros_driver2::msg::CustomMsg msg;
                livox_decoder.deserialize_message(&serialized, &msg);
                merged += tools::LivoxToCloud(msg);
            } else {
                sensor_msgs::msg::PointCloud2 msg;
                cloud_decoder.deserialize_message(&serialized, &msg);
                pcl::PointCloud<pcl::PointXYZI> cloud;
                pcl::fromROSMsg(msg, cloud);
                merged += cloud;
            }
            ++frames;
        }
        if (merged.empty())
            throw std::runtime_error("No points found on " + topic);
        if (pcl::io::savePCDFileBinary(args[2], merged) != 0)
            throw std::runtime_error("Failed to save PCD: " + args[2]);
        std::cout << "Frames merged: " << frames << "\nTotal points: " << merged.size()
                  << "\nSaved to: " << args[2] << '\n';
    } catch (const std::exception& e) {
        std::cerr << "Bag extraction failed: " << e.what() << '\n';
        return 1;
    }
    return 0;
}
