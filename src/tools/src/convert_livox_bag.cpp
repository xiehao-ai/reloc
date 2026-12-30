#include "tools/livox_cloud.hpp"

#include <algorithm>
#include <filesystem>
#include <iostream>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

int main(int argc, char** argv)
{
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    if (args.size() < 3 || args.size() > 5) {
        std::cerr << "Usage: convert_livox_bag input_bag output_bag [input_topic] [output_topic]\n";
        return 1;
    }
    try {
        const std::string input_topic = args.size() >= 4 ? args[3] : "/livox/lidar";
        const std::string output_topic = args.size() >= 5 ? args[4] : "/livox/points";
        if (std::filesystem::exists(args[2]))
            throw std::runtime_error("Output bag already exists: " + args[2]);

        rosbag2_cpp::Reader reader;
        reader.open(args[1]);
        const auto topics = reader.get_all_topics_and_types();
        const auto entry = std::find_if(topics.begin(), topics.end(), [&](const auto& info) {
            return info.name == input_topic && info.type == "livox_ros_driver2/msg/CustomMsg";
        });
        if (entry == topics.end())
            throw std::runtime_error("Missing Livox CustomMsg topic: " + input_topic);
        rosbag2_storage::StorageFilter filter;
        filter.topics = {input_topic};
        reader.set_filter(filter);
        if (!reader.has_next())
            throw std::runtime_error("No LiDAR scans in input bag");

        rosbag2_cpp::Writer writer;
        writer.open(args[2]);
        rclcpp::Serialization<livox_ros_driver2::msg::CustomMsg> decoder;
        std::size_t frames = 0;
        while (reader.has_next()) {
            const auto record = reader.read_next();
            rclcpp::SerializedMessage serialized(*record->serialized_data);
            livox_ros_driver2::msg::CustomMsg msg;
            decoder.deserialize_message(&serialized, &msg);
            sensor_msgs::msg::PointCloud2 converted;
            pcl::toROSMsg(tools::LivoxToCloud(msg), converted);
            converted.header = msg.header;
            writer.write(converted, output_topic, rclcpp::Time(record->time_stamp));
            ++frames;
        }
        writer.close();
        std::cout << "Converted " << frames << " scans\n";
    } catch (const std::exception& e) {
        std::cerr << "Bag conversion failed: " << e.what() << '\n';
        return 1;
    }
    return 0;
}
