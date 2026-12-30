
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <array>
#include <cstdint>
#include <limits>
#include <cmath>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>

bool ConvertPcdToBinaryXYZI(
    const std::string& input_path,
    const std::string& output_path)
{
    if (input_path == output_path) {
        std::cerr << "Input and output paths must differ\n";
        return false;
    }

    std::ifstream fin(input_path);
    if (!fin.is_open()) {
        std::cerr << "Failed to open: " << input_path << '\n';
        return false;
    }

    std::string line;
    std::vector<std::string> fields;
    std::uint64_t point_count = 0;
    bool has_points = false;
    bool found_data = false;

    // 1. 解析原始 PCD 头部
    while (std::getline(fin, line)) {
        std::istringstream iss(line);
        std::string key;
        iss >> key;

        if (key == "FIELDS") {
            std::string name;
            while (iss >> name) {
                fields.push_back(name);
            }
        }
        else if (key == "POINTS") {
            if (!(iss >> point_count)) {
                return false;
            }
            has_points = true;
        }
        else if (key == "DATA") {
            std::string format;
            iss >> format;
            if (format != "ascii") {
                std::cerr << "Only ASCII PCD is supported\n";
                return false;
            }
            found_data = true;
            break;
        }
    }

    if (!found_data || !has_points || fields.empty()) {
        std::cerr << "Invalid PCD header\n";
        return false;
    }

    // 2. 找到所需字段的列索引
    auto find_field = [&](const std::string& name) -> int {
        for (std::size_t i = 0; i < fields.size(); ++i) {
            if (fields[i] == name) {
                return static_cast<int>(i);
            }
        }
        return -1;
    };

    const int ix = find_field("X");
    const int iy = find_field("Y");
    const int iz = find_field("Z");
    const int ii = find_field("Intensity");

    if (ix < 0 || iy < 0 || iz < 0 || ii < 0) {
        std::cerr << "Required fields not found\n";
        return false;
    }

    // 3. 输出紧凑二进制 PCD
    std::ofstream fout(
        output_path,
        std::ios::binary | std::ios::trunc);

    if (!fout.is_open()) {
        std::cerr << "Failed to create: " << output_path << '\n';
        return false;
    }

    fout << "# .PCD v0.7 - Point Cloud Data file format\n"
         << "VERSION 0.7\n"
         << "FIELDS x y z intensity\n"
         << "SIZE 4 4 4 4\n"
         << "TYPE F F F F\n"
         << "COUNT 1 1 1 1\n"
         << "WIDTH " << point_count << "\n"
         << "HEIGHT 1\n"
         << "VIEWPOINT 0 0 0 1 0 0 0\n"
         << "POINTS " << point_count << "\n"
         << "DATA binary\n";

    std::uint64_t written = 0;

    // 4. 逐行读取，不加载整个点云
    while (std::getline(fin, line)) {
        if (line.empty()) {
            continue;
        }

        std::istringstream iss(line);
        std::vector<double> values;
        double value;

        while (iss >> value) {
            values.push_back(value);
        }

        if (values.size() != fields.size()) {
            std::cerr << "Invalid point at index "
                      << written << '\n';
            return false;
        }

        const std::array<int, 4> indices = {
            ix, iy, iz, ii
        };

        float xyzi[4];

        for (int k = 0; k < 4; ++k) {
            const double v = values[indices[k]];

            if (!std::isfinite(v) ||
                std::abs(v) >
                    std::numeric_limits<float>::max()) {
                std::cerr << "Invalid value at point "
                          << written << '\n';
                return false;
            }

            xyzi[k] = static_cast<float>(v);
        }

        // 只写入 16 字节：x y z intensity
        fout.write(
            reinterpret_cast<const char*>(xyzi),
            sizeof(xyzi));

        if (!fout) {
            std::cerr << "Write failed\n";
            return false;
        }

        ++written;

        if (written % 1000000 == 0) {
            std::cout << "Converted "
                      << written << " / "
                      << point_count << " points\n";
        }
    }

    if (written != point_count) {
        std::cerr << "Point count mismatch: expected "
                  << point_count << ", got "
                  << written << '\n';
        return false;
    }

    fout.close();

    if (!fout) {
        std::cerr << "Failed to finalize output\n";
        return false;
    }

    std::cout << "Conversion completed: "
              << written << " points\n";
    std::cout << "Output: " << output_path << '\n';

    return true;
}



int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
  rclcpp::Node nh("pcd_ascii_to_binary");

    std::string input_path;
    std::string output_path;

    input_path = nh.declare_parameter<std::string>("input_path", "");

    output_path = nh.declare_parameter<std::string>("output_path", "");

    if (input_path.empty() || output_path.empty())
    {
        RCLCPP_ERROR(rclcpp::get_logger("pcd_ascii_to_binary"), "Input or output PCD path is empty");
        return 1;
    }

    RCLCPP_INFO_STREAM(rclcpp::get_logger("pcd_ascii_to_binary"), "Input PCD: " << input_path);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("pcd_ascii_to_binary"), "Output PCD: " << output_path);

    const bool success = ConvertPcdToBinaryXYZI(
        input_path,
        output_path);

    if (!success)
    {
        RCLCPP_ERROR(rclcpp::get_logger("pcd_ascii_to_binary"), "PCD conversion failed");
        return 1;
    }

    RCLCPP_INFO(rclcpp::get_logger("pcd_ascii_to_binary"), "PCD conversion completed successfully");

    return 0;
}