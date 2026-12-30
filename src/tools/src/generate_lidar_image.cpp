#include "tools/generate_lidar_image.hpp"



namespace tools{

Mid360LidarImage::Mid360LidarImage(double min_elev_deg, double max_elev_deg)
        : min_elev_(min_elev_deg * M_PI / 180.0),
          max_elev_(max_elev_deg * M_PI / 180.0)
{
    if (min_elev_ >= max_elev_) {
        throw std::invalid_argument(
            "min_elev must be smaller than max_elev");
    }
}

std::pair<cv::Mat, cv::Mat> Mid360LidarImage::GenerateImage(
    const pcl::PointCloud<pcl::PointXYZI>& cloud,
    int width,
    int height)
{

    cv::Mat intensity_image(
        height, width, CV_64FC1, cv::Scalar(0));

    cv::Mat index_image(
        height, width, CV_32SC1, cv::Scalar(-1));

    cv::Mat range_image(
        height, width, CV_64FC1,
        cv::Scalar(std::numeric_limits<double>::infinity()));

    double min_elev = std::numeric_limits<double>::infinity();
    double max_elev = -std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i < cloud.size(); ++i)
    {
        const auto& p = cloud.points[i];

        if (!std::isfinite(p.x) ||
            !std::isfinite(p.y) ||
            !std::isfinite(p.z)){
            continue;
        }

        const double range = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);

        if (range < 1e-6) {
            continue;
        }

        // ROS LiDAR 坐标系：X 前、Y 左、Z 上
        const double azimuth = std::atan2(p.y, p.x);
        const double elevation = std::atan2(p.z, std::hypot(p.x, p.y));

        min_elev = std::min(min_elev, elevation);
        max_elev = std::max(max_elev, elevation);

        if (elevation < min_elev_ || elevation > max_elev_){
            continue;
        }

        // 水平：[-pi, pi] -> [0, width)
        const double u = (M_PI - azimuth) / (2.0 * M_PI) * width;

        // 垂直：高仰角在图像上方
        const double v =
            (max_elev_ - elevation) /
            (max_elev_ - min_elev_) * height;

        const int col = std::clamp(
            static_cast<int>(u), 0, width - 1);

        const int row = std::clamp(
            static_cast<int>(v), 0, height - 1);

        double& stored_range =
            range_image.at<double>(row, col);

        // 同一像素只保留最近的点
        if (range >= stored_range) {
            continue;
        }

        stored_range = range;

        intensity_image.at<double>(row, col) =
            p.intensity;

        index_image.at<int>(row, col) =
            static_cast<int>(i);
    }

    std::cout << "Elevation range: "
          << min_elev * 180.0 / M_PI
          << " ~ "
          << max_elev * 180.0 / M_PI
          << " deg" << std::endl;

    return {intensity_image, index_image};
}



bool Mid360LidarImage::SaveIntensityImage(
    const std::string& output_dir,
    const cv::Mat& intensity_image,
    const cv::Mat& index_image)
{
    if (intensity_image.empty() || index_image.empty()) {
        return false;
    }

    // 1. 保存强度图
    // 只对有效投影像素进行归一化，避免背景影响显示
    cv::Mat valid_mask = (index_image >= 0);

    // cv::Mat intensity_u8 = cv::Mat::zeros(
    //     intensity_image.size(), CV_8UC1);

    cv::Mat intensity_8u;

    cv::Mat normalized =
        (intensity_image - min_intensity_) *
        (255.0 / (max_intensity_ - min_intensity_));

    normalized.convertTo(intensity_8u, CV_8UC1);

    // 未投影像素保持黑色
    intensity_8u.setTo(0, index_image < 0);

    const std::string intensity_path =
        output_dir + "/intensity.png";

    if (!cv::imwrite(intensity_path, intensity_8u)) {
        std::cerr << "Failed to save: "
                  << intensity_path << std::endl;
        return false;
    }
    // 4. 将 CV_32SC1 索引图按字节解释为 CV_8UC4
    cv::Mat index_8uc4(
        index_image.rows,
        index_image.cols,
        CV_8UC4,
        const_cast<uchar*>(index_image.data),
        index_image.step
    );

    // 5. 无损保存索引 PNG
    const std::string index_path =
        output_dir + "/index.png";

    if (!cv::imwrite(index_path, index_8uc4)) {
        std::cerr << "Failed to save: " << index_path << std::endl;
        return false;
    }

    return true;

}


bool Mid360LidarImage::SaveRelativeIntensityImage(
    const std::string& output_dir,
    const cv::Mat& intensity_image,
    const cv::Mat& index_image)
{
    if (intensity_image.empty() || index_image.empty()) {
        return false;
    }

    CV_Assert(intensity_image.type() == CV_64FC1);
    CV_Assert(index_image.type() == CV_32SC1);
    CV_Assert(intensity_image.size() == index_image.size());

    // 1. 当前帧有效投影像素
    cv::Mat valid_mask = (index_image >= 0);

    cv::Mat intensity_8u =
        cv::Mat::zeros(intensity_image.size(), CV_8UC1);

    if (cv::countNonZero(valid_mask) > 0) {
        double min_val = 0.0;
        double max_val = 0.0;

        // 2. 只统计当前帧有效像素的强度范围
        cv::minMaxLoc(
            intensity_image,
            &min_val,
            &max_val,
            nullptr,
            nullptr,
            valid_mask
        );

        std::cout << "Current frame intensity range: "
                  << min_val << " ~ " << max_val
                  << std::endl;

        // 3. 当前帧 Min-Max 归一化
        if (max_val > min_val) {
            const double scale = 255.0 / (max_val - min_val);
            const double shift = -min_val * scale;

            intensity_image.convertTo(
                intensity_8u,
                CV_8UC1,
                scale,
                shift
            );
        } else {
            // 所有有效像素的强度相同
            intensity_8u.setTo(255, valid_mask);
        }

        // 4. 无效像素保持黑色
        intensity_8u.setTo(0, ~valid_mask);
    }

    // 5. 保存强度图
    const std::string intensity_path =
        output_dir + "/intensity.png";

    if (!cv::imwrite(intensity_path, intensity_8u)) {
        std::cerr << "Failed to save: "
                  << intensity_path << std::endl;
        return false;
    }

    // 6. 无损保存索引图
    cv::Mat index_8uc4(
        index_image.rows,
        index_image.cols,
        CV_8UC4,
        const_cast<uchar*>(index_image.data),
        index_image.step
    );

    const std::string index_path =
        output_dir + "/index.png";

    if (!cv::imwrite(index_path, index_8uc4)) {
        std::cerr << "Failed to save: "
                  << index_path << std::endl;
        return false;
    }

    return true;
}

}
