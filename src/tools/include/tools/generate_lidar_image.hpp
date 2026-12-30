# pragma once

#include <iostream>
#include <string>
#include <vector>
#include <memory>
#include <stdexcept>
#include <cmath>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace tools{

class Mid360LidarImage{
public:
    Mid360LidarImage() = default;
    Mid360LidarImage(double min_elev_deg, double max_elev_deg);
    
    std::pair<cv::Mat, cv::Mat> GenerateImage(const pcl::PointCloud<pcl::PointXYZI>& cloud, int width=1920, int height=960);
    bool SaveIntensityImage(   // 0-255
        const std::string& output_dir,
        const cv::Mat& intensity_image,
        const cv::Mat& index_image);
    bool SaveRelativeIntensityImage(    // min-max
        const std::string& output_dir,
        const cv::Mat& intensity_image,
        const cv::Mat& index_image);

private:
    // MID360 垂直视场近似范围
    double min_elev_ = -7.0 * M_PI / 180.0;
    double max_elev_ = 52.0 * M_PI / 180.0;


    double min_intensity_ = 0.0;
    double max_intensity_ = 255.0;

};

}
