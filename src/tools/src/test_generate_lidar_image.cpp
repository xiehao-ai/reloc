#include <opencv2/opencv.hpp>
#include <string>
#include <iostream>




#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/conversions.h>
#include <pcl/io/pcd_io.h>



#include "tools/generate_lidar_image.hpp"


int main(int argc, char** argv){

    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZI>());

    const std::string pcd_path = argv[1];
    const std::string out_dir = argv[2];
    const int width = std::stoi(argv[3]);
    const int height = std::stoi(argv[4]);

    if (pcl::io::loadPCDFile<pcl::PointXYZI>(
            pcd_path, *cloud) < 0)
    {
        std::cerr << "Failed to load PCD: "
                  << pcd_path << std::endl;
        return -1;
    }

    if (cloud->empty()) {
        std::cerr << "PCD is empty." << std::endl;
        return -1;
    }

    tools::Mid360LidarImage lidar_image(-7.0, 52.0);

    auto [intensity_image, index_image] =
        lidar_image.GenerateImage(*cloud, width, height);

    bool success = lidar_image.SaveIntensityImage(
        out_dir,
        intensity_image,
        index_image
    );
    // bool success = lidar_image.SaveIntensityImage(
    //     out_dir,
    //     intensity_image,
    //     index_image
    // );

    if(!success)
    {
        std::cerr << "Save PCD is failed." << std::endl;
        return -1;
    }
    std::cout << "It is ok" << std::endl;

    return 0;
}