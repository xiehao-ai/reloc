# S-FAST_LIO
## Simplified Implementation of FAST_LIO

S-FAST_LIO is a simplified implementation of FAST_LIO (Xu, Wei, et al. "Fast-lio2: Fast direct lidar-inertial odometry."), which is modified from [FAST_LIO](https://github.com/hku-mars/FAST_LIO). This code is clean and accessible. It is a reference material for SLAM beginners.The main modifications are as follows:
* The [Sophus](https://github.com/strasdat/Sophus) is used to define the state variables, instead of the complicated [IKFOM](https://github.com/hku-mars/IKFoM)
* The gravity component is directly defined by a Vector3d, thus the complicated calculation of two-dimensional manifold can be omitted
* The code structure has been optimized, and the unnecessary codes have been deleted
* Detailed Chinese notes are added to the code
* Add relocation function in established maps
* Support for Robosense LiDAR has been added

 In addition, the following links are also my previous works. I strongly recommend reading them, since they are the interpretation and detailed equation derivation of the FAST-LIO paper:

[FAST-LIO论文解读与详细公式推导(知乎)](https://zhuanlan.zhihu.com/p/587500859)

[FAST-LIO论文解读与详细公式推导(CSDN)](https://blog.csdn.net/weixin_44923488/article/details/128103159)



<div align=center>
<img src="https://raw.githubusercontent.com/zlwang7/S-FAST_LIO/93946196081ff8e6f665a6ddbd8024f65711edab/pic/avia_1.png" width = 70% height = 70%/>
</div>

## 1. Prerequisites
### 1.1 **Ubuntu** and **ROS**
Ubuntu 22.04 and ROS 2 Humble.

### 1.2. **PCL && Eigen**
PCL >= 1.8, Eigen >= 3.3.4.

### 1.3. **livox_ros_driver2**
This workspace builds [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) for ROS 2 Humble. The driver requires Livox-SDK2 headers and the static library.

### 1.4. **Sophus**
S-FAST-LIO builds the SO(3) implementation from Sophus revision `a621ff2e`, included under `third_party/sophus`.


## 2. Build S-FAST_LIO
Follow the build and startup instructions in the [workspace README](../../README.md).

## 3. Rosbag Example
### 3.1 Livox Avia Rosbag
Here we provide some additional Avia Rosbags. They are collected by [Arafat-ninja](https://github.com/Arafat-ninja).

<div align="left">
<img src="https://raw.githubusercontent.com/zlwang7/S-FAST_LIO/93946196081ff8e6f665a6ddbd8024f65711edab/pic/avia_11.png" width = 40% height = 10% />
<img src="https://raw.githubusercontent.com/zlwang7/S-FAST_LIO/93946196081ff8e6f665a6ddbd8024f65711edab/pic/avia_2.png" width = 40% height = 10% />
<img src="https://raw.githubusercontent.com/zlwang7/S-FAST_LIO/93946196081ff8e6f665a6ddbd8024f65711edab/pic/avia_1.gif" width = 40% height = 10% />
<img src="https://raw.githubusercontent.com/zlwang7/S-FAST_LIO/93946196081ff8e6f665a6ddbd8024f65711edab/pic/avia_2.gif" width = 40% height = 10% >

Files: Can be downloaded from [google drive](https://drive.google.com/drive/folders/1EqNt6Bm_6Jf3beRf_RI3yrhiUCND09se?usp=share_link).
You can also directly use the Avia Rosbags provided by FAST_LIO [(google drive)](https://drive.google.com/drive/folders/1YL5MQVYgAM8oAWUm7e3OGXZBPKkanmY1?usp=sharing).

Run:
```
ros2 launch sfast_lio mapping_avia.launch.xml
ros2 bag play YOUR_ROS2_BAG_DIRECTORY
```

### 3.2  RS-LiDAR Rosbag
Datasets are collected by a RS-Helios LiDAR and an Xsens IMU.

<div align="left">
<img src="https://raw.githubusercontent.com/zlwang7/S-FAST_LIO/93946196081ff8e6f665a6ddbd8024f65711edab/pic/RS_indoor1.png" width=47% />
<img src="https://raw.githubusercontent.com/zlwang7/S-FAST_LIO/93946196081ff8e6f665a6ddbd8024f65711edab/pic/RS_indoor2.png" width=46% />
<img src="https://raw.githubusercontent.com/zlwang7/S-FAST_LIO/93946196081ff8e6f665a6ddbd8024f65711edab/pic/RS_indoor1.gif" width = 47% height = 10% />
<img src="https://raw.githubusercontent.com/zlwang7/S-FAST_LIO/93946196081ff8e6f665a6ddbd8024f65711edab/pic/RS_indoor2.gif" width = 47% height = 10% >

Files: Can be downloaded from [google drive](https://drive.google.com/drive/folders/1EqNt6Bm_6Jf3beRf_RI3yrhiUCND09se?usp=share_link).

Run:
```
ros2 launch sfast_lio mapping_rs.launch.xml
ros2 bag play YOUR_ROS2_BAG_DIRECTORY
```

 ## 4. Relocalization
 It can relocalization in an established map. First, establish the map and note that *pcd_save_en* is set to true in the yaml file. Then, set the initial position and quaternion in yaml for relocalization, and run:
```
ros2 launch sfast_lio mapping_rs_relocalization.launch.py
ros2 bag play YOUR_ROS2_BAG_DIRECTORY
```

## 5. Directly Run
The same as [FAST_LIO](https://github.com/hku-mars/FAST_LIO).


## 6. Performance Comparison
Here we use the dataset (The Main Building in the University of
Hong Kong) in FAST-LIO paper.
The sensor suite is handheld during the data
collection and returned to the starting position after traveling
around 140m. The average number of effective feature points is 2015. All algorithms are tested on an Intel i7 2.3 GHz processor-based computer.



Performance Comparison|Average processing time|Drift|
:--:|:--:|:--:|
FAST-LIO|7.52ms|0.035%|
S-FAST_LIO|7.07ms|0.037%|




## 7. Acknowledgements
Thanks for the authors of [FAST-LIO](https://github.com/hku-mars/FAST_LIO).

![Star History Chart](https://api.star-history.com/svg?repos=zlwang7/S-FAST_LIO&type=Date)
