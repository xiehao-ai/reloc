# 全局重定位

使用激光雷达进行全局重定位

main分支目前使用了scan context描述子进行匹配，use_intensity分支尝试使用强度信息，生成强度图像进行后续匹配，尚在开发中

## ROS 2 Humble 编译运行

在 Ubuntu 22.04 的 ROS 2 Humble 环境中使用 `colcon` 编译。工作区使用系统的 Eigen、PCL、OpenCV、yaml-cpp 和 spdlog。Livox ROS2 驱动依赖 Livox-SDK2 的共享库和头文件，Quatro 依赖已安装的 TEASER++。

首次检出时，在工作区根目录初始化 `small_gicp` 子模块：

```bash
git submodule update --init -- src/small_gicp
```

```bash
source /opt/ros/humble/setup.bash
bash build_release.sh
source install/setup.bash
```

编译脚本会跳过旧的 `livox_ros_driver` 包，并把 Humble 的构建产物放在 `build/ros2`。

### 离线建库

采样点的雷达高度默认为当地地面上方 0.5 米，预处理脚本可用 `--lidar-height 0.5` 指定。更改高度后需要重新生成采样点和描述子。预处理脚本和默认离线配置 `offline_config.yaml` 使用工作空间下的 `offline_build_h050/`，每个位置采样 6 个朝向。已有采样点时可直接运行离线建库命令。使用该库进行在线重定位时，可指定 `online_yaw6_h050.yaml`。

输入地图使用二进制 PCD。`--has-intensity true` 保留 `intensity`，默认只保存 XYZ。重复预处理时用 `--output-root` 指定新的输出目录，并在离线配置中填写对应的索引和采样点路径。

```bash
ros2 run reloc build_offline_database.py \
  --map-pcd /home/xiehao/data/60suo/cloud_03.pcd
ros2 launch reloc test_offline.launch.xml
```

`offline_config.yaml` 的 `offline_sampler.yaw_samples` 控制每个采样点的朝向数。配置值 4 对应绕地图 Z 轴的 0°、90°、180°、270°。设为 1 或省略该项可恢复单朝向。每个方向独立投射射线，通过点数检查后保存独立的描述子和位姿。在线检索按位置保留排名最高的方向，再取前 `top_k` 个位置。

改变朝向数后只需重新运行 `test_offline.launch.xml`，已有地图分块和采样点可以复用。要保留旧库，先将离线配置中的 `database_path` 指向新目录，建库完成后将在线配置中的 `database_path` 指向同一目录。新旧库的关键帧编号可能不同，比较时请按 `keyframe_poses.txt` 中的坐标对应。

### 在线重定位和定位

在线重定位先用原始 LiDAR 扫描做 Panorama 检索，由 Scan Context 估计候选初始航向。Panorama 没有候选通过配准验收时，同一批点云自动改用 Scan Context 检索。每种方法按 `scancontext.top_k` 验证候选，同一采样位置的多个朝向只占一个名额。

建库完成后运行下列命令生成或更新索引。已有数据库可以直接补建索引。

```bash
ros2 run reloc build_panorama_index "$PWD/offline_build_h050/database_yaw6"
ros2 launch reloc sfast_lio_startup.launch.py \
  reloc_config:="$PWD/src/reloc/config/online_yaw6_h050.yaml" startup_frames:=10
```

Panorama 索引缺失或无效时直接走 Scan Context。Scan Context 检索使用的查询点云由 `online_loc.use_raw_query_cloud` 控制，`online_yaw6_h050.yaml` 默认使用原始 LiDAR 扫描。

```bash
ros2 launch reloc test_online.launch.xml
ros2 launch reloc sfast_lio_startup.launch.py rviz:=true
```

联合启动使用 `startup_frames` 控制重定位一批的帧数，`startup_max_fitness` 控制启动验收。每次只发送一批点云，收到失败结果后才采集下一批，成功后进入连续定位。地图 PCD、离线数据库和 S-FAST-LIO 先验地图须使用同一地图坐标系。定位接收 LiDAR 和 IMU 话题后，传感器在启动阶段保持静止，直到输出 `IMU Initial Done`。无显示环境使用 `rviz:=false`。

联合启动默认在 `results/<本次运行目录>/` 保存轨迹和匹配记录。`online_config.yaml` 中 `save_scan_pcd: true` 时，重定位节点按实际处理顺序创建 `attempt_001/`、`attempt_002/` 等目录，依次对应 `matches.csv` 去掉表头后的各行。失败的请求也会保留已生成的中间文件。设置 `save_poses:=false` 时没有本次运行目录，点云沿用 `database_path/res/`，同名文件会覆盖。

联合启动还会订阅 `/rtk/fix`（`sensor_msgs/msg/NavSatFix`），将消息时间戳、经纬度、椭球高和定位状态写入同一目录的 `rtk_wgs84.txt`。有效位置同时写入 `rtk_enu_xyz.txt`，以首个有效定位点为原点，三列依次为东、北、天，单位为米，可直接导入 CloudCompare。RTK 话题可用 `rtk_topic:=/your/fix` 指定。

### ROS 2 bag

ROS2 回放使用包含 `metadata.yaml` 的 bag 目录。现有 ROS1 `.bag` 需先转换。下面两个工具都直接读取 rosbag2，`bag_to_pcd` 接受 Livox CustomMsg 和 PointCloud2。

```bash
ros2 bag play /path/to/rosbag2
ros2 run tools bag_to_pcd /path/to/rosbag2 query.pcd /livox/lidar 20
ros2 run tools convert_livox_bag /path/to/rosbag2 /path/to/converted_rosbag2
```

## 结果
在之前的初版算法上进⾏了优化更新，加入地图切块，地面点提取和采样点生成，并在园区地图（A区+B区）进⾏测试，在采集的四个点位上均能定位到地图位置，但其中有⼀个点位的点云配准效果稍差，后续继续采集数据测试。

下图中蓝⾊点云为全局地图切块，⽩⾊点云为在线扫描点云进⾏全局重定位配准后的结果。

![alt text](doc/image.png)

![alt text](doc/image-1.png)
