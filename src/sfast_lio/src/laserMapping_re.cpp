#include <fstream>
#include <iomanip>
#include <omp.h>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <optional>
#include <math.h>
#include <thread>
#include <fstream>
#include <unistd.h>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Core>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/header.hpp>
#include <pcl/common/io.h>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include "preprocess.h"
#include <ikd-Tree/ikd_Tree.h>

#include "IMU_Processing.hpp"

#define INIT_TIME (0.1)
#define LASER_POINT_COV (0.001)
#define PUBFRAME_PERIOD (20)

/*** Time Log Variables ***/
int add_point_size = 0, kdtree_delete_counter = 0;
bool pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;
/**************************/

float res_last[100000] = {0.0};
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;
double time_diff_lidar_to_imu = 0.0;

mutex mtx_buffer;
condition_variable sig_buffer;

string root_dir = ROOT_DIR;
string map_file_path, lid_topic, imu_topic;

double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int scan_count = 0, publish_count = 0;
int feats_down_size = 0, NUM_MAX_ITERATIONS = 0, pcd_index = 0;

bool lidar_pushed, flg_first_scan = true, flg_EKF_inited;
bool scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;

vector<BoxPointType> cub_needrm;
vector<PointVector> Nearest_Points;
vector<double> extrinT(3, 0.0);
vector<double> extrinR(9, 0.0);
vector<double> init_pos(3, 0.0);
vector<double> init_rot{0, 0, 0, 1};
deque<double> time_buffer;
deque<PointCloudXYZI::Ptr> lidar_buffer;
deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buffer;

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());  //畸变纠正后降采样的单帧点云，lidar系
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI()); //畸变纠正后降采样的单帧点云，W系
PointCloudXYZI::Ptr cloud(new PointCloudXYZI());   // 加载的地图点云

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

KD_TREE<PointType> ikdtree;

V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);

/*** EKF inputs and output ***/
MeasureGroup Measures;

esekfom::esekf kf;

state_ikfom state_point;
Eigen::Vector3d pos_lid; //估计的W系下的位置

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::PoseStamped msg_body_pose;

shared_ptr<Preprocess> p_pre(new Preprocess());

void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
    mtx_buffer.lock();
    scan_count++;
    double preprocess_start_time = omp_get_wtime();
    if (rclcpp::Time(msg->header.stamp).seconds() < last_timestamp_lidar)
    {
        RCLCPP_ERROR(rclcpp::get_logger("sfast_lio"), "lidar loop back, clear buffer");
        lidar_buffer.clear();
        time_buffer.clear();
        lidar_pushed = false;
    }

    PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(rclcpp::Time(msg->header.stamp).seconds());
    last_timestamp_lidar = rclcpp::Time(msg->header.stamp).seconds();
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double timediff_lidar_wrt_imu = 0.0;
bool timediff_set_flg = false;
void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg)
{
    mtx_buffer.lock();
    double preprocess_start_time = omp_get_wtime();
    scan_count++;
    if (rclcpp::Time(msg->header.stamp).seconds() < last_timestamp_lidar)
    {
        RCLCPP_ERROR(rclcpp::get_logger("sfast_lio"), "lidar loop back, clear buffer");
        lidar_buffer.clear();
        time_buffer.clear();
        lidar_pushed = false;
    }
    last_timestamp_lidar = rclcpp::Time(msg->header.stamp).seconds();

    if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty())
    {
        printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n", last_timestamp_imu, last_timestamp_lidar);
    }

    if (time_sync_en && !timediff_set_flg && abs(last_timestamp_lidar - last_timestamp_imu) > 1 && !imu_buffer.empty())
    {
        timediff_set_flg = true;
        timediff_lidar_wrt_imu = last_timestamp_lidar + 0.1 - last_timestamp_imu;
        printf("Self sync IMU and LiDAR, time diff is %.10lf \n", timediff_lidar_wrt_imu);
    }

    PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(last_timestamp_lidar);

    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

void imu_cbk(const sensor_msgs::msg::Imu::ConstSharedPtr &msg_in)
{
    publish_count++;
    // cout<<"IMU got at: "<<rclcpp::Time(msg_in->header.stamp).seconds()<<endl;
    sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));

    const double header_offset = time_sync_en && std::abs(timediff_lidar_wrt_imu) > 0.1
        ? timediff_lidar_wrt_imu : 0.0;
    msg->header.stamp = stamp_from_seconds(
        rclcpp::Time(msg_in->header.stamp).seconds() + header_offset - time_diff_lidar_to_imu);

    double timestamp = rclcpp::Time(msg->header.stamp).seconds();

    mtx_buffer.lock();

    if (timestamp < last_timestamp_imu)
    {
        RCLCPP_WARN(rclcpp::get_logger("sfast_lio"), "imu loop back, clear buffer");
        imu_buffer.clear();
    }

    last_timestamp_imu = timestamp;

    imu_buffer.push_back(msg);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double lidar_mean_scantime = 0.0;
int scan_num = 0;
//把当前要处理的LIDAR和IMU数据打包到meas
bool sync_packages(MeasureGroup &meas)
{
    if (lidar_buffer.empty() || imu_buffer.empty())
    {
        return false;
    }

    /*** push a lidar scan ***/
    if (!lidar_pushed)
    {
        meas.lidar = lidar_buffer.front();
        meas.lidar_beg_time = time_buffer.front();
        if (meas.lidar->points.size() <= 5) // time too little
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
            RCLCPP_WARN(rclcpp::get_logger("sfast_lio"), "Too few input point cloud!\n");
        }
        else if (meas.lidar->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime)
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
        }
        else
        {
            scan_num++;
            lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000);
            lidar_mean_scantime += (meas.lidar->points.back().curvature / double(1000) - lidar_mean_scantime) / scan_num;
        }

        meas.lidar_end_time = lidar_end_time;

        lidar_pushed = true;
    }

    if (last_timestamp_imu < lidar_end_time)
    {
        return false;
    }

    /*** push imu data, and pop from imu buffer ***/
    double imu_time = rclcpp::Time(imu_buffer.front()->header.stamp).seconds();
    meas.imu.clear();
    while ((!imu_buffer.empty()) && (imu_time < lidar_end_time))
    {
        imu_time = rclcpp::Time(imu_buffer.front()->header.stamp).seconds();
        if (imu_time > lidar_end_time)
            break;
        meas.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
    }

    lidar_buffer.pop_front();
    time_buffer.pop_front();
    lidar_pushed = false;
    return true;
}

void pointBodyToWorld(PointType const *const pi, PointType *const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot.matrix() * (state_point.offset_R_L_I.matrix() * p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template <typename T>
void pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot.matrix() * (state_point.offset_R_L_I.matrix() * p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

BoxPointType LocalMap_Points;      // ikd-tree地图立方体的2个角点
bool Localmap_Initialized = false; // 局部地图是否初始化
void lasermap_fov_segment()
{
    cub_needrm.clear(); // 清空需要移除的区域
    kdtree_delete_counter = 0;

    V3D pos_LiD = pos_lid; // W系下位置
    //初始化局部地图范围，以pos_LiD为中心,长宽高均为cube_len
    if (!Localmap_Initialized)
    {
        for (int i = 0; i < 3; i++)
        {
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }

    //各个方向上pos_LiD与局部地图边界的距离
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++)
    {
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        // 与某个方向上的边界距离（1.5*300m）太小，标记需要移除need_move(FAST-LIO2论文Fig.3)
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE)
            need_move = true;
    }
    if (!need_move)
        return; //如果不需要，直接返回，不更改局部地图

    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    //需要移动的距离
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD - 1)));
    for (int i = 0; i < 3; i++)
    {
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE)
        {
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
        else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE)
        {
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);

    if (cub_needrm.size() > 0)
        kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm); //删除指定范围内的点
}

void RGBpointBodyLidarToIMU(PointType const *const pi, PointType *const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I.matrix() * p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

//根据最新估计位姿  增量添加点云到map
bool load_localization_map(const std::string& path, PointCloudXYZI& map)
{
    pcl::PCLPointCloud2 data;
    if (pcl::io::loadPCDFile(path, data) < 0)
    {
        RCLCPP_ERROR_STREAM(rclcpp::get_logger("sfast_lio"), "Failed to load localization map " << path);
        return false;
    }
    if (pcl::getFieldIndex(data, "intensity") >= 0)
    {
        pcl::fromPCLPointCloud2(data, map);
    }
    else
    {
        pcl::PointCloud<pcl::PointXYZ> xyz;
        pcl::fromPCLPointCloud2(data, xyz);
        pcl::copyPointCloud(xyz, map);
    }
    if (map.size() < 5)
    {
        RCLCPP_ERROR_STREAM(rclcpp::get_logger("sfast_lio"), "Too few points in localization map " << path);
        return false;
    }
    return true;
}

bool init_ikdtree(const std::string& path)
{
    if (!load_localization_map(path, *cloud))
        return false;
    ikdtree.set_downsample_param(filter_size_map_min);
    ikdtree.Build(cloud->points);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("sfast_lio"), "Loaded localization map " << path << ", ikdtree size " << ikdtree.size());
    return true;
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI(500000, 1));
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pubLaserCloudFull_)
{
    if (scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld(
            new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            pointBodyToWorld(&laserCloudFullRes->points[i],
                             &laserCloudWorld->points[i]);
        }

        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        laserCloudmsg.header.stamp = stamp_from_seconds(lidar_end_time);
        laserCloudmsg.header.frame_id = "camera_init";
        pubLaserCloudFull_->publish(laserCloudmsg);
        publish_count -= PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    if (pcd_save_en)
    {
        int size = feats_undistort->points.size();
        PointCloudXYZI::Ptr laserCloudWorld(
            new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            pointBodyToWorld(&feats_undistort->points[i],
                             &laserCloudWorld->points[i]);
        }

        static int scan_wait_num = 0;
        scan_wait_num++;

        if (scan_wait_num % 4 == 0)
            *pcl_wait_save += *laserCloudWorld;
    }
}

void publish_frame_body(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&feats_undistort->points[i],
                               &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = stamp_from_seconds(lidar_end_time);
    laserCloudmsg.header.frame_id = "body";
    pubLaserCloudFull_body->publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
}

void publish_map(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pubLaserCloudMap)
{
    sensor_msgs::msg::PointCloud2 laserCloudMap;
    pcl::toROSMsg(*featsFromMap, laserCloudMap);
    laserCloudMap.header.stamp = stamp_from_seconds(lidar_end_time);
    laserCloudMap.header.frame_id = "camera_init";
    pubLaserCloudMap->publish(laserCloudMap);
}

template <typename T>
void set_posestamp(T &out)
{
    out.pose.position.x = state_point.pos(0);
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);

    auto q_ = Eigen::Quaterniond(state_point.rot.matrix());
    out.pose.orientation.x = q_.coeffs()[0];
    out.pose.orientation.y = q_.coeffs()[1];
    out.pose.orientation.z = q_.coeffs()[2];
    out.pose.orientation.w = q_.coeffs()[3];
}

void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr& pubOdomAftMapped,
                      tf2_ros::TransformBroadcaster& broadcaster)
{
    odomAftMapped.header.frame_id = "camera_init";
    odomAftMapped.child_frame_id = "body";
    odomAftMapped.header.stamp = stamp_from_seconds(lidar_end_time);
    set_posestamp(odomAftMapped.pose);

    auto P = kf.get_P();
    for (int i = 0; i < 6; i++)
    {
        int k = i < 3 ? i + 3 : i - 3;
        odomAftMapped.pose.covariance[i * 6 + 0] = P(k, 3);
        odomAftMapped.pose.covariance[i * 6 + 1] = P(k, 4);
        odomAftMapped.pose.covariance[i * 6 + 2] = P(k, 5);
        odomAftMapped.pose.covariance[i * 6 + 3] = P(k, 0);
        odomAftMapped.pose.covariance[i * 6 + 4] = P(k, 1);
        odomAftMapped.pose.covariance[i * 6 + 5] = P(k, 2);
    }

    pubOdomAftMapped->publish(odomAftMapped);
    geometry_msgs::msg::TransformStamped tf;
    tf.header = odomAftMapped.header;
    tf.child_frame_id = odomAftMapped.child_frame_id;
    const auto& pose = odomAftMapped.pose.pose;
    tf.transform.translation.x = pose.position.x;
    tf.transform.translation.y = pose.position.y;
    tf.transform.translation.z = pose.position.z;
    tf.transform.rotation = pose.orientation;
    broadcaster.sendTransform(tf);
}

void publish_path(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr& pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = stamp_from_seconds(lidar_end_time);
    msg_body_pose.header.frame_id = "camera_init";

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0)
    {
        path.poses.push_back(msg_body_pose);
        pubPath->publish(path);
    }
}

bool wait_for_startup_pose(rclcpp::Node& nh, rclcpp::Executor& executor,
                           Eigen::Vector3d& position, Eigen::Quaterniond& orientation,
                           std::ofstream& startup)
{
    int frames_per_query = 20;
    frames_per_query = nh.declare_parameter<int>("startup_frames", frames_per_query);
    const auto query_topic = nh.declare_parameter<std::string>("startup_query_topic", "/relocalization/startup_cloud");
    const auto pose_topic = nh.declare_parameter<std::string>("startup_pose_topic", "/relocalization/startup_pose");
    const auto failure_topic = nh.declare_parameter<std::string>("startup_failure_topic", "/relocalization/startup_failure");
    if (frames_per_query <= 0)
    {
        RCLCPP_ERROR(rclcpp::get_logger("sfast_lio"), "startup_frames must be positive");
        return false;
    }

    const auto query_pub = nh.create_publisher<sensor_msgs::msg::PointCloud2>(query_topic, 1);
    PointCloudXYZI accumulated;
    std::optional<rclcpp::Time> pending_request;
    std::optional<rclcpp::Time> last_stamp;
    bool request_invalidated = false;
    int frames = 0;
    bool initialized = false;

    const auto pose_sub = nh.create_subscription<geometry_msgs::msg::PoseStamped>(
        pose_topic, 1, [&](const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose) {
            if (!pending_request || *pending_request != rclcpp::Time(pose->header.stamp))
                return;
            pending_request.reset();
            if (request_invalidated || pose->header.frame_id != "camera_init")
                return;
            const auto& p = pose->pose.position;
            const auto& q = pose->pose.orientation;
            const Eigen::Vector3d p_map_lidar(p.x, p.y, p.z);
            const Eigen::Quaterniond q_map_lidar(q.w, q.x, q.y, q.z);
            if (!p_map_lidar.allFinite() || !q_map_lidar.coeffs().allFinite() ||
                std::abs(q_map_lidar.squaredNorm() - 1.0) > 1e-3)
                return;

            // T_map_imu = T_map_lidar * inverse(T_imu_lidar).
            const Eigen::Matrix3d R_map_imu =
                q_map_lidar.normalized().toRotationMatrix() * Lidar_R_wrt_IMU.transpose();
            position = p_map_lidar - R_map_imu * Lidar_T_wrt_IMU;
            orientation = Eigen::Quaterniond(R_map_imu).normalized();
            if (startup.is_open())
            {
                startup << std::setprecision(17)
                        << rclcpp::Time(pose->header.stamp).nanoseconds() << ",lidar,"
                        << p.x << ',' << p.y << ',' << p.z << ','
                        << q.x << ',' << q.y << ',' << q.z << ',' << q.w << '\n'
                        << rclcpp::Time(pose->header.stamp).nanoseconds() << ",imu,"
                        << position.x() << ',' << position.y() << ',' << position.z() << ','
                        << orientation.x() << ',' << orientation.y() << ',' << orientation.z()
                        << ',' << orientation.w() << std::endl;
                if (!startup)
                    RCLCPP_ERROR(nh.get_logger(), "Failed to write startup.csv");
            }
            initialized = true;
        });
    const auto failure_sub = nh.create_subscription<std_msgs::msg::Header>(
        failure_topic, 1, [&](const std_msgs::msg::Header::ConstSharedPtr& failure) {
            if (pending_request && *pending_request == rclcpp::Time(failure->stamp))
            {
                pending_request.reset();
                RCLCPP_INFO(nh.get_logger(), "Startup relocalization failed, collecting the next batch");
            }
        });

    auto can_collect = [&](const std_msgs::msg::Header& header) {
        const rclcpp::Time stamp(header.stamp);
        if (initialized || stamp.nanoseconds() == 0)
            return false;
        if (last_stamp && stamp <= *last_stamp)
        {
            frames = 0;
            accumulated.clear();
            // A pose from before a bag rewind is stale, but its request still has to finish.
            request_invalidated = pending_request.has_value();
        }
        last_stamp = stamp;
        return !pending_request && query_pub->get_subscription_count() > 0 &&
               pose_sub->get_publisher_count() > 0 && failure_sub->get_publisher_count() > 0;
    };
    auto append = [&](const std_msgs::msg::Header& header, const PointCloudXYZI& scan) {
        if (scan.empty())
            return;
        accumulated += scan;
        if (++frames < frames_per_query)
            return;

        sensor_msgs::msg::PointCloud2 query;
        pcl::toROSMsg(accumulated, query);
        query.header = header;
        pending_request.emplace(header.stamp);
        request_invalidated = false;
        query_pub->publish(query);
        RCLCPP_INFO_STREAM(nh.get_logger(), "Sent " << frames << " startup scans, " << accumulated.size()
                           << " points, timestamp_ns=" << pending_request->nanoseconds());
        frames = 0;
        accumulated.clear();
    };

    rclcpp::SubscriptionBase::SharedPtr lidar_sub;
    if (p_pre->lidar_type == AVIA)
    {
        lidar_sub = nh.create_subscription<livox_ros_driver2::msg::CustomMsg>(
            lid_topic, rclcpp::SensorDataQoS().keep_last(20), [&](const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& msg) {
                if (!can_collect(msg->header))
                    return;
                PointCloudXYZI scan;
                scan.reserve(msg->points.size());
                for (const auto& p : msg->points)
                {
                    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                        (p.x == 0 && p.y == 0 && p.z == 0))
                        continue;
                    pcl::PointXYZINormal point{};
                    point.x = p.x;
                    point.y = p.y;
                    point.z = p.z;
                    point.intensity = p.reflectivity;
                    scan.push_back(point);
                }
                append(msg->header, scan);
            });
    }
    else
    {
        lidar_sub = nh.create_subscription<sensor_msgs::msg::PointCloud2>(
            lid_topic, rclcpp::SensorDataQoS().keep_last(20), [&](const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
                if (!can_collect(msg->header))
                    return;
                PointCloudXYZI::Ptr scan(new PointCloudXYZI);
                p_pre->process(msg, scan);
                append(msg->header, *scan);
            });
    }
    RCLCPP_INFO_STREAM(rclcpp::get_logger("sfast_lio"), "Waiting for global initial pose on " << pose_topic << ". Keep the sensor stationary.");
    rclcpp::WallRate wait_rate(100);
    while (rclcpp::ok() && !initialized)
    {
        executor.spin_some();
        wait_rate.sleep();
    }
    return initialized;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<rclcpp::Node>("laser_mapping");
    auto& nh = *node;
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    tf2_ros::TransformBroadcaster broadcaster(nh);
    bool use_global_relocalization = false;
    std::string localization_map;
    use_global_relocalization = nh.declare_parameter<bool>("use_global_relocalization", false);
    localization_map = nh.declare_parameter<std::string>("map_pcd", "");
    const std::string map_display_path = localization_map.empty()
        ? std::string(ROOT_DIR) + "PCD/GlobalMap.pcd"
        : localization_map;
    const std::string map_tracking_path = localization_map.empty()
        ? std::string(ROOT_DIR) + "PCD/GlobalMap_ikdtree.pcd"
        : localization_map;

    path_en = nh.declare_parameter<bool>("publish.path_en", true);
    scan_pub_en = nh.declare_parameter<bool>("publish.scan_publish_en", true);            // 是否发布当前正在扫描的点云的topic
    dense_pub_en = nh.declare_parameter<bool>("publish.dense_publish_en", true);          // 是否发布经过运动畸变校正注册到IMU坐标系的点云的topic
    scan_body_pub_en = nh.declare_parameter<bool>("publish.scan_bodyframe_pub_en", true); // 是否发布经过运动畸变校正注册到IMU坐标系的点云的topic，需要该变量和上一个变量同时为true才发布
    NUM_MAX_ITERATIONS = nh.declare_parameter<int>("max_iteration", 4);                   // 卡尔曼滤波的最大迭代次数
    map_file_path = nh.declare_parameter<string>("map_file_path", "");                    // 地图保存路径
    lid_topic = nh.declare_parameter<string>("common.lid_topic", "/livox/lidar");         // 雷达点云topic名称
    imu_topic = nh.declare_parameter<string>("common.imu_topic", "/livox/imu");           // IMU的topic名称
    time_sync_en = nh.declare_parameter<bool>("common.time_sync_en", false);              // 是否需要时间同步，只有当外部未进行时间同步时设为true
    time_diff_lidar_to_imu = nh.declare_parameter<double>("common.time_offset_lidar_to_imu", 0.0);
    filter_size_corner_min = nh.declare_parameter<double>("filter_size_corner", 0.5); // VoxelGrid降采样时的体素大小
    filter_size_surf_min = nh.declare_parameter<double>("filter_size_surf", 0.5);
    filter_size_map_min = nh.declare_parameter<double>("filter_size_map", 0.5);
    cube_len = nh.declare_parameter<double>("cube_side_length", 200);    // 地图的局部区域的长度（FastLio2论文中有解释）
    DET_RANGE = nh.declare_parameter<double>("mapping.det_range", 300.); // 激光雷达的最大探测范围
    fov_deg = nh.declare_parameter<double>("mapping.fov_degree", 180);
    gyr_cov = nh.declare_parameter<double>("mapping.gyr_cov", 0.1);               // IMU陀螺仪的协方差
    acc_cov = nh.declare_parameter<double>("mapping.acc_cov", 0.1);               // IMU加速度计的协方差
    b_gyr_cov = nh.declare_parameter<double>("mapping.b_gyr_cov", 0.0001);        // IMU陀螺仪偏置的协方差
    b_acc_cov = nh.declare_parameter<double>("mapping.b_acc_cov", 0.0001);        // IMU加速度计偏置的协方差
    p_pre->blind = nh.declare_parameter<double>("preprocess.blind", 0.01);        // 最小距离阈值，即过滤掉0～blind范围内的点云
    p_pre->lidar_type = nh.declare_parameter<int>("preprocess.lidar_type", AVIA); // 激光雷达的类型
    p_pre->N_SCANS = nh.declare_parameter<int>("preprocess.scan_line", 16);       // 激光雷达扫描的线数（livox avia为6线）
    p_pre->time_unit = nh.declare_parameter<int>("preprocess.timestamp_unit", US);
    p_pre->SCAN_RATE = nh.declare_parameter<int>("preprocess.scan_rate", 10);
    p_pre->point_filter_num = nh.declare_parameter<int>("point_filter_num", 2);           // 采样间隔，即每隔point_filter_num个点取1个点
    p_pre->feature_enabled = nh.declare_parameter<bool>("feature_extract_enable", false); // 是否提取特征点（FAST_LIO2默认不进行特征点提取）
    extrinsic_est_en = nh.declare_parameter<bool>("mapping.extrinsic_est_en", true);
    pcd_save_en = nh.declare_parameter<bool>("pcd_save.pcd_save_en", false); // 是否将点云地图保存到PCD文件
    extrinT = nh.declare_parameter<vector<double>>("mapping.extrinsic_T", vector<double>()); // 雷达相对于IMU的外参T（即雷达在IMU坐标系中的坐标）
    extrinR = nh.declare_parameter<vector<double>>("mapping.extrinsic_R", vector<double>()); // 雷达相对于IMU的外参R

    init_pos = nh.declare_parameter<vector<double>>("mapping.init_pos", vector<double>()); // 初始位姿
    init_rot = nh.declare_parameter<vector<double>>("mapping.init_rot", vector<double>()); // 四元数顺序为 [x, y, z, w]

    cout << "Lidar_type: " << p_pre->lidar_type << endl;
    const auto print_vector = [](const char *name, const vector<double> &values)
    {
        cout << name << ": [";
        const char *separator = "";
        for (double value : values)
        {
            cout << separator << value;
            separator = ", ";
        }
        cout << ']' << endl;
    };
    if (!use_global_relocalization)
    {
        print_vector("init_pos", init_pos);
        print_vector("init_rot", init_rot);
    }
    // 初始化path的header（包括时间戳和帧id），path用于保存odemetry的路径
    path.header.stamp = nh.now();
    path.header.frame_id = "camera_init";

    auto pubLaserCloudFull = nh.create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 10);
    auto pubLaserCloudFull_body = nh.create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_body", 10);
    auto pubLaserCloudEffect = nh.create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_effected", 10);
    auto pubLaserCloudMap = nh.create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", rclcpp::QoS(1).transient_local());
    auto pubOdomAftMapped = nh.create_publisher<nav_msgs::msg::Odometry>("/Odometry", 10);
    auto pubPath = nh.create_publisher<nav_msgs::msg::Path>("/path", 10);

    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);    // 给当前帧点云进行下采样
    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);

    shared_ptr<ImuProcess> p_imu1(new ImuProcess());
    if (extrinT.size() != 3 || extrinR.size() != 9)
    {
        RCLCPP_ERROR(rclcpp::get_logger("sfast_lio"), "mapping/extrinsic_T requires 3 values and mapping/extrinsic_R requires 9");
        return 1;
    }
    Lidar_T_wrt_IMU << VEC_FROM_ARRAY(extrinT);
    Lidar_R_wrt_IMU << MAT_FROM_ARRAY(extrinR);
    if (!Lidar_T_wrt_IMU.allFinite() || !Lidar_R_wrt_IMU.allFinite() ||
        !((Lidar_R_wrt_IMU.transpose() * Lidar_R_wrt_IMU).isApprox(Eigen::Matrix3d::Identity(), 1e-3)) ||
        std::abs(Lidar_R_wrt_IMU.determinant() - 1.0) > 1e-3)
    {
        RCLCPP_ERROR(rclcpp::get_logger("sfast_lio"), "Invalid IMU-LiDAR extrinsics");
        return 1;
    }
    p_imu1->set_param(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU, V3D(gyr_cov, gyr_cov, gyr_cov), V3D(acc_cov, acc_cov, acc_cov),
                      V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov), V3D(b_acc_cov, b_acc_cov, b_acc_cov));

    rclcpp::WallRate rate(5000);

    if (!init_ikdtree(map_tracking_path))
        return 1;
    if (!rclcpp::ok())
        return 0;

    std::ofstream startup, trajectory, trajectory_xyz;
    const auto output_dir = nh.declare_parameter<std::string>("pose_output_dir", "");
    if (!output_dir.empty())
    {
        startup.open(output_dir + "/startup.csv");
        startup << "timestamp_ns,sensor,x,y,z,qx,qy,qz,qw" << std::endl;
        trajectory.open(output_dir + "/trajectory.tum");
        trajectory << std::setprecision(17);
        trajectory_xyz.open(output_dir + "/trajectory_xyz.txt");
        trajectory_xyz << std::setprecision(17);
        if (!startup || !trajectory || !trajectory_xyz)
        {
            RCLCPP_ERROR(nh.get_logger(), "Cannot open pose files in %s", output_dir.c_str());
            return 1;
        }
    }

    Eigen::Vector3d initial_position;
    Eigen::Quaterniond initial_rotation;
    if (use_global_relocalization)
    {
        if (!wait_for_startup_pose(nh, executor, initial_position, initial_rotation, startup))
            return rclcpp::ok() ? 1 : 0;
        RCLCPP_INFO_STREAM(rclcpp::get_logger("sfast_lio"), "Accepted initial IMU pose in camera_init, position "
                        << initial_position.transpose() << ", quaternion xyzw "
                        << initial_rotation.coeffs().transpose());
    }
    else
    {
        if (init_pos.size() != 3 || init_rot.size() != 4)
        {
            RCLCPP_ERROR(rclcpp::get_logger("sfast_lio"), "mapping/init_pos requires 3 values and mapping/init_rot requires a quaternion xyzw");
            return 1;
        }
        initial_position = Eigen::Vector3d(init_pos[0], init_pos[1], init_pos[2]);
        initial_rotation = Eigen::Quaterniond(init_rot[3], init_rot[0], init_rot[1], init_rot[2]);
        if (!initial_position.allFinite() || !initial_rotation.coeffs().allFinite() ||
            initial_rotation.squaredNorm() < 1e-12)
        {
            RCLCPP_ERROR(rclcpp::get_logger("sfast_lio"), "Invalid initial pose");
            return 1;
        }
    }
    state_point = kf.get_x();
    state_point.pos = initial_position;
    state_point.rot = Sophus::SO3(initial_rotation.normalized());
    kf.change_x(state_point);

    rclcpp::SubscriptionBase::SharedPtr sub_pcl;
    const auto lidar_qos = rclcpp::SensorDataQoS().keep_last(50);
    if (p_pre->lidar_type == AVIA)
        sub_pcl = nh.create_subscription<livox_ros_driver2::msg::CustomMsg>(lid_topic, lidar_qos, livox_pcl_cbk);
    else
        sub_pcl = nh.create_subscription<sensor_msgs::msg::PointCloud2>(lid_topic, lidar_qos, standard_pcl_cbk);
    auto sub_imu = nh.create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::SensorDataQoS().keep_last(1000), imu_cbk);

    while (rclcpp::ok())
    {
        executor.spin_some();

        if (sync_packages(Measures)) //把一次的IMU和LIDAR数据打包到Measures
        {
            double t00 = omp_get_wtime();

            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                p_imu1->first_lidar_time = first_lidar_time;

                if (map_display_path == map_tracking_path || load_localization_map(map_display_path, *cloud))
                {
                    sensor_msgs::msg::PointCloud2 laserCloudMap;
                    pcl::toROSMsg(*cloud, laserCloudMap);
                    laserCloudMap.header.stamp = stamp_from_seconds(lidar_end_time);
                    laserCloudMap.header.frame_id = "camera_init";
                    pubLaserCloudMap->publish(laserCloudMap);
                }

                flg_first_scan = false;
                continue;
            }

            p_imu1->Process(Measures, kf, feats_undistort);

            //如果feats_undistort为空 ROS_WARN
            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                RCLCPP_WARN(rclcpp::get_logger("sfast_lio"), "No point, skip this scan!\n");
                continue;
            }

            state_point = kf.get_x();
            pos_lid = state_point.pos + state_point.rot.matrix() * state_point.offset_T_L_I;  // 雷达原点在世界坐标系下的位置

            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? false : true;

            lasermap_fov_segment(); //更新localmap边界，然后降采样当前帧点云

            //点云下采样
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            feats_down_size = feats_down_body->points.size();

            // std::cout << "feats_down_size :" << feats_down_size << std::endl;
            if (feats_down_size < 5)
            {
                RCLCPP_WARN(rclcpp::get_logger("sfast_lio"), "No point, skip this scan!\n");
                continue;
            }

            if (0) // If you need to see map point, change to "if(1)"
            {
                PointVector().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
                std::cout << "ikdtree size: " << featsFromMap->points.size() << std::endl;
            }

            /*** iterated state estimation ***/
            Nearest_Points.resize(feats_down_size); //存储近邻点的vector
            kf.update_iterated_dyn_share_modified(LASER_POINT_COV, feats_down_body, ikdtree, Nearest_Points, NUM_MAX_ITERATIONS, extrinsic_est_en);

            state_point = kf.get_x();
            pos_lid = state_point.pos + state_point.rot.matrix() * state_point.offset_T_L_I;

            /******* Publish odometry *******/
            publish_odometry(pubOdomAftMapped, broadcaster);
            if (trajectory_xyz.is_open())
            {
                const auto& p = odomAftMapped.pose.pose.position;
                trajectory_xyz << p.x << ' ' << p.y << ' ' << p.z << std::endl;
                if (!trajectory_xyz)
                {
                    RCLCPP_ERROR(nh.get_logger(), "Failed to write trajectory_xyz.txt, XYZ recording stopped");
                    trajectory_xyz.close();
                }
            }
            if (trajectory.is_open())
            {
                const auto& stamp = odomAftMapped.header.stamp;
                const auto& p = odomAftMapped.pose.pose.position;
                const auto& q = odomAftMapped.pose.pose.orientation;
                trajectory << stamp.sec << '.' << std::setfill('0') << std::setw(9) << stamp.nanosec
                           << ' ' << p.x << ' ' << p.y << ' ' << p.z
                           << ' ' << q.x << ' ' << q.y << ' ' << q.z << ' ' << q.w << std::endl;
                if (!trajectory)
                {
                    RCLCPP_ERROR(nh.get_logger(), "Failed to write trajectory.tum, recording stopped");
                    trajectory.close();
                }
            }

            /*** add the feature points to map kdtree ***/
            feats_down_world->resize(feats_down_size);
            // map_incremental();

            /******* Publish points *******/
            if (path_en)
                publish_path(pubPath);
            if (scan_pub_en || pcd_save_en)
                publish_frame_world(pubLaserCloudFull);
            if (scan_pub_en && scan_body_pub_en)
                publish_frame_body(pubLaserCloudFull_body);

            double t11 = omp_get_wtime();
            std::cout << "feats_down_size: " << feats_down_size << "  Whole mapping time(ms):  " << (t11 - t00) * 1000 << std::endl
                      << std::endl;
        }

        rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}
