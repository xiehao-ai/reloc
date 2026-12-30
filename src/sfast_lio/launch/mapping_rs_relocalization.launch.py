from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def make_localization_node(context):
    params = {
        "pose_output_dir": ParameterValue(LaunchConfiguration("pose_output_dir"), value_type=str),
        "feature_extract_enable": False,
        "point_filter_num": 2,
        "max_iteration": 4,
        "filter_size_surf": 0.5,
        "filter_size_map": 0.5,
        "cube_side_length": 1000.0,
        "map_pcd": ParameterValue(LaunchConfiguration("map_pcd"), value_type=str),
        "use_global_relocalization": ParameterValue(
            LaunchConfiguration("use_global_relocalization"), value_type=bool),
        "startup_frames": ParameterValue(LaunchConfiguration("startup_frames"), value_type=int),
        "startup_query_topic": LaunchConfiguration("startup_query_topic"),
        "startup_pose_topic": LaunchConfiguration("startup_pose_topic"),
        "startup_failure_topic": LaunchConfiguration("startup_failure_topic"),
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
    }
    det_range = LaunchConfiguration("det_range").perform(context)
    if det_range:
        params["mapping.det_range"] = float(det_range)
    return [Node(
        package="sfast_lio",
        executable="fastlio_mapping_re",
        name="laser_mapping_re",
        output="screen",
        parameters=[LaunchConfiguration("config_file"), params],
    )]


def generate_launch_description():
    package = FindPackageShare("sfast_lio")
    args = [
        DeclareLaunchArgument("pose_output_dir", default_value=""),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("config_file", default_value=PathJoinSubstitution([package, "config", "mid360.yaml"])),
        DeclareLaunchArgument("use_global_relocalization", default_value="false"),
        DeclareLaunchArgument("map_pcd", default_value=""),
        DeclareLaunchArgument("startup_frames", default_value="10"),
        DeclareLaunchArgument("startup_query_topic", default_value="/relocalization/startup_cloud"),
        DeclareLaunchArgument("startup_pose_topic", default_value="/relocalization/startup_pose"),
        DeclareLaunchArgument("startup_failure_topic", default_value="/relocalization/startup_failure"),
        DeclareLaunchArgument("det_range", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
    ]
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", PathJoinSubstitution([package, "rviz_cfg", "relocalization.rviz"])],
        parameters=[{"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}],
    )
    return LaunchDescription([*args, OpaqueFunction(function=make_localization_node), rviz])
