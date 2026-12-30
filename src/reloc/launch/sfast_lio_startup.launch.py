from datetime import datetime
from pathlib import Path
from tempfile import mkdtemp

from launch.actions import LogInfo, OpaqueFunction, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def prepare_output(context):
    directory = ""
    if IfCondition(LaunchConfiguration("save_poses")).evaluate(context):
        root = Path(LaunchConfiguration("output_dir").perform(context)).expanduser().resolve()
        root.mkdir(parents=True, exist_ok=True)
        directory = mkdtemp(prefix=datetime.now().strftime("%Y%m%d_%H%M%S_"), dir=str(root))
    return [
        SetLaunchConfiguration("pose_output_dir", directory),
        LogInfo(msg=f"Pose recording directory = {directory}" if directory else "Pose recording disabled"),
    ]


def generate_launch_description():
    args = [
        DeclareLaunchArgument("save_poses", default_value="true"),
        DeclareLaunchArgument("output_dir", default_value="~/global_reloc_ws/results"),
        DeclareLaunchArgument("rtk_topic", default_value="/rtk/fix"),
        DeclareLaunchArgument(
            "reloc_config", default_value=PathJoinSubstitution(
                [FindPackageShare("reloc"), "config", "online_yaw6_h050.yaml"])
        ),
        DeclareLaunchArgument(
            "lio_config", default_value=PathJoinSubstitution(
                [FindPackageShare("sfast_lio"), "config", "mid360.yaml"])
        ),
        DeclareLaunchArgument("map_pcd", default_value="/home/xiehao/data/60suo/cloud_03.pcd"),
        DeclareLaunchArgument("startup_frames", default_value="10"),
        DeclareLaunchArgument("startup_max_fitness", default_value="1.0"),
        DeclareLaunchArgument("rviz", default_value="true", description="Show the S-FAST-LIO view in RViz2"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
    ]
    backend = Node(
        package="reloc",
        executable="startup_relocalization_node",
        name="startup_relocalization",
        output="screen",
        parameters=[{
            "config_file": LaunchConfiguration("reloc_config"),
            "pose_output_dir": ParameterValue(LaunchConfiguration("pose_output_dir"), value_type=str),
            "max_fitness": ParameterValue(LaunchConfiguration("startup_max_fitness"), value_type=float),
            "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
        }],
    )
    rtk_recording = Node(
        package="reloc",
        executable="rtk_trajectory_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("save_poses")),
        parameters=[{
            "pose_output_dir": ParameterValue(LaunchConfiguration("pose_output_dir"), value_type=str),
            "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
        }],
        remappings=[("fix", LaunchConfiguration("rtk_topic"))],
    )
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("sfast_lio"), "launch", "mapping_rs_relocalization.launch.py"
        ])),
        launch_arguments={
            "config_file": LaunchConfiguration("lio_config"),
            "pose_output_dir": LaunchConfiguration("pose_output_dir"),
            "use_global_relocalization": "true",
            "map_pcd": LaunchConfiguration("map_pcd"),
            "startup_frames": LaunchConfiguration("startup_frames"),
            "det_range": "30.0",
            "rviz": LaunchConfiguration("rviz"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
    )
    on_backend_exit = RegisterEventHandler(OnProcessExit(
        target_action=backend,
        on_exit=[EmitEvent(event=Shutdown(reason="Startup relocalization node exited"))],
    ))
    return LaunchDescription([
        *args, OpaqueFunction(function=prepare_output), rtk_recording, on_backend_exit, backend, localization,
    ])
