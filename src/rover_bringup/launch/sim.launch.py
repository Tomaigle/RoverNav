from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    description = Path(get_package_share_directory("rover_description"))
    urdf = (description / "urdf" / "donkey.urdf").read_text()
    bringup = Path(get_package_share_directory("rover_bringup")) / "launch"
    sim_time = {"use_sim_time": True}

    forwarded = ("vehicle", "mode", "nav", "lines", "lane_goal", "signs")

    return LaunchDescription(
        [
            DeclareLaunchArgument("vehicle", default_value="rc"),
            DeclareLaunchArgument("mode", default_value="nav"),
            *[DeclareLaunchArgument(n, default_value="") for n in forwarded[2:]],
            DeclareLaunchArgument("lines_source", default_value="color"),
            DeclareLaunchArgument("signs_source", default_value="fake"),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                output="screen",
                arguments=[
                    "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                    "/oak/rgb/image@sensor_msgs/msg/Image[gz.msgs.Image",
                    "/oak/rgb/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                    "/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                ],
                remappings=[("/oak/rgb/image", "/oak/rgb/image_raw")],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                output="screen",
                arguments=[
                    "--x",
                    "0.05",
                    "--z",
                    "0.25",
                    "--frame-id",
                    "base_link",
                    "--child-frame-id",
                    "donkey/base_link/gpu_lidar",
                ],
                parameters=[sim_time],
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": urdf}, sim_time],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(bringup / "common.launch.py")),
                launch_arguments={
                    "use_sim_time": "true",
                    **{n: LaunchConfiguration(n) for n in forwarded},
                    "signs_source": LaunchConfiguration("signs_source"),
                    "lines_source": LaunchConfiguration("lines_source"),
                    "fcu_url": "udp://127.0.0.1:14551@",
                }.items(),
            ),
        ]
    )
