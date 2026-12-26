from pathlib import Path

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ld = LaunchDescription()

    sim_dir = Path(__file__).resolve().parents[1]
    urdf = (sim_dir / "models/donkey_ardu/donkey.urdf").read_text()
    sim_time = {"use_sim_time": True}

    ld.add_action(
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            output="screen",
            arguments=[
                "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/oak/rgb/image@sensor_msgs/msg/Image[gz.msgs.Image",
                "/oak/rgb/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            ],
            remappings=[("/oak/rgb/image", "/oak/rgb/image_raw")],
        )
    )

    ld.add_action(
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
        )
    )

    ld.add_action(
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": urdf}, sim_time],
        )
    )

    ld.add_action(
        IncludeLaunchDescription(
            XMLLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare("mavros"), "launch", "apm.launch"]
                )
            ),
            launch_arguments={"fcu_url": "udp://127.0.0.1:14551@"}.items(),
        )
    )

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare("rover_nav"), "launch", "common.launch.py"]
                )
            ),
            launch_arguments={"use_sim_time": "true"}.items(),
        )
    )

    return ld
