from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ld = LaunchDescription()

    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")

    ld.add_action(DeclareLaunchArgument("use_sim_time", default_value="false"))
    ld.add_action(
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("rover_nav"), "config", "nav2_params.yaml"]
            ),
        )
    )
    ld.add_action(
        Node(
            package="rover_odom",
            executable="odom_node",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        )
    )
    ld.add_action(
        Node(
            package="rover_vehicle",
            executable="vehicle_node",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        )
    )

    nav2_launch = PathJoinSubstitution(
        [FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"]
    )

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "params_file": params_file,
            }.items(),
        )
    )

    ld.add_action(
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            output="screen",
            arguments=["--frame-id", "map", "--child-frame-id", "odom"],
            parameters=[{"use_sim_time": use_sim_time}],
        )
    )

    return ld
