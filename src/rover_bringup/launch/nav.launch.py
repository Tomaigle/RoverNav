from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution(
        [
            FindPackageShare("rover_bringup"),
            "config",
            [LaunchConfiguration("vehicle"), "_nav2.yaml"],
        ]
    )
    nav2 = PathJoinSubstitution(
        [FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("vehicle", default_value="rc"),
            DeclareLaunchArgument("params_file", default_value=params),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2),
                launch_arguments={
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "params_file": LaunchConfiguration("params_file"),
                }.items(),
            ),
        ]
    )
