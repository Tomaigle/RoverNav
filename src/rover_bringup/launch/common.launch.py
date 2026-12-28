from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource


def share(package, *path):
    return PathJoinSubstitution([FindPackageShare(package), *path])


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    vehicle = LaunchConfiguration("vehicle")
    sim_time = {"use_sim_time": use_sim_time}
    rover_params = share("rover_bringup", "config", [vehicle, "_rover.yaml"])

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("vehicle", default_value="rc"),
            DeclareLaunchArgument("fcu_url"),
            IncludeLaunchDescription(
                XMLLaunchDescriptionSource(share("mavros", "launch", "apm.launch")),
                launch_arguments={"fcu_url": LaunchConfiguration("fcu_url")}.items(),
            ),
            Node(
                package="rover_odom",
                executable="odom_node",
                output="screen",
                parameters=[sim_time],
            ),
            Node(
                package="rover_vehicle",
                executable="vehicle_node",
                output="screen",
                parameters=[rover_params, sim_time],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                output="screen",
                arguments=["--frame-id", "map", "--child-frame-id", "odom"],
                parameters=[sim_time],
            ),
            Node(
                package="rover_perception",
                executable="line_detector",
                output="screen",
                parameters=[rover_params, sim_time],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    share("rover_bringup", "launch", "nav.launch.py")
                ),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "vehicle": vehicle,
                    "log_level": "warn",
                }.items(),
            ),
        ]
    )
