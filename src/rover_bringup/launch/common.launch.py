from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource

FLAGS = ("nav", "lines", "lane_goal", "signs")

# rover_perception nodes behind /lines/points and signs/detections
LINES_SOURCES = {
    "color": ("line_detector",),
    "edges": ("edge_detector", "line_memory", "closed_branch_monitor"),
}
SIGNS_SOURCES = {
    "none": (),
    "fake": ("fake_sign_detector",),
    "camera": ("stop_sign_detector",),
}


def share(package, *path):
    return PathJoinSubstitution([FindPackageShare(package), *path])


def read_mode(context):
    path = Path(get_package_share_directory("rover_bringup")) / "config" / "modes.yaml"
    modes = yaml.safe_load(path.read_text())
    mode = LaunchConfiguration("mode").perform(context)

    if mode not in modes:
        raise RuntimeError(f"unknown mode '{mode}', have: {', '.join(modes)}")

    return mode, modes


def resolve_flags(context):
    mode, modes = read_mode(context)
    flags = {name: bool(modes[mode].get(name, False)) for name in FLAGS}

    for name in FLAGS:
        value = LaunchConfiguration(name).perform(context).lower()

        if value not in ("", "true", "false"):
            raise RuntimeError(f"{name} must be true or false, got '{value}'")

        if value:
            flags[name] = value == "true"

    if flags["lane_goal"] and not (flags["nav"] and flags["lines"]):
        raise RuntimeError("lane_goal needs nav and lines")

    return flags


def resolve_source(context, name, sources, default):
    """Launch argument first, then the mode, then the default."""
    mode, modes = read_mode(context)
    source = LaunchConfiguration(name).perform(context)
    source = source or modes[mode].get(name, default)

    if source not in sources:
        raise RuntimeError(f"unknown {name} '{source}', have: {', '.join(sources)}")

    return sources[source]


def setup(context):
    flags = resolve_flags(context)
    use_sim_time = LaunchConfiguration("use_sim_time")
    vehicle = LaunchConfiguration("vehicle")
    rover_params = share("rover_bringup", "config", [vehicle, "_rover.yaml"])

    def rover_node(package, executable):
        return Node(
            package=package,
            executable=executable,
            output="screen",
            parameters=[rover_params, {"use_sim_time": use_sim_time}],
        )

    actions = []
    if flags["lines"]:
        for name in resolve_source(context, "lines_source", LINES_SOURCES, "color"):
            actions.append(rover_node("rover_perception", name))

    if flags["signs"]:
        # fake signs need the ground truth of the simulation
        default = "fake" if use_sim_time.perform(context) == "true" else "none"
        for name in resolve_source(context, "signs_source", SIGNS_SOURCES, default):
            actions.append(rover_node("rover_perception", name))

    if flags["lane_goal"]:
        node = Node(
            package="rover_nav",
            executable="lane_goal",
            output="screen",
            parameters=[
                rover_params,
                {
                    "use_sim_time": use_sim_time,
                    "behavior_tree": share(
                        "rover_bringup", "behavior_trees", "rolling_goal.xml"
                    ),
                },
            ],
        )
        actions.append(node)
    if flags["nav"]:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    share("rover_bringup", "launch", "nav.launch.py")
                ),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "vehicle": vehicle,
                    "log_level": "warn",
                    # otherwise Nav2 inherits the namespace of mavros
                    "namespace": "",
                }.items(),
            )
        )
    return actions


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
            DeclareLaunchArgument("mode", default_value="nav"),
            DeclareLaunchArgument("lines_source", default_value=""),
            DeclareLaunchArgument("signs_source", default_value=""),
            *[DeclareLaunchArgument(name, default_value="") for name in FLAGS],
            IncludeLaunchDescription(
                XMLLaunchDescriptionSource(share("mavros", "launch", "apm.launch")),
                launch_arguments={
                    "fcu_url": LaunchConfiguration("fcu_url"),
                    # empty by default since MAVROS 2.18
                    "namespace": "mavros",
                }.items(),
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
            OpaqueFunction(function=setup),
        ]
    )
