# camera -> edge detector -> line memory -> closed branch monitor (lidar) -> /lines/points
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare("rover_track_edges"), "config", "rc_track_edges.yaml"])
    sim_time = {"use_sim_time": LaunchConfiguration("use_sim_time")}
    camera = [("image", "/oak/rgb/image_raw"), ("camera_info", "/oak/rgb/camera_info")]

    def node(executable, remappings):
        return Node(package="rover_track_edges", executable=executable, output="screen",
                    parameters=[params, sim_time], remappings=remappings)

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        node("edge_detector", camera + [("track_edges", "edges/raw"), ("track_edges_image", "edges/image")]),
        node("line_memory", [("image", "/oak/rgb/image_raw"), ("odom", "/odom"), ("track_edges", "edges/raw"),
                             ("track_edges_memory", "edges/memory"),
                             ("track_edges_memory_top_view", "edges/top_view")]),
        node("closed_branch_monitor", [("lines", "edges/memory"), ("scan", "/scan"), ("odom", "/odom"),
                                       ("lines_filtered", "/lines/points")]),
    ])
