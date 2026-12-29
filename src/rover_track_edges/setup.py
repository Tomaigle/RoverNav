from setuptools import find_packages, setup

package_name = "rover_track_edges"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/edges.launch.py"]),
        ("share/" + package_name + "/config", ["config/rc_track_edges.yaml"]),
        ("share/" + package_name + "/models", ["models/yolox_nano.onnx"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Szymon Rybka",
    maintainer_email="szymon@example.com",
    description="Track edge detection with line memory, closed branch monitor and STOP sign detection",
    license="TODO",
    entry_points={
        "console_scripts": [
            "edge_detector = rover_track_edges.rover_nodes:edge_detector",
            "line_memory = rover_track_edges.rover_nodes:line_memory",
            "closed_branch_monitor = rover_track_edges.rover_nodes:closed_branch",
            "stop_sign_detector = rover_track_edges.stop_sign_node:main",
        ],
    },
)
