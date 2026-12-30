from setuptools import find_packages, setup

package_name = "rover_perception"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/models", ["models/yolox_nano.onnx"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="bartek",
    maintainer_email="bartek@amtatara.eu",
    description="Package description",
    license="License declaration",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "line_detector = rover_perception.line_detector:main",
            "fake_sign_detector = rover_perception.fake_sign_detector:main",
            "edge_detector = rover_perception.edge_detector:main",
            "line_memory = rover_perception.line_memory:main",
            "closed_branch_monitor = rover_perception.closed_branch_monitor:main",
            "stop_sign_detector = rover_perception.stop_sign_detector:main",
        ],
    },
)
