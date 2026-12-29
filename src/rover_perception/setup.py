from setuptools import find_packages, setup

package_name = "rover_perception"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="bartek",
    maintainer_email="bartek@amtatara.eu",
    description="TODO: Package description",
    license="TODO: License declaration",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "line_detector = rover_perception.line_detector:main",
            "fake_sign_detector = rover_perception.fake_sign_detector:main",
        ],
    },
)
