from glob import glob
from os.path import isfile

from setuptools import find_packages, setup

package_name = "g1_isaac_nav"


def regular_files(pattern):
    return [path for path in glob(pattern) if isfile(path)]

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.rviz") + glob("config/*.xml")),
        ("share/" + package_name + "/maps", glob("maps/*")),
        ("share/" + package_name + "/scripts", regular_files("scripts/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="junhyun",
    maintainer_email="junhyun@example.com",
    description="Isaac Sim Unitree G1 3D LiDAR-inertial SLAM and Nav2 integration.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "nav_feedback_server = g1_isaac_nav.nav_feedback_server:main",
            "object_verifier = g1_isaac_nav.object_verifier:main",
            "reachability_server = g1_isaac_nav.reachability_server:main",
            "room_goal_server = g1_isaac_nav.room_goal_server:main",
            "room_manager_gui = g1_isaac_nav.room_manager_gui:main",
            "show_rooms = g1_isaac_nav.show_rooms:main",
            "camera_tf = g1_isaac_nav.camera_tf:main",
        ],
    },
)
