from setuptools import setup
import os
from glob import glob

package_name = "nav_mission"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="benliangze",
    maintainer_email="2607250218@example.com",
    description="Navigation project missions for SMBU pb2025 simulation",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "single_goal = nav_mission.single_goal:main",
            "waypoint_mission = nav_mission.waypoint_mission:main",
            "tf_filter = nav_mission.tf_filter:main",
        ],
    },
)
