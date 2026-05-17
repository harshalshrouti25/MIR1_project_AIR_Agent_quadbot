"""setup.py for the air_agent ament_python package."""

from glob import glob
from setuptools import setup

package_name = "air_agent"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages",
            ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        # Phase 4/5: install launch files and the default agent params YAML
        # so ros2 launch can find them via get_package_share_directory().
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Harshal Shrouti",
    maintainer_email="harshalshrouti25@gmail.com",
    description="AIR-Agent ROS2 nodes (perception, fusion, planner, executor).",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            # Phase 3 nodes
            "perception_node = air_agent.perception_node:main",
            "sensor_fusion_node = air_agent.sensor_fusion_node:main",
            # Phase 4 nodes
            "mission_planner = air_agent.mission_planner:main",
            "action_executor = air_agent.action_executor:main",
            "mission_input_cli = air_agent.mission_input_cli:main",
        ],
    },
)
