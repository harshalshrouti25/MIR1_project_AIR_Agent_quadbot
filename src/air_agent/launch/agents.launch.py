#!/usr/bin/env python3
"""
agents.launch.py
AIR-Agent: Autonomous Indoor Robot with Agentic AI
Component: Phase 4/5 launch -- the five agent nodes WITHOUT the simulator
Author: Harshal Shrouti | MSc Intelligent Robotics | University of Galway

Brings up:
  1. sensor_fusion_node   (Agent 4)
  2. perception_node      (Agent 2)
  3. mission_planner      (Agent 1)
  4. action_executor      (Agent 5)
  5. mission_input_cli    (text input prompt)

Parameters are loaded from config/agent_params.yaml (per-node sections).
mission_input_cli reads stdin, so run this launch in a terminal that has
stdin attached (i.e. not piped to /dev/null) - otherwise the CLI will
exit immediately and the other agents stay up.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share   = get_package_share_directory("air_agent")
    params_file = os.path.join(pkg_share, "config", "agent_params.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    declare_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true",
        description="Use Gazebo's /clock as the ROS time source.",
    )

    # Common per-node arg list: load YAML overrides + sim-time flag.
    def _agent(pkg_exe: str, node_name: str) -> Node:
        return Node(
            package="air_agent",
            executable=pkg_exe,
            name=node_name,
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        )

    sensor_fusion = _agent("sensor_fusion_node", "sensor_fusion_node")
    perception    = _agent("perception_node",    "perception_node")
    planner       = _agent("mission_planner",    "mission_planner")
    executor      = _agent("action_executor",    "action_executor")

    # CLI runs interactively - keep stdin attached so the user can type.
    cli = Node(
        package="air_agent",
        executable="mission_input_cli",
        name="mission_input_cli",
        output="screen",
        emulate_tty=True,
    )

    return LaunchDescription([
        declare_sim_time,
        sensor_fusion,
        perception,
        planner,
        executor,
        cli,
    ])
