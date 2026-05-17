#!/usr/bin/env python3
"""
full_system.launch.py
AIR-Agent: Autonomous Indoor Robot with Agentic AI
Component: Phase 5 -- one-shot launch of simulator + all agents
Author: Harshal Shrouti | MSc Intelligent Robotics | University of Galway

Order, with staggered start so each layer sees its inputs already ticking:
  t=0s   Gazebo + xgo_gazebo/sim.launch.py (world + robot + sensors)
  t=3s   sensor_fusion_node, perception_node
  t=5s   mission_planner, action_executor
  t=6s   mission_input_cli (interactive prompt)

Run with: ros2 launch air_agent full_system.launch.py
Type missions ("scan", "find person", etc.) into the CLI terminal.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_gazebo    = get_package_share_directory("xgo_gazebo")
    pkg_air_agent = get_package_share_directory("air_agent")
    params_file   = os.path.join(pkg_air_agent, "config", "agent_params.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    declare_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true",
        description="Use Gazebo's /clock as the ROS time source.",
    )

    # ---------- Stage 1: simulator (t=0) ----------
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo, "launch", "sim.launch.py")
        ),
    )

    def _agent(pkg_exe: str, node_name: str) -> Node:
        return Node(
            package="air_agent",
            executable=pkg_exe,
            name=node_name,
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        )

    # ---------- Stage 2: perception + fusion (t=3) ----------
    stage_perception_fusion = TimerAction(
        period=3.0,
        actions=[
            _agent("sensor_fusion_node", "sensor_fusion_node"),
            _agent("perception_node",    "perception_node"),
        ],
    )

    # ---------- Stage 3: planner + executor (t=5) ----------
    stage_planner_executor = TimerAction(
        period=5.0,
        actions=[
            _agent("mission_planner",  "mission_planner"),
            _agent("action_executor",  "action_executor"),
        ],
    )

    # ---------- Stage 4: interactive CLI (t=6) ----------
    stage_cli = TimerAction(
        period=6.0,
        actions=[
            Node(
                package="air_agent",
                executable="mission_input_cli",
                name="mission_input_cli",
                output="screen",
                emulate_tty=True,
            ),
        ],
    )

    return LaunchDescription([
        declare_sim_time,
        sim,
        stage_perception_fusion,
        stage_planner_executor,
        stage_cli,
    ])
