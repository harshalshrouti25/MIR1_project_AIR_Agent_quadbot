#!/usr/bin/env python3
"""
display.launch.py
AIR-Agent: Autonomous Indoor Robot with Agentic AI
Component: Phase 1 launch file -- spawn the XGo URDF in an empty Gazebo world
Author: Harshal Shrouti | MSc Intelligent Robotics | University of Galway

Brings up:
  1. Gazebo Classic (empty world)
  2. robot_state_publisher (publishes /robot_description + TF tree from URDF)
  3. joint_state_publisher (publishes /joint_states at zero for all movable joints)
  4. spawn_entity.py -> spawns the robot in Gazebo at (0, 0, 0.30)
"""

import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("xgo_description")
    xacro_path = os.path.join(pkg_share, "urdf", "xgo_robot.urdf.xacro")

    # Process the xacro at launch time so the URDF string is always fresh.
    robot_description_xml = xacro.process_file(xacro_path).toxml()

    use_sim_time = LaunchConfiguration("use_sim_time")

    declare_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true",
        description="Use Gazebo's /clock as the ROS time source.",
    )

    # ---------- Gazebo (empty world) ----------
    gazebo_ros_share = get_package_share_directory("gazebo_ros")
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, "launch", "gazebo.launch.py")
        ),
        launch_arguments={"verbose": "false"}.items(),
    )

    # ---------- robot_state_publisher ----------
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description_xml,
            "use_sim_time": use_sim_time,
        }],
    )

    # ---------- joint_state_publisher (non-GUI; zero pose) ----------
    jsp = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    # ---------- Spawn the robot ----------
    # Uses the /robot_description published by robot_state_publisher as the
    # source of the SDF/URDF for spawn_entity.py.
    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_xgo_robot",
        arguments=[
            "-entity", "xgo_robot",
            "-topic", "/robot_description",
            "-x", "0", "-y", "0", "-z", "0.02",
        ],
        output="screen",
    )

    return LaunchDescription([
        declare_sim_time,
        gazebo,
        rsp,
        jsp,
        spawn,
    ])
