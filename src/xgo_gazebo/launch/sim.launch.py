#!/usr/bin/env python3
"""
sim.launch.py
AIR-Agent: Autonomous Indoor Robot with Agentic AI
Component: Phase 2 launch file -- indoor room world + XGo with all sensors
Author: Harshal Shrouti | MSc Intelligent Robotics | University of Galway

Brings up:
  1. Gazebo Classic with indoor_room.world (6x6x3m room, furniture, person)
  2. robot_state_publisher (XGo URDF + plugin topics)
  3. joint_state_publisher
  4. spawn_entity.py to drop the XGo into the room at (0, 0, 0.05)

After this launch every sensor topic in CLAUDE.md's Phase 2 spec should be
live: /camera/image_raw, /camera/camera_info, /imu/data, /scan,
/ultrasound/front, /ultrasound/rear, /joint_states, /odom (Gazebo P3D),
plus /tf and /tf_static.
"""

import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_description = get_package_share_directory("xgo_description")
    pkg_gazebo      = get_package_share_directory("xgo_gazebo")
    pkg_gazebo_ros  = get_package_share_directory("gazebo_ros")

    xacro_path = os.path.join(pkg_description, "urdf", "xgo_robot.urdf.xacro")
    world_path = os.path.join(pkg_gazebo, "worlds", "indoor_room.world")

    robot_description_xml = xacro.process_file(xacro_path).toxml()

    use_sim_time = LaunchConfiguration("use_sim_time")
    declare_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true",
        description="Use Gazebo's /clock as the ROS time source.",
    )

    # ---------- Gazebo with our indoor world ----------
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world":   world_path,
            "verbose": "false",
        }.items(),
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

    # ---------- joint_state_publisher ----------
    # All articulated joints are currently fixed (Phase 1 deviation), so the
    # publisher's output is empty - kept here so Phase 5 can switch back to
    # revolute without changing the launch graph.
    jsp = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    # ---------- Spawn the robot in the room ----------
    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_xgo_robot",
        arguments=[
            "-entity", "xgo_robot",
            "-topic", "/robot_description",
            "-x", "0", "-y", "0", "-z", "0.05",
            "-Y", "0",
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
