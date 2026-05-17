#!/usr/bin/env python3
"""
mission_input_cli.py
AIR-Agent: Autonomous Indoor Robot with Agentic AI
Component: text-input front-end for Agent 1 (Mission Planner)
Author: Harshal Shrouti | MSc Intelligent Robotics | University of Galway

Reads one mission command per line from stdin and publishes it as
std_msgs/String on /mission/command.

Usage:
    ros2 run air_agent mission_input_cli
    mission> scan
    mission> find person
    mission> navigate 2 1
    mission> quit
"""

import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


HELP = """\
Available commands:
  scan                       360 deg rotate + capture sweep
  find person                rotate-scan, then approach the person
  navigate <x> <y>           go to world coordinate (metres)
  help                       show this message
  quit | exit                stop the CLI
"""


class MissionInputCli(Node):
    def __init__(self):
        super().__init__("mission_input_cli")
        self.pub = self.create_publisher(String, "/mission/command", 10)
        self.get_logger().info(
            "mission_input_cli ready -- type 'help' for commands"
        )


def main(args=None):
    rclpy.init(args=args)
    node = MissionInputCli()
    try:
        print(HELP)
        while rclpy.ok():
            try:
                line = input("mission> ").strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not line:
                continue
            if line.lower() in ("quit", "exit"):
                break
            if line.lower() in ("help", "?"):
                print(HELP)
                continue
            node.pub.publish(String(data=line))
            node.get_logger().info(f"sent: {line!r}")
            # Pump callbacks briefly so the publish actually goes out before
            # the next blocking input().
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
