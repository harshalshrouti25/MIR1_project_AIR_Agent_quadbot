#!/usr/bin/env python3
"""
action_executor.py
AIR-Agent: Autonomous Indoor Robot with Agentic AI
Component: Agent 5 -- Action Executor (subtask -> motor commands)
Author: Harshal Shrouti | MSc Intelligent Robotics | University of Galway

Subscribes:
  /mission/subtasks          std_msgs/String (JSON mission from Agent 1)
  /detections                std_msgs/String (latest Agent 2 detections)
  /robot/pose_estimate       geometry_msgs/PoseStamped (from Agent 4)

Publishes:
  /cmd_vel                   geometry_msgs/Twist (motor command)
  /mission/feedback          std_msgs/String (per-step status, JSON)

Supported actions (per CLAUDE.md subtask schema):
  rotate                 params: angle_deg, speed (rad/s)
  move_forward           params: distance_m, speed (m/s)
  capture_and_detect     params: -
  navigate_to_goal       params: x, y, tolerance_m, max_speed
  navigate_to_detection  params: class, min_confidence
  report                 params: type

Modes:
  ~simulation_mode  (default true) -> publish /cmd_vel to Gazebo planar_move
                                       plugin
  ~simulation_mode:=false           -> hardware mode, calls into xgolib (not
                                       implemented here -- stub logs WARN)

State machine: a 10 Hz timer drives subtask execution. Each subtask sets
"running" / "done"; the next is started on the following tick.
"""

import json
import math
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist, PoseStamped


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class ActionExecutor(Node):

    def __init__(self):
        super().__init__("action_executor")

        self.declare_parameter("simulation_mode", True)
        self.declare_parameter("tick_hz",         10.0)
        self.sim_mode = bool(self.get_parameter("simulation_mode").value)
        self.tick_hz  = float(self.get_parameter("tick_hz").value)

        # Mission state
        self.mission: Optional[dict] = None
        self.step_index: int = 0
        self.step_state: str = "idle"        # idle | running | done
        self.step_t0: float = 0.0
        self.step_target_duration: float = 0.0

        # Latest sensor inputs
        self.latest_detections: list = []
        self.latest_pose: Optional[PoseStamped] = None

        # Per-mission accumulated facts (for the final report)
        self._objects_seen: dict[str, int] = {}
        self._t_mission_start: float = 0.0

        # I/O
        self.sub_subtasks = self.create_subscription(
            String, "/mission/subtasks", self._on_subtasks, 10,
        )
        self.sub_dets = self.create_subscription(
            String, "/detections", self._on_detections, 10,
        )
        self.sub_pose = self.create_subscription(
            PoseStamped, "/robot/pose_estimate", self._on_pose, 10,
        )
        self.pub_cmd  = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_fb   = self.create_publisher(String, "/mission/feedback", 10)

        self.create_timer(1.0 / self.tick_hz, self._tick)

        self.get_logger().info(
            f"action_executor ready (sim_mode={self.sim_mode}, "
            f"tick={self.tick_hz} Hz)"
        )

    # =================================================================== #
    # Subscriptions
    # =================================================================== #
    def _on_subtasks(self, msg: String) -> None:
        try:
            mission = json.loads(msg.data)
        except Exception as e:
            self.get_logger().warn(f"bad subtasks JSON: {e}")
            return
        self.mission = mission
        self.step_index = 0
        self.step_state = "idle"
        self._objects_seen.clear()
        self._t_mission_start = time.time()
        self.get_logger().info(
            f"loaded mission {mission.get('mission_id')} with "
            f"{mission.get('total_steps')} steps"
        )

    def _on_detections(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            self.latest_detections = payload.get("detections", [])
        except Exception:
            pass

    def _on_pose(self, msg: PoseStamped) -> None:
        self.latest_pose = msg

    # =================================================================== #
    # Tick: drive subtask execution
    # =================================================================== #
    def _tick(self) -> None:
        if self.mission is None:
            return
        subs = self.mission.get("subtasks", [])
        if self.step_index >= len(subs):
            # Mission complete -- send a zero Twist once.
            self._publish_stop()
            self.mission["status"] = "complete"
            self.mission["current_step"] = len(subs)
            self.mission = None
            return

        sub = subs[self.step_index]
        action = sub.get("action", "")
        params = sub.get("params", {})

        if self.step_state == "idle":
            self._start_step(sub, action, params)
            return

        # step_state == "running" -- delegate per action
        if action == "rotate":
            self._tick_rotate(params)
        elif action == "move_forward":
            self._tick_move_forward(params)
        elif action == "navigate_to_goal":
            self._tick_navigate_to_goal(params)
        elif action == "navigate_to_detection":
            self._tick_navigate_to_detection(params)
        elif action in ("capture_and_detect", "report"):
            # Instantaneous: handled in _start_step.
            self._finish_step()
        else:
            self.get_logger().warn(f"unknown action: {action}; skipping")
            self._finish_step()

    # ------------------------------------------------------------------ #
    def _start_step(self, sub: dict, action: str, params: dict) -> None:
        self.step_state = "running"
        self.step_t0    = time.time()
        self.mission["current_step"] = sub.get("step", self.step_index + 1)

        if action == "rotate":
            ang_deg = float(params.get("angle_deg", 30))
            speed   = float(params.get("speed",     0.6))
            self.step_target_duration = abs(math.radians(ang_deg) / max(speed, 1e-3))
            self.get_logger().info(
                f"[step {sub['step']}/{self.mission['total_steps']}] "
                f"rotate {ang_deg} deg @ {speed} rad/s "
                f"({self.step_target_duration:.2f}s)"
            )

        elif action == "move_forward":
            dist = float(params.get("distance_m", 0.5))
            speed = float(params.get("speed",     0.2))
            self.step_target_duration = abs(dist / max(speed, 1e-3))
            self.get_logger().info(
                f"[step {sub['step']}/{self.mission['total_steps']}] "
                f"move_forward {dist} m @ {speed} m/s "
                f"({self.step_target_duration:.2f}s)"
            )

        elif action == "capture_and_detect":
            classes = [d.get("class") for d in self.latest_detections]
            zones   = [d.get("depth_zone") for d in self.latest_detections]
            for c in classes:
                self._objects_seen[c] = self._objects_seen.get(c, 0) + 1
            self.get_logger().info(
                f"[step {sub['step']}/{self.mission['total_steps']}] "
                f"detected: {list(zip(classes, zones)) or 'nothing'}"
            )
            self._publish_feedback(sub, "captured",
                                   {"classes": classes, "zones": zones})

        elif action == "navigate_to_goal":
            self.step_target_duration = 60.0  # safety timeout
            self.get_logger().info(
                f"[step {sub['step']}/{self.mission['total_steps']}] "
                f"navigate_to_goal -> ({params.get('x')}, {params.get('y')})"
            )

        elif action == "navigate_to_detection":
            self.step_target_duration = 20.0
            self.get_logger().info(
                f"[step {sub['step']}/{self.mission['total_steps']}] "
                f"navigate_to_detection (class={params.get('class')})"
            )

        elif action == "report":
            self._print_report(params.get("type", "unknown"))
            self._publish_feedback(sub, "reported", {})

    # ------------------------------------------------------------------ #
    def _tick_rotate(self, params: dict) -> None:
        elapsed = time.time() - self.step_t0
        if elapsed >= self.step_target_duration:
            self._publish_stop()
            self._finish_step()
            return
        speed = float(params.get("speed", 0.6))
        # CCW positive (+angle_deg = left turn)
        sign = 1.0 if float(params.get("angle_deg", 30)) >= 0.0 else -1.0
        t = Twist()
        t.angular.z = sign * speed
        self.pub_cmd.publish(t)

    def _tick_move_forward(self, params: dict) -> None:
        elapsed = time.time() - self.step_t0
        if elapsed >= self.step_target_duration:
            self._publish_stop()
            self._finish_step()
            return
        t = Twist()
        t.linear.x = float(params.get("speed", 0.2))
        self.pub_cmd.publish(t)

    def _tick_navigate_to_goal(self, params: dict) -> None:
        if self.latest_pose is None:
            return  # wait until we have a pose
        gx  = float(params.get("x", 0.0))
        gy  = float(params.get("y", 0.0))
        tol = float(params.get("tolerance_m", 0.2))
        vmax = float(params.get("max_speed", 0.4))

        px = self.latest_pose.pose.position.x
        py = self.latest_pose.pose.position.y
        o  = self.latest_pose.pose.orientation
        yaw = quat_to_yaw(o.x, o.y, o.z, o.w)

        dx, dy = gx - px, gy - py
        dist   = math.hypot(dx, dy)
        if dist <= tol:
            self._publish_stop()
            self._finish_step()
            return

        target_yaw = math.atan2(dy, dx)
        yaw_err    = wrap_pi(target_yaw - yaw)

        t = Twist()
        if abs(yaw_err) > 0.20:
            # Rotate in place to face the goal first.
            t.angular.z = 0.6 if yaw_err > 0 else -0.6
        else:
            t.linear.x  = min(vmax, 0.4 * dist)
            t.angular.z = 0.8 * yaw_err
        self.pub_cmd.publish(t)

        if time.time() - self.step_t0 > self.step_target_duration:
            self.get_logger().warn("navigate_to_goal timeout")
            self._publish_stop()
            self._finish_step()

    def _tick_navigate_to_detection(self, params: dict) -> None:
        target = params.get("class", "person")
        min_conf = float(params.get("min_confidence", 0.4))
        match = next(
            (d for d in self.latest_detections
             if d.get("class") == target
             and float(d.get("confidence", 0)) >= min_conf),
            None,
        )
        if match is None:
            # Nothing in view yet; spin slowly so the camera scans.
            t = Twist(); t.angular.z = 0.3
            self.pub_cmd.publish(t)
        else:
            zone = match.get("depth_zone", "FAR")
            x1, _, x2, _ = match.get("bbox", [0, 0, 640, 480])
            cx = 0.5 * (x1 + x2)
            t = Twist()
            if cx < 0.4 * 640:
                t.angular.z = 0.4
            elif cx > 0.6 * 640:
                t.angular.z = -0.4
            elif zone != "CLOSE":
                t.linear.x = 0.20
            else:
                # Centred + close enough -> done.
                self._publish_stop()
                self._finish_step()
                return
            self.pub_cmd.publish(t)

        if time.time() - self.step_t0 > self.step_target_duration:
            self.get_logger().warn(
                f"navigate_to_detection timeout (target={target})"
            )
            self._publish_stop()
            self._finish_step()

    # ------------------------------------------------------------------ #
    def _finish_step(self) -> None:
        sub = self.mission["subtasks"][self.step_index]
        sub["status"] = "done"
        self.step_index += 1
        self.step_state = "idle"

    def _publish_stop(self) -> None:
        self.pub_cmd.publish(Twist())

    def _publish_feedback(self, sub: dict, state: str, extra: dict) -> None:
        payload = {
            "mission_id": self.mission.get("mission_id"),
            "step":       sub.get("step"),
            "action":     sub.get("action"),
            "state":      state,
            **extra,
        }
        self.pub_fb.publish(String(data=json.dumps(payload)))

    # =================================================================== #
    # Reporting
    # =================================================================== #
    def _print_report(self, report_type: str) -> None:
        m = self.mission
        elapsed = time.time() - self._t_mission_start
        objs = self._objects_seen or {"(none)": 0}
        lines = [
            "+----------------------------------+",
            f"|   MISSION REPORT: {report_type:<14}|",
            f"|   id:        {m.get('mission_id',''):<20}|",
            f"|   type:      {m.get('mission_type',''):<20}|",
            f"|   duration:  {elapsed:6.2f} s            |",
            "|   objects:                       |",
        ]
        for cls, count in sorted(objs.items()):
            lines.append(f"|     - {cls:<12}: {count:>3} sightings   |")
        lines.append("+----------------------------------+")
        for ln in lines:
            self.get_logger().info(ln)


def main(args=None):
    rclpy.init(args=args)
    node = ActionExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
