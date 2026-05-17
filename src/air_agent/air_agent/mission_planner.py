#!/usr/bin/env python3
"""
mission_planner.py
AIR-Agent: Autonomous Indoor Robot with Agentic AI
Component: Agent 1 -- Mission Planner (NL command -> JSON subtask list)
Author: Harshal Shrouti | MSc Intelligent Robotics | University of Galway

Subscribes:
  /mission/command            std_msgs/String  (free-form text command)

Publishes:
  /mission/subtasks           std_msgs/String  (mission JSON)
  /mission/status             std_msgs/String  (latest mission state, 1 Hz)

Two planning back-ends:
  * Rule-based (default, ~use_ollama:=false) -- hard-coded subtask templates
    keyed off the first word of the command. Reliable for the sim demo,
    zero external dependency.
  * Ollama (~use_ollama:=true) -- POSTs to a local Ollama server running
    llama3.1:8b and parses a JSON subtask list out of the response. Used on
    the RB3 in real deployment; here it is unit-tested by setting the flag
    but no Ollama need run.
"""

import json
import re
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


# --------------------------------------------------------------------------- #
# Rule-based mission templates
# --------------------------------------------------------------------------- #
def _scan_template() -> list[dict]:
    """8 x (rotate 45deg + capture+detect) followed by a report."""
    subs = []
    step = 1
    for _ in range(8):
        subs.append({
            "step":   step,
            "action": "rotate",
            "params": {"angle_deg": 45, "speed": 0.6},
            "status": "pending",
        })
        step += 1
        subs.append({
            "step":   step,
            "action": "capture_and_detect",
            "params": {},
            "status": "pending",
        })
        step += 1
    subs.append({
        "step":   step,
        "action": "report",
        "params": {"type": "scan_summary"},
        "status": "pending",
    })
    return subs


def _find_person_template() -> list[dict]:
    """Rotate-scan in 30 deg steps, then navigate toward a person detection."""
    subs = []
    step = 1
    for _ in range(12):  # 360 / 30
        subs.append({
            "step":   step,
            "action": "rotate",
            "params": {"angle_deg": 30, "speed": 0.6},
            "status": "pending",
        })
        step += 1
        subs.append({
            "step":   step,
            "action": "capture_and_detect",
            "params": {},
            "status": "pending",
        })
        step += 1
    subs.append({
        "step":   step,
        "action": "navigate_to_detection",
        "params": {"class": "person", "min_confidence": 0.4},
        "status": "pending",
    })
    step += 1
    subs.append({
        "step":   step,
        "action": "report",
        "params": {"type": "person_found"},
        "status": "pending",
    })
    return subs


def _navigate_template(x: float, y: float) -> list[dict]:
    return [
        {
            "step":   1,
            "action": "navigate_to_goal",
            "params": {"x": float(x), "y": float(y),
                       "tolerance_m": 0.2, "max_speed": 0.4},
            "status": "pending",
        },
        {
            "step":   2,
            "action": "report",
            "params": {"type": "navigation_complete"},
            "status": "pending",
        },
    ]


# --------------------------------------------------------------------------- #
# Rule-based parser
# --------------------------------------------------------------------------- #
def parse_rule_based(command: str) -> tuple[str, list[dict]]:
    """Return (mission_type, subtasks). Raises ValueError on unknown commands."""
    cmd = command.strip().lower()

    # Tokenise (very permissive: any whitespace).
    tokens = [t for t in re.split(r"\s+", cmd) if t]
    if not tokens:
        raise ValueError("empty command")

    head = tokens[0]

    if head == "scan":
        return "scan", _scan_template()

    if head in ("find", "search"):
        # "find person", "find a person", "search for human" ...
        target = "person" if any(t in ("person", "human", "people")
                                 for t in tokens) else "person"
        if target != "person":
            raise ValueError(f"unsupported find target: {target}")
        return "find_person", _find_person_template()

    if head in ("navigate", "goto", "go"):
        # Accept "navigate 2 1.5" / "go to 2 1.5" / "goto x=2 y=1.5"
        nums = re.findall(r"-?\d+(?:\.\d+)?", cmd)
        if len(nums) < 2:
            raise ValueError(
                "navigate needs two numbers, e.g. 'navigate 2 1.5'"
            )
        x, y = float(nums[0]), float(nums[1])
        return "navigate", _navigate_template(x, y)

    raise ValueError(f"unknown mission verb: {head!r}")


# --------------------------------------------------------------------------- #
# Optional Ollama back-end
# --------------------------------------------------------------------------- #
OLLAMA_SYSTEM_PROMPT = """\
You are the planner for a small quadruped indoor robot. Convert the user's
command into a JSON object with two keys:
  "mission_type": one of "scan", "find_person", "navigate", "custom"
  "subtasks":     a list of {"step":N, "action":..., "params":{...}} objects
Available actions: rotate, move_forward, capture_and_detect,
navigate_to_goal, navigate_to_detection, report.
Reply with ONLY the JSON object, no surrounding prose.
"""


def parse_ollama(command: str, host: str, model: str
                 ) -> tuple[str, list[dict]]:
    """Send the command to a local Ollama server and parse the JSON reply."""
    import requests  # local import: only needed when Ollama is enabled
    resp = requests.post(
        f"{host}/api/generate",
        json={
            "model":  model,
            "prompt": command,
            "system": OLLAMA_SYSTEM_PROMPT,
            "format": "json",
            "stream": False,
        },
        timeout=30,
    )
    resp.raise_for_status()
    body = resp.json()
    text = body.get("response", "")
    # The model is asked for JSON only, but be defensive.
    text = text.strip()
    obj = json.loads(text)
    mtype = obj.get("mission_type", "custom")
    subs = obj.get("subtasks", [])
    # Normalise: ensure each subtask has step/status; let action+params pass.
    for i, s in enumerate(subs, start=1):
        s.setdefault("step", i)
        s.setdefault("status", "pending")
    return mtype, subs


# --------------------------------------------------------------------------- #
# Node
# --------------------------------------------------------------------------- #
class MissionPlanner(Node):

    def __init__(self):
        super().__init__("mission_planner")

        self.declare_parameter("use_ollama", False)
        self.declare_parameter("ollama_host",  "http://localhost:11434")
        self.declare_parameter("ollama_model", "llama3.1:8b")

        self.use_ollama   = bool(self.get_parameter("use_ollama").value)
        self.ollama_host  = self.get_parameter("ollama_host").value
        self.ollama_model = self.get_parameter("ollama_model").value

        # State of the most-recently-published mission.
        self.current_mission: Optional[dict] = None
        self._mission_counter = 0

        self.sub_cmd  = self.create_subscription(
            String, "/mission/command", self._on_command, 10,
        )
        self.pub_sub  = self.create_publisher(String, "/mission/subtasks", 10)
        self.pub_stat = self.create_publisher(String, "/mission/status",   10)
        self.create_timer(1.0, self._publish_status)

        self.get_logger().info(
            f"mission_planner ready (use_ollama={self.use_ollama})"
        )

    # ------------------------------------------------------------------ #
    def _on_command(self, msg: String) -> None:
        command = msg.data
        self.get_logger().info(f"received command: {command!r}")

        try:
            if self.use_ollama:
                mtype, subs = parse_ollama(
                    command, self.ollama_host, self.ollama_model,
                )
            else:
                mtype, subs = parse_rule_based(command)
        except Exception as e:
            self.get_logger().warn(f"plan failed: {e}")
            return

        self._mission_counter += 1
        mission_id = f"{mtype}_{self._mission_counter:03d}"
        mission = {
            "mission_id":   mission_id,
            "mission_type": mtype,
            "total_steps":  len(subs),
            "current_step": 0,
            "status":       "pending",
            "subtasks":     subs,
            "issued_at":    time.time(),
        }
        self.current_mission = mission
        self.pub_sub.publish(String(data=json.dumps(mission)))
        self.get_logger().info(
            f"published mission {mission_id}: "
            f"{mtype} with {len(subs)} subtasks"
        )

    # ------------------------------------------------------------------ #
    def _publish_status(self) -> None:
        if self.current_mission is None:
            payload = {"active": False}
        else:
            m = self.current_mission
            payload = {
                "active":       True,
                "mission_id":   m["mission_id"],
                "mission_type": m["mission_type"],
                "total_steps":  m["total_steps"],
                "current_step": m.get("current_step", 0),
                "status":       m.get("status", "pending"),
            }
        self.pub_stat.publish(String(data=json.dumps(payload)))


def main(args=None):
    rclpy.init(args=args)
    node = MissionPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
