#!/usr/bin/env python3
"""
perception_node.py
AIR-Agent: Autonomous Indoor Robot with Agentic AI
Component: Agent 2 -- Perception (YOLO object detection + depth-zone heuristic)
Author: Harshal Shrouti | MSc Intelligent Robotics | University of Galway

Subscribes:
  /camera/image_raw                       sensor_msgs/Image  (BEST_EFFORT QoS)

Publishes:
  /detections                             std_msgs/String    (JSON, ~10 Hz)
  /detections/image_annotated             sensor_msgs/Image  (BGR8)

Behaviour:
  * Loads a YOLO model on startup (yolov10n first, falls back to yolov8n).
  * Runs inference at a fixed rate via a ROS2 timer (default 10 Hz), not on
    every incoming frame -- this prevents queue buildup when inference is
    slower than the camera frame rate.
  * For each detection, classifies a "depth zone" from the bbox/frame area
    ratio (no depth sensor on the XGo):
        > 0.15  CLOSE
        > 0.04  MID
        else    FAR
  * Logs a class summary at INFO level every 5 s; per-frame results stay at
    DEBUG so the console isn't flooded.
"""

import json
import math
import os
import time
from typing import Optional

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge

import cv2


# Depth-zone thresholds for YOLO mode (bbox area / frame area).
DEPTH_CLOSE = 0.15
DEPTH_MID   = 0.04

# Depth-zone thresholds for ground-truth mode (metres from camera).
GT_CLOSE_M = 1.5
GT_MID_M   = 3.5

# Camera offset in base_link frame (matches xgo_robot.urdf.xacro).
# Body x/2 + head x/2 = 0.09 forward; head sits at body z/2 + head z/2 = 0.05 up.
CAM_OFFSET_X = 0.09
CAM_OFFSET_Z = 0.05

# Image dimensions of the simulated camera (matches gazebo_ros_camera plugin).
IMG_W = 640
IMG_H = 480

# Map Gazebo model names to YOLO/COCO-style class strings. Anything not in this
# table (walls, ceiling, ground, the robot itself) is skipped during projection.
GT_MODEL_TO_CLASS = {
    "person_standing": "person",
    "person_walking":  "person",
    "table":           "dining table",
    "chair":           "chair",
    "box_1":           "box",
    "box_2":           "box",
}
GT_PREFIX_TO_CLASS = (
    ("person_", "person"),
    ("chair_",  "chair"),
    ("table_",  "dining table"),
    ("box_",    "box"),
)
GT_SKIP_EXACT  = {"xgo_robot", "ground_plane", "room_ceiling"}
GT_SKIP_PREFIX = ("wall_",)


class PerceptionNode(Node):
    def __init__(self):
        super().__init__("perception_node")

        # Parameters
        self.declare_parameter("confidence_threshold", 0.40)
        self.declare_parameter("inference_rate_hz",   10.0)
        self.declare_parameter("model_name",          "yolov10n.pt")
        self.declare_parameter("fallback_model",      "yolov8n.pt")
        self.declare_parameter("frame_id",            "camera_link")
        self.declare_parameter("publish_annotated",    True)
        # Sim-only: bypass YOLO and synthesise detections from /model_states.
        # Real-robot deployments leave this false so YOLO runs normally.
        self.declare_parameter("use_gazebo_ground_truth", False)
        self.declare_parameter("gt_max_range_m",          8.0)
        self.declare_parameter("gt_horizontal_fov_deg",   60.0)

        self.conf_thresh = float(self.get_parameter("confidence_threshold").value)
        self.rate_hz     = float(self.get_parameter("inference_rate_hz").value)
        self.model_name  = self.get_parameter("model_name").value
        self.fallback    = self.get_parameter("fallback_model").value
        self.frame_id    = self.get_parameter("frame_id").value
        self.publish_ann = bool(self.get_parameter("publish_annotated").value)
        self.use_gt      = bool(self.get_parameter("use_gazebo_ground_truth").value)
        self.gt_range_m  = float(self.get_parameter("gt_max_range_m").value)
        self.gt_fov_deg  = float(self.get_parameter("gt_horizontal_fov_deg").value)

        self.bridge = CvBridge()
        self._latest_frame: Optional[np.ndarray] = None
        self._frame_count = 0
        self._class_counter: dict[str, int] = {}
        self._last_log_t = time.time()

        # ROS plumbing
        self.sub_image = self.create_subscription(
            Image, "/camera/image_raw", self._on_image, qos_profile_sensor_data,
        )
        self.pub_det = self.create_publisher(String, "/detections", 10)
        self.pub_ann = self.create_publisher(
            Image, "/detections/image_annotated", 10,
        )

        # Load the YOLO model unless we're running in ground-truth mode (sim).
        # In ground-truth mode the model is never used, so skip the (slow,
        # internet-dependent) weight download entirely.
        self.model = None
        if self.use_gt:
            self.model_name_used = "SIM_GROUND_TRUTH"
            self._gt_states = None
            from gazebo_msgs.msg import ModelStates  # local: optional dep
            self.sub_gt = self.create_subscription(
                ModelStates, "/model_states",
                self._on_model_states, 10,
            )
        else:
            self._load_model()

        # Inference timer fires at rate_hz regardless of how fast frames arrive.
        period = 1.0 / max(self.rate_hz, 0.1)
        self.timer = self.create_timer(period, self._on_tick)

        self.get_logger().info(
            f"perception_node ready (model={self.model_name_used}, "
            f"conf={self.conf_thresh}, rate={self.rate_hz} Hz, "
            f"gt={self.use_gt})"
        )

    # ------------------------------------------------------------------ #
    # Model loading
    # ------------------------------------------------------------------ #
    def _load_model(self) -> None:
        from ultralytics import YOLO  # local import: heavy module
        for candidate in (self.model_name, self.fallback):
            try:
                self.get_logger().info(f"Loading YOLO weights: {candidate}")
                self.model = YOLO(candidate)
                self.model_name_used = candidate
                return
            except Exception as e:  # download fail / unknown model / etc.
                self.get_logger().warn(
                    f"Could not load {candidate}: {e}. Trying fallback..."
                )
        raise RuntimeError(
            "Failed to load any YOLO model. Check internet for first-time "
            "weight download, or pre-place a .pt file in the working dir."
        )

    # ------------------------------------------------------------------ #
    # Callbacks
    # ------------------------------------------------------------------ #
    def _on_image(self, msg: Image) -> None:
        try:
            # /camera/image_raw arrives as rgb8 from the Gazebo camera plugin.
            # cv_bridge converts to a numpy array; we keep BGR internally for
            # OpenCV / YOLO compatibility.
            self._latest_frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding="bgr8",
            )
        except Exception as e:
            self.get_logger().warn(f"cv_bridge conversion failed: {e}")

    def _on_model_states(self, msg) -> None:
        # Stash the latest ModelStates; processed each tick. ModelStates ticks
        # at ~1 kHz from Gazebo, so just keep the freshest sample.
        self._gt_states = msg

    def _on_tick(self) -> None:
        if self.use_gt:
            self._tick_ground_truth()
        else:
            self._tick_yolo()

    def _tick_yolo(self) -> None:
        frame = self._latest_frame
        if frame is None or self.model is None:
            return

        h, w = frame.shape[:2]
        frame_area = float(h * w)

        # Run YOLO. verbose=False suppresses ultralytics' own per-frame logs.
        try:
            results = self.model(frame, conf=self.conf_thresh, verbose=False)
        except Exception as e:
            self.get_logger().warn(f"YOLO inference failed: {e}")
            return

        detections = []
        annotated = frame.copy() if self.publish_ann else None
        names = self.model.names  # id -> class string

        for r in results:
            if r.boxes is None:
                continue
            for box in r.boxes:
                xyxy = box.xyxy[0].cpu().numpy().tolist()
                x1, y1, x2, y2 = (float(v) for v in xyxy)
                cls_id = int(box.cls[0].item())
                conf   = float(box.conf[0].item())
                cls    = names.get(cls_id, str(cls_id))

                bbox_area = max(0.0, (x2 - x1)) * max(0.0, (y2 - y1))
                ratio = bbox_area / frame_area if frame_area > 0 else 0.0
                if   ratio > DEPTH_CLOSE: zone = "CLOSE"
                elif ratio > DEPTH_MID:   zone = "MID"
                else:                     zone = "FAR"

                detections.append({
                    "class":       cls,
                    "confidence":  round(conf, 3),
                    "bbox":        [round(x1, 1), round(y1, 1),
                                    round(x2, 1), round(y2, 1)],
                    "depth_zone":  zone,
                })

                self._class_counter[cls] = self._class_counter.get(cls, 0) + 1

                if annotated is not None:
                    color = (0, 200, 0) if zone == "CLOSE" else \
                            (0, 200, 200) if zone == "MID" else (200, 200, 0)
                    cv2.rectangle(
                        annotated, (int(x1), int(y1)), (int(x2), int(y2)),
                        color, 2,
                    )
                    label = f"{cls} {conf:.2f} [{zone}]"
                    cv2.putText(
                        annotated, label, (int(x1), max(int(y1) - 5, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA,
                    )

        # Publish detection JSON
        payload = {
            "timestamp": self.get_clock().now().nanoseconds * 1e-9,
            "detections": detections,
            "frame_id": self.frame_id,
        }
        self.pub_det.publish(String(data=json.dumps(payload)))

        # Publish annotated image
        if annotated is not None:
            try:
                ann_msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
                ann_msg.header.stamp = self.get_clock().now().to_msg()
                ann_msg.header.frame_id = self.frame_id
                self.pub_ann.publish(ann_msg)
            except Exception as e:
                self.get_logger().warn(f"annotated image publish failed: {e}")

        # 5 s class-summary log
        self._frame_count += 1
        now = time.time()
        if now - self._last_log_t >= 5.0:
            if self._class_counter:
                summary = ", ".join(
                    f"{k}:{v}" for k, v in sorted(self._class_counter.items())
                )
                self.get_logger().info(
                    f"{self._frame_count} frames, classes seen: {summary}"
                )
            else:
                self.get_logger().info(
                    f"{self._frame_count} frames, no detections yet"
                )
            self._class_counter.clear()
            self._frame_count = 0
            self._last_log_t = now

    # ------------------------------------------------------------------ #
    # Sim ground-truth pseudo-perception
    # ------------------------------------------------------------------ #
    @staticmethod
    def _class_from_model(name: str) -> Optional[str]:
        if name in GT_SKIP_EXACT:
            return None
        for p in GT_SKIP_PREFIX:
            if name.startswith(p):
                return None
        if name in GT_MODEL_TO_CLASS:
            return GT_MODEL_TO_CLASS[name]
        for prefix, cls in GT_PREFIX_TO_CLASS:
            if name.startswith(prefix):
                return cls
        return None

    def _tick_ground_truth(self) -> None:
        if self._gt_states is None:
            return

        # Locate the robot in the ModelStates list to derive camera pose.
        try:
            rid = self._gt_states.name.index("xgo_robot")
        except ValueError:
            return
        rp = self._gt_states.pose[rid].position
        rq = self._gt_states.pose[rid].orientation
        # Yaw from quaternion (z-axis rotation only; pitch/roll ignored).
        yaw = math.atan2(
            2.0 * (rq.w * rq.z + rq.x * rq.y),
            1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z),
        )
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)

        cam_x = rp.x + CAM_OFFSET_X * cos_y
        cam_y = rp.y + CAM_OFFSET_X * sin_y
        # cam_z unused for 2D projection but kept for future depth math.
        # cam_z = rp.z + CAM_OFFSET_Z

        half_fov_rad = math.radians(self.gt_fov_deg) * 0.5
        half_fov_cos = math.cos(half_fov_rad)
        sin_half_fov = math.sin(half_fov_rad)

        detections = []
        for i, name in enumerate(self._gt_states.name):
            cls = self._class_from_model(name)
            if cls is None:
                continue
            mp = self._gt_states.pose[i].position
            dx = mp.x - cam_x
            dy = mp.y - cam_y
            dist = math.hypot(dx, dy)
            if dist < 0.05 or dist > self.gt_range_m:
                continue

            # Forward = (cos_y, sin_y). Right (in camera frame) = (sin_y, -cos_y).
            fwd_dot  = dx * cos_y + dy * sin_y          # along optical axis
            right_dot = dx * sin_y - dy * cos_y         # +ve means right of axis
            if fwd_dot <= 0:
                continue
            cos_angle = fwd_dot / dist
            if cos_angle < half_fov_cos:
                continue

            zone = ("CLOSE" if dist < GT_CLOSE_M
                    else "MID" if dist < GT_MID_M else "FAR")

            # Synthesize a bbox: centre x from the angle off-axis, size shrinks
            # with distance. Numbers are chosen to look reasonable on a
            # 640x480 frame; downstream code only uses class + depth_zone.
            sin_off = right_dot / dist
            cx = int(IMG_W * 0.5 + (sin_off / sin_half_fov) * IMG_W * 0.5)
            bbox_w = max(40.0, min(IMG_W * 0.9, 240.0 / max(dist, 0.5)))
            bbox_h = max(60.0, min(IMG_H * 0.9, 360.0 / max(dist, 0.5)))
            cy = int(IMG_H * 0.55)  # slightly below image center for floor objects

            x1 = max(0.0, cx - bbox_w * 0.5)
            x2 = min(float(IMG_W), cx + bbox_w * 0.5)
            y1 = max(0.0, cy - bbox_h * 0.5)
            y2 = min(float(IMG_H), cy + bbox_h * 0.5)

            detections.append({
                "class":      cls,
                "confidence": 1.0,        # ground truth - max confidence
                "bbox":       [round(x1, 1), round(y1, 1),
                               round(x2, 1), round(y2, 1)],
                "depth_zone": zone,
                "distance_m": round(dist, 3),  # bonus field GT mode only
                "model":      name,
            })
            self._class_counter[cls] = self._class_counter.get(cls, 0) + 1

        payload = {
            "timestamp":  self.get_clock().now().nanoseconds * 1e-9,
            "detections": detections,
            "frame_id":   self.frame_id,
            "source":     "sim_ground_truth",
        }
        self.pub_det.publish(String(data=json.dumps(payload)))

        # Annotated image: overlay synthetic boxes on the latest camera frame.
        frame = self._latest_frame
        if self.publish_ann and frame is not None:
            annotated = frame.copy()
            for d in detections:
                x1, y1, x2, y2 = (int(v) for v in d["bbox"])
                color = ((0, 200, 0)   if d["depth_zone"] == "CLOSE"
                         else (0, 200, 200) if d["depth_zone"] == "MID"
                         else (200, 200, 0))
                cv2.rectangle(annotated, (x1, y1), (x2, y2), color, 2)
                label = f"{d['class']} {d['distance_m']}m [{d['depth_zone']}]"
                cv2.putText(annotated, label, (x1, max(y1 - 5, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
            try:
                ann_msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
                ann_msg.header.stamp = self.get_clock().now().to_msg()
                ann_msg.header.frame_id = self.frame_id
                self.pub_ann.publish(ann_msg)
            except Exception as e:
                self.get_logger().warn(f"annotated image publish failed: {e}")

        # 5 s summary log (reuses YOLO-mode counter).
        self._frame_count += 1
        now = time.time()
        if now - self._last_log_t >= 5.0:
            if self._class_counter:
                summary = ", ".join(
                    f"{k}:{v}" for k, v in sorted(self._class_counter.items())
                )
                self.get_logger().info(
                    f"[GT] {self._frame_count} ticks, classes seen: {summary}"
                )
            else:
                self.get_logger().info(
                    f"[GT] {self._frame_count} ticks, no models in FOV"
                )
            self._class_counter.clear()
            self._frame_count = 0
            self._last_log_t = now


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
