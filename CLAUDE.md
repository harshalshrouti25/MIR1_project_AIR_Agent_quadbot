# CLAUDE.md — AIR-Agent Simulation Workspace
# Autonomous Indoor Robot with Agentic AI
# Author: Harshal Shrouti | MSc Intelligent Robotics | University of Galway
# Supervisor: Liam Kilmartin
# Claude Code Instruction File — Read this entire file before executing anything.

---

## ⚠️ CRITICAL RULES — READ FIRST

1. **Read this entire file before writing a single line of code.**
2. **Execute ONE PHASE at a time.** After completing each phase, print a clear `✅ PHASE X COMPLETE` summary and STOP. Wait for the user to say "continue" before proceeding.
3. **Never skip a verification step.** Every phase has a VERIFY section — run it before marking the phase complete.
4. **Python only.** No C++ nodes unless explicitly stated.
5. **Prefer minimal, working code** over complex incomplete code. Get each phase running before adding features.
6. **If a package or dependency fails to install, report it immediately** with the exact error — do not silently work around it.
7. **All ROS2 nodes must be runnable individually** before being integrated into a launch file.
8. **Comment every file** explaining what it does and why — this is thesis research code.

---

## PROJECT OVERVIEW

### What AIR-Agent Is
AIR-Agent is an MSc thesis project building a **low-cost autonomous indoor robot** that executes high-level mission commands (room scanning, human search, guided navigation) using an **agentic AI framework** with multi-modal sensor fusion. The robot operates without GPS, cloud computing, or external tracking systems.

### The Core Thesis Contribution
The novel contribution is the **agentic decision-making layer** — the robot reasons about its environment and decomposes natural language commands into executable subtasks, rather than following pre-programmed paths. Sensor fusion feeds rich environmental context into the agent's reasoning loop.

### Platform (Post-Supervisor-Pivot)
- **Robot:** micro:bit XGo Robot Kit V2 (quadruped, dog-like)
- **Compute:** Qualcomm RB3 (remote, same WiFi LAN) — not yet available; simulation first
- **Dev machine:** Ubuntu 22.04.5 LTS
- **Middleware:** ROS2 Humble
- **Simulation:** Gazebo Classic (Gazebo 11) — compatible with ROS2 Humble
- **Language:** Python (preferred throughout)

### Existing Repository Context
The user has an existing ROS2 Humble workspace at:
`https://github.com/harshalshrouti25/Quadruped-bot_Robotic-control-and-navigation`

This repo contains:
- `xgolib.py` — XGo Python control library (reference implementation)
- `xgolite_bt.py` — BLE communication prototype
- `src/xgo_ros/` — ROS2 package with `xgo_bt_node.py` (BLE controller), `imu_to_odom_node.py`
- `src/apriltag_workspace/` — AprilTag-based workspace boundary detection
- `src/xgolite_nav/` — Localisation and navigation package (skeleton)
- `cyclonedds.xml` — CycloneDDS RMW config for ROS2
- `docker-compose.yml` + `Dockerfile` — Docker-first workflow (Humble base)

**The simulation workspace builds ON TOP of this existing repo.** Clone it first, then extend it.

---

## SYSTEM ARCHITECTURE

### Full Multi-Agent Architecture

```
┌─────────────────────────────────────────────────────────────────────┐
│                     TEXT INPUT (Terminal)                           │
│              e.g., "scan this room" / "find a person"               │
└──────────────────────────┬──────────────────────────────────────────┘
                           │
                           ▼
┌──────────────────────────────────────────────────────┐
│  AGENT 1: Mission Planner                            │
│  Model: Ollama + LLaMA 3.1 8B (local, on RB3)       │
│  Input:  Natural language command (text string)      │
│  Output: JSON subtask list with ordered actions      │
│  ROS2:   Publishes to /mission/subtasks (String)     │
│  File:   src/air_agent/air_agent/mission_planner.py  │
└──────────┬───────────────┬──────────────────────────┘
           │               │
     ┌─────▼──────┐  ┌─────▼──────────────────────────┐
     │  AGENT 2   │  │          AGENT 4                │
     │ Perception │  │       Sensor Fusion             │
     │            │  │                                 │
     │ YOLOv10n   │  │ Inputs: /camera/image_raw       │
     │ + MiDaS    │  │         /imu/data               │
     │ detection  │  │         /scan (lidar)           │
     │            │  │         /ultrasound/range       │
     │ Publishes: │  │ Output: /map/occupancy_grid     │
     │/detections │  │         /robot/pose_estimate    │
     │/depth_zones│  │                                 │
     │            │  │ File: sensor_fusion_node.py     │
     │ File:      │  └─────────────┬───────────────────┘
     │perception  │                │
     │_node.py    │                │
     └─────┬──────┘                │
           │                       │
           └──────────┬────────────┘
                      │
           ┌──────────▼─────────────────┐
           │  AGENT 3: Navigation       │
           │  ROS2 Nav2 stack           │
           │  Input:  /mission/subtasks │
           │          /map/occupancy_grid│
           │          /robot/pose       │
           │  Output: /cmd_vel          │
           │  File:   nav_coordinator.py│
           └──────────┬─────────────────┘
                      │
           ┌──────────▼─────────────────┐
           │  AGENT 5: Action Executor  │
           │  XGo Python SDK bridge     │
           │  Input:  /cmd_vel          │
           │          /mission/subtasks │
           │  Output: XGo motor calls   │
           │          (BLE in real HW,  │
           │           Gazebo in sim)   │
           │  File:   action_executor.py│
           └──────────┬─────────────────┘
                      │
           ┌──────────▼─────────────────┐
           │  XGo Quadruped Robot        │
           │  (Gazebo simulation / real) │
           └─────────────────────────────┘
```

### ROS2 Topic Map

| Topic | Type | Publisher | Subscriber |
|-------|------|-----------|------------|
| `/camera/image_raw` | `sensor_msgs/Image` | Gazebo camera plugin | Agent 2 (Perception) |
| `/imu/data` | `sensor_msgs/Imu` | Gazebo IMU plugin | Agent 4 (Fusion) |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo LIDAR plugin | Agent 4 (Fusion) |
| `/ultrasound/range` | `sensor_msgs/Range` | Gazebo sonar plugin | Agent 4 (Fusion) |
| `/mission/command` | `std_msgs/String` | CLI input node | Agent 1 (Planner) |
| `/mission/subtasks` | `std_msgs/String` (JSON) | Agent 1 | Agents 3, 5 |
| `/detections` | `std_msgs/String` (JSON) | Agent 2 | Agent 1, logs |
| `/depth_zones` | `std_msgs/String` (JSON) | Agent 2 | Agent 4 |
| `/map/occupancy_grid` | `nav_msgs/OccupancyGrid` | Agent 4 | Agent 3 |
| `/robot/pose_estimate` | `geometry_msgs/PoseStamped` | Agent 4 | Agent 3 |
| `/cmd_vel` | `geometry_msgs/Twist` | Agent 3 | Agent 5 |
| `/joint_states` | `sensor_msgs/JointState` | XGo BLE node | Monitoring |
| `/odom` | `nav_msgs/Odometry` | XGo BLE node / Gazebo | Agent 4 |

---

## WORKSPACE STRUCTURE TO BUILD

```
~/air_agent_ws/
├── CLAUDE.md                          ← This file (copy here)
├── src/
│   ├── xgo_description/               ← PHASE 1: URDF + Gazebo model
│   │   ├── package.xml
│   │   ├── CMakeLists.txt
│   │   ├── urdf/
│   │   │   └── xgo_robot.urdf.xacro   ← XGo quadruped URDF
│   │   ├── meshes/                    ← Simple box meshes (no STL needed)
│   │   └── launch/
│   │       └── display.launch.py      ← Spawn in Gazebo
│   │
│   ├── xgo_gazebo/                    ← PHASE 2: Sensor plugins + world
│   │   ├── package.xml
│   │   ├── CMakeLists.txt
│   │   ├── worlds/
│   │   │   └── indoor_room.world      ← Single indoor room world
│   │   ├── config/
│   │   │   └── gazebo_ros_params.yaml
│   │   └── launch/
│   │       └── sim.launch.py          ← Full simulation launch
│   │
│   ├── air_agent/                     ← PHASES 3-5: All agent nodes
│   │   ├── package.xml
│   │   ├── setup.py
│   │   ├── air_agent/
│   │   │   ├── __init__.py
│   │   │   ├── mission_planner.py     ← Agent 1
│   │   │   ├── perception_node.py     ← Agent 2
│   │   │   ├── nav_coordinator.py     ← Agent 3
│   │   │   ├── sensor_fusion_node.py  ← Agent 4
│   │   │   ├── action_executor.py     ← Agent 5
│   │   │   └── mission_input_cli.py   ← Text input interface
│   │   ├── config/
│   │   │   └── agent_params.yaml
│   │   └── launch/
│   │       ├── agents.launch.py       ← All agents together
│   │       └── full_system.launch.py  ← Sim + agents
│   │
│   └── xgo_ros/                       ← FROM EXISTING REPO (clone, do not recreate)
│       └── (existing BLE node, etc.)
│
├── cyclonedds.xml                     ← FROM EXISTING REPO
└── install/  build/  log/             ← colcon build output
```

---

## PHASE 0 — Environment Setup & Repository Clone

### Objective
Install all required system dependencies, clone the existing repo, and verify the base environment.

### Steps

```bash
# Step 0.1 — Update system
sudo apt update && sudo apt upgrade -y

# Step 0.2 — Install ROS2 Humble (if not already installed)
# Check first:
ros2 --version
# If not found, install:
sudo apt install -y software-properties-common curl
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) \
  signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu jammy main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions python3-rosdep
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc

# Step 0.3 — Install Gazebo Classic (Gazebo 11)
sudo apt install -y ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-joint-state-publisher-gui ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-nav2-bringup \
  ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager \
  ros-humble-slam-toolbox ros-humble-teleop-twist-keyboard

# Step 0.4 — Install Python dependencies
pip3 install ultralytics opencv-python-headless numpy \
  requests ollama torch torchvision --break-system-packages 2>/dev/null || \
  pip3 install ultralytics opencv-python-headless numpy requests ollama

# Step 0.5 — Create workspace
mkdir -p ~/air_agent_ws/src
cd ~/air_agent_ws

# Step 0.6 — Clone existing repo into src/
cd ~/air_agent_ws/src
git clone https://github.com/harshalshrouti25/Quadruped-bot_Robotic-control-and-navigation.git xgo_existing
# Copy useful files to workspace root
cp xgo_existing/cyclonedds.xml ~/air_agent_ws/
cp xgo_existing/xgolib.py ~/air_agent_ws/src/
# NOTE: We reference xgolib.py from action_executor.py later

# Step 0.7 — Set CycloneDDS as RMW
echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> ~/.bashrc
echo 'export CYCLONEDDS_URI=~/air_agent_ws/cyclonedds.xml' >> ~/.bashrc
sudo apt install -y ros-humble-rmw-cyclonedds-cpp
source ~/.bashrc

# Step 0.8 — Initialize rosdep
sudo rosdep init 2>/dev/null || true
rosdep update
```

### VERIFY Phase 0
Run these commands and confirm all pass:
```bash
ros2 --version          # must show humble
gazebo --version        # must show 11.x
python3 -c "import ultralytics; print('ultralytics ok')"
python3 -c "import cv2; print('opencv ok')"
ls ~/air_agent_ws/src/xgo_existing/xgolib.py  # must exist
```

**Print output of all verify commands.**
**✅ STOP after Phase 0 — report results and wait for "continue".**

---

## PHASE 1 — XGo URDF Model + Gazebo Spawn

### Objective
Create a simplified but visually recognisable XGo V2 quadruped URDF model and spawn it in an empty Gazebo world. The robot should have: a rectangular body, four legs (each with 3 links: upper leg, lower leg, foot), a head/neck section, and a small arm/gripper stub at the front.

### XGo V2 Physical Dimensions (approximate, use these exactly)
- Body: 18cm long × 12cm wide × 6cm tall
- Leg upper link: 8cm
- Leg lower link: 8cm  
- Foot: 2cm sphere
- Head: 5cm × 5cm × 4cm box on top-front
- Arm stub: 8cm extending from front

### URDF Requirements
1. Create `~/air_agent_ws/src/xgo_description/` package
2. URDF must use **xacro** macros — define one leg macro and instantiate it 4 times (FL, FR, RL, RR)
3. Use simple **box and cylinder geometries** — no mesh files needed for simulation
4. Add **Gazebo material colors**: body = dark grey, legs = black, head = silver
5. Include the following joints:
   - `base_link` (fixed world joint)
   - 4× `hip_joint` (continuous, revolute)
   - 4× `knee_joint` (continuous, revolute)  
   - 4× `foot_joint` (fixed)
   - `head_joint` (fixed)
   - `arm_base_joint` (revolute, for future arm control)
6. Add `<gazebo>` tags for each link with appropriate friction coefficients

### Sensor Attachment Points (add as fixed joints, plugins in Phase 2)
Attach the following to the URDF as fixed links with appropriate positions:
- **Camera**: mounted on head, pointing forward. Frame: `camera_link`
- **IMU**: center of body. Frame: `imu_link`  
- **LIDAR**: top of body, pointing up/outward. Frame: `laser_link`
- **Ultrasound (front)**: front of body. Frame: `ultrasound_front_link`
- **Ultrasound (rear)**: rear of body. Frame: `ultrasound_rear_link`

### Package Files to Create

**`src/xgo_description/package.xml`** — depend on: urdf, xacro, robot_state_publisher, joint_state_publisher, gazebo_ros

**`src/xgo_description/CMakeLists.txt`** — install urdf/, meshes/, launch/ directories

**`src/xgo_description/urdf/xgo_robot.urdf.xacro`** — full URDF with xacro macros

**`src/xgo_description/launch/display.launch.py`** — spawns robot in empty Gazebo world:
```python
# Must launch:
# 1. gazebo (empty world)
# 2. robot_state_publisher (with robot_description param)
# 3. joint_state_publisher
# 4. spawn_entity node to spawn the robot at position (0, 0, 0.3)
```

### VERIFY Phase 1
```bash
cd ~/air_agent_ws
colcon build --packages-select xgo_description
source install/setup.bash
ros2 launch xgo_description display.launch.py
# Gazebo must open showing the quadruped robot standing
# In separate terminal:
ros2 topic list | grep -E "joint_states|robot_description"
```

**Take note of whether robot spawns correctly and all joints are visible.**
**✅ STOP after Phase 1 — report results and wait for "continue".**

---

## PHASE 2 — Indoor Room World + Sensor Plugins

### Objective
Create a realistic single indoor room in Gazebo and attach all sensor plugins to the robot URDF. After this phase, all sensor topics must be publishing data.

### Indoor Room World Specifications
Create `src/xgo_gazebo/worlds/indoor_room.world`:
- Room dimensions: **6m × 6m × 3m** (length × width × height)
- Four walls (0.2m thick), floor, ceiling — all with texture/color
- **Furniture** (static objects for detection and navigation):
  - 1× table (1.2m × 0.6m × 0.75m) at position (2, 1, 0)
  - 1× chair (0.5m × 0.5m × 0.9m) at position (2, 0, 0)  
  - 1× door opening in one wall (0.9m wide × 2m tall gap — no actual door model)
  - 2× boxes (0.3m cube) scattered around room as obstacles
  - 1× **human model** (use Gazebo's built-in `person_standing` model) at position (3, 2, 0)
- Lighting: ambient + directional overhead light
- Robot spawn point: position (0, 0, 0.3), yaw = 0

### Sensor Plugins to Add to URDF (in xgo_robot.urdf.xacro)

#### 1. Camera (RGB, front-facing)
```xml
<!-- Plugin: libgazebo_ros_camera.so -->
<!-- Topic: /camera/image_raw, /camera/camera_info -->
<!-- Resolution: 640x480, FPS: 30, FOV: 1.047 rad (60 degrees) -->
```

#### 2. IMU
```xml
<!-- Plugin: libgazebo_ros_imu_sensor.so -->
<!-- Topic: /imu/data -->
<!-- Rate: 100 Hz -->
```

#### 3. 2D LIDAR (simulate RPLidar A1)
```xml
<!-- Plugin: libgazebo_ros_ray_sensor.so -->
<!-- Topic: /scan -->
<!-- Samples: 360, Range: 0.15m - 8m, Rate: 10 Hz -->
```

#### 4. Ultrasound Front
```xml
<!-- Plugin: libgazebo_ros_ray_sensor.so (single ray) -->
<!-- Topic: /ultrasound/front -->
<!-- Range: 0.02m - 4m, type: sonar -->
```

#### 5. Ultrasound Rear
```xml
<!-- Same as front but pointing backward -->
<!-- Topic: /ultrasound/rear -->
```

### Launch File
Create `src/xgo_gazebo/launch/sim.launch.py` that:
1. Loads the `indoor_room.world`
2. Spawns the XGo robot from `xgo_description`
3. Starts `robot_state_publisher`
4. Starts `joint_state_publisher`

### VERIFY Phase 2
```bash
cd ~/air_agent_ws
colcon build --packages-select xgo_description xgo_gazebo
source install/setup.bash
ros2 launch xgo_gazebo sim.launch.py
# In separate terminal:
ros2 topic list
# Must see:
# /camera/image_raw
# /imu/data
# /scan
# /ultrasound/front
# /ultrasound/rear
# /joint_states
# /odom
ros2 topic hz /camera/image_raw  # must show ~30 Hz
ros2 topic hz /scan              # must show ~10 Hz
ros2 topic hz /imu/data         # must show ~100 Hz
```

**Report all topic frequencies.**
**✅ STOP after Phase 2 — report results and wait for "continue".**

---

## PHASE 3 — Perception Node (Agent 2) + Sensor Fusion Node (Agent 4)

### Objective
Build the perception and sensor fusion agents as standalone ROS2 Python nodes. Both must work independently before being integrated.

### Agent 2: Perception Node

**File:** `src/air_agent/air_agent/perception_node.py`

**What it does:**
1. Subscribes to `/camera/image_raw`
2. Converts ROS2 Image message to OpenCV/numpy array using `cv_bridge`
3. Runs YOLOv10n inference (model: `yolov10n.pt`, auto-download on first run)
4. For each detected object, computes a depth zone using bounding box area heuristic:
   - bbox_area / frame_area > 0.15 → "CLOSE"
   - bbox_area / frame_area > 0.04 → "MID"  
   - else → "FAR"
5. Publishes to `/detections` as `std_msgs/String` (JSON):
```json
{
  "timestamp": 1234567890.0,
  "detections": [
    {
      "class": "person",
      "confidence": 0.87,
      "bbox": [x1, y1, x2, y2],
      "depth_zone": "MID"
    }
  ],
  "frame_id": "camera_link"
}
```
6. Also publishes an annotated image to `/detections/image_annotated` for visualization

**Important implementation notes:**
- Use `from ultralytics import YOLO` — model loads once in `__init__`
- Use a ROS2 timer at 10 Hz for inference (not callback-driven) to avoid blocking
- Handle the case where the model file doesn't exist: download `yolov10n.pt` automatically
- Add a parameter `~confidence_threshold` (default 0.4) so it can be tuned via launch file
- Log detected classes at INFO level every 5 seconds (not every frame — too verbose)

### Agent 4: Sensor Fusion Node

**File:** `src/air_agent/air_agent/sensor_fusion_node.py`

**What it does:**
1. Subscribes to:
   - `/scan` (LaserScan)
   - `/imu/data` (Imu)
   - `/ultrasound/front` (Range)
   - `/ultrasound/rear` (Range)
   - `/odom` (Odometry)
   - `/detections` (String/JSON from Agent 2)
2. Maintains a simple **occupancy grid** (numpy 2D array, 0.1m resolution, 10m×10m)
3. Updates occupancy grid from LIDAR scan data using ray-casting
4. Estimates robot pose from odometry + IMU yaw (complementary filter)
5. Fuses detection objects into the occupancy grid (marks detected person/obstacle cells as occupied)
6. Publishes:
   - `/map/occupancy_grid` as `nav_msgs/OccupancyGrid` at 1 Hz
   - `/robot/pose_estimate` as `geometry_msgs/PoseStamped` at 10 Hz
   - `/fusion/status` as `std_msgs/String` (JSON summary of current sensor state) at 2 Hz

**Fusion status JSON format:**
```json
{
  "timestamp": 1234567890.0,
  "imu_active": true,
  "lidar_active": true,
  "ultrasound_front_m": 1.23,
  "ultrasound_rear_m": 3.45,
  "robot_pose": {"x": 0.1, "y": 0.0, "yaw_deg": 5.2},
  "objects_in_map": 3,
  "map_coverage_pct": 12.5
}
```

### Package Setup
Create `src/air_agent/` as a proper ROS2 Python package:
- `package.xml` — depend on: rclpy, sensor_msgs, std_msgs, nav_msgs, geometry_msgs, cv_bridge
- `setup.py` — register all nodes as entry points
- `air_agent/__init__.py`

### VERIFY Phase 3
```bash
# Terminal 1: Start simulation
ros2 launch xgo_gazebo sim.launch.py

# Terminal 2: Start perception node
ros2 run air_agent perception_node

# Terminal 3: Start sensor fusion node
ros2 run air_agent sensor_fusion_node

# Terminal 4: Verify
ros2 topic echo /detections --once
ros2 topic echo /fusion/status --once
ros2 topic hz /map/occupancy_grid  # should be ~1 Hz

# Also verify in RViz:
rviz2
# Add displays: Map (/map/occupancy_grid), Image (/detections/image_annotated)
```

**Report: what objects are detected in the simulated room, fusion status JSON output.**
**✅ STOP after Phase 3 — report results and wait for "continue".**

---

## PHASE 4 — Mission Planner (Agent 1) + Action Executor (Agent 5)

### Objective
Build the mission planner (LLM-based) and action executor. In simulation, the planner uses a **rule-based fallback** (no Ollama required yet — Ollama is for when RB3 is available). The planner decomposes text commands into subtask JSON. The action executor translates subtasks into `/cmd_vel` commands.

### Agent 1: Mission Planner Node

**File:** `src/air_agent/air_agent/mission_planner.py`

**Design — Two modes (selectable via ROS2 parameter `~use_ollama`):**

**Mode A: Rule-based (default, for simulation)**
Hard-coded subtask templates for known mission types:

```python
MISSION_TEMPLATES = {
    "scan": [
        {"action": "rotate", "params": {"angle_deg": 45, "speed": 0.3}},
        {"action": "capture_and_detect", "params": {}},
        {"action": "rotate", "params": {"angle_deg": 45, "speed": 0.3}},
        # ... repeat 8 times for full 360
        {"action": "report", "params": {"type": "scan_summary"}}
    ],
    "find_person": [
        {"action": "rotate_scan", "params": {"total_deg": 360, "step_deg": 30}},
        {"action": "navigate_to_detection", "params": {"class": "person"}},
        {"action": "report", "params": {"type": "person_found"}}
    ],
    "navigate": [
        {"action": "navigate_to_goal", "params": {"x": 0, "y": 0}},  # filled from NLP
        {"action": "report", "params": {"type": "navigation_complete"}}
    ]
}
```

**Mode B: Ollama LLM (for RB3 deployment later)**
When `use_ollama:=true`, sends the command to local Ollama API:
```python
# POST http://localhost:11434/api/generate
# Model: llama3.1:8b
# System prompt: "You are a robot mission planner. Convert the user command into a JSON subtask list..."
# Parse response JSON
```

**ROS2 Interface:**
- Subscribes to: `/mission/command` (std_msgs/String) — receives text command
- Publishes to: `/mission/subtasks` (std_msgs/String) — JSON subtask list
- Service: `/mission/status` — returns current mission state

**Subtask JSON format:**
```json
{
  "mission_id": "scan_001",
  "mission_type": "scan",
  "total_steps": 8,
  "current_step": 0,
  "status": "pending",
  "subtasks": [
    {
      "step": 1,
      "action": "rotate",
      "params": {"angle_deg": 45, "speed": 0.3},
      "status": "pending"
    }
  ]
}
```

### Mission Input CLI

**File:** `src/air_agent/air_agent/mission_input_cli.py`

Simple node that reads from stdin and publishes to `/mission/command`:
```bash
# When running: ros2 run air_agent mission_input_cli
# Prompts: Enter mission command: _
# User types: "scan this room"
# Publishes to /mission/command
```

### Agent 5: Action Executor Node

**File:** `src/air_agent/air_agent/action_executor.py`

**What it does:**
1. Subscribes to `/mission/subtasks` (std_msgs/String)
2. Executes each subtask by publishing to `/cmd_vel`
3. In **simulation mode** (default): directly publishes `geometry_msgs/Twist` to `/cmd_vel`
4. In **hardware mode** (parameter `~hardware_mode:=true`): calls XGo SDK methods from `xgolib.py`

**Action implementations:**

```python
def execute_rotate(angle_deg, speed):
    # Publish angular.z to /cmd_vel for duration = angle_deg / (speed_rad_per_s)
    # speed parameter is in rad/s
    # Use a timer to stop after correct duration
    # Update mission step status when complete

def execute_move_forward(distance_m, speed):
    # Publish linear.x to /cmd_vel for duration = distance_m / speed
    # Stop and update status

def execute_capture_and_detect():
    # Check latest /detections message
    # Log all detected objects with positions
    # Update mission memory

def execute_navigate_to_goal(x, y):
    # Simple proportional controller toward goal
    # Use /robot/pose_estimate for current position
    # Publish cmd_vel until within 0.2m of goal

def execute_report(report_type):
    # Print formatted summary to terminal
    # Include: mission type, objects detected, map coverage, time elapsed
```

**Parameter `~simulation_mode` (default: true):**
- `true`: publishes to `/cmd_vel` in Gazebo
- `false`: calls `xgolib.py` SDK methods (for real hardware, Phase 6)

### VERIFY Phase 4
```bash
# Terminal 1: Simulation
ros2 launch xgo_gazebo sim.launch.py

# Terminal 2: All agents
ros2 run air_agent sensor_fusion_node &
ros2 run air_agent perception_node &
ros2 run air_agent mission_planner &
ros2 run air_agent action_executor

# Terminal 3: Input CLI
ros2 run air_agent mission_input_cli
# Type: scan
# Expected: mission planner publishes subtasks, action executor begins rotating robot in Gazebo

# Monitor:
ros2 topic echo /mission/subtasks --once
ros2 topic echo /cmd_vel
```

**Report: paste the subtasks JSON that is published, confirm robot rotates in Gazebo.**
**✅ STOP after Phase 4 — report results and wait for "continue".**

---

## PHASE 5 — Room Scanning Mission End-to-End

### Objective
Integrate all agents into a single launch file and demonstrate a complete room scanning mission. The robot should: rotate 360° in steps, detect objects at each step, update the map, and print a mission summary report.

### Full System Launch File
Create `src/air_agent/launch/full_system.launch.py`:
```python
# Launches in this order with appropriate delays:
# 1. Gazebo simulation (indoor_room.world + XGo robot)
# 2. robot_state_publisher
# 3. sensor_fusion_node (wait 3s for sensors to initialise)
# 4. perception_node (wait 3s)
# 5. mission_planner (wait 5s)
# 6. action_executor (wait 5s)
# 7. mission_input_cli
```

### Room Scan Mission Flow (what should happen when user types "scan")
```
User types "scan" in CLI terminal
  → /mission/command published: "scan"
  → Mission Planner parses → publishes 8-step subtask JSON
  → Action Executor receives subtasks
  → Step 1: Rotate 45°
      - Publishes /cmd_vel (angular.z = 0.3 rad/s for ~2.6s)
      - Robot rotates in Gazebo
  → Step 2: Capture and Detect
      - Reads latest /detections
      - Logs: "Step 2/8 - Detected: chair (CLOSE), table (MID)"
  → Steps 3-8: Repeat rotate + detect
  → Final Step: Report
      - Prints formatted scan summary:
        ╔══════════════════════════════════╗
        ║     ROOM SCAN COMPLETE           ║
        ║  Mission: scan_001               ║
        ║  Duration: 42.3 seconds          ║
        ║  Objects detected:               ║
        ║    - person: 1 instance (MID)    ║
        ║    - chair: 1 instance (CLOSE)   ║
        ║    - table: 1 instance (MID)     ║
        ║  Map coverage: 67%               ║
        ╚══════════════════════════════════╝
```

### VERIFY Phase 5
```bash
# Single command launch:
ros2 launch air_agent full_system.launch.py

# In mission_input_cli terminal, type: scan
# Observe:
# 1. Robot rotates in Gazebo (visible)
# 2. /detections topic shows objects at each step
# 3. /map/occupancy_grid updates (visible in RViz)
# 4. Final report prints to terminal
```

**Record the full terminal output of the scan report.**
**✅ STOP after Phase 5 — report results and wait for "continue".**

---

## PHASE 6 — Human Detection Mission

### Objective
Implement and demonstrate the "find person" mission. Robot scans in 30° steps, and when a person is detected with confidence > 0.6, navigates toward them.

### What to build
Add to `action_executor.py`:
```python
def execute_navigate_to_detection(target_class: str):
    # 1. Check /detections for target_class
    # 2. If not found: return "not_found"
    # 3. If found:
    #    - Estimate direction from bbox center x offset
    #    - If bbox_center_x < 0.4*width → turn left
    #    - If bbox_center_x > 0.6*width → turn right  
    #    - If centered → move forward
    #    - If depth_zone == "CLOSE" → stop (within range)
    # 4. Report: "Person found at position X, Y"
```

**✅ STOP after Phase 6 — report results and wait for "continue".**

---

## CODING STANDARDS

### Every Python file must start with:
```python
#!/usr/bin/env python3
"""
<filename>.py
AIR-Agent: Autonomous Indoor Robot with Agentic AI
Component: <component name and which agent number>
Author: Harshal Shrouti | MSc Intelligent Robotics | University of Galway
"""
```

### ROS2 Node Template
```python
import rclpy
from rclpy.node import Node

class MyNode(Node):
    def __init__(self):
        super().__init__('my_node')
        # Declare parameters with defaults
        self.declare_parameter('param_name', default_value)
        # Create publishers/subscribers
        # Create timers
        self.get_logger().info('MyNode started successfully')

    def cleanup(self):
        # Cleanup resources
        pass

def main(args=None):
    rclpy.init(args=args)
    node = MyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### Error Handling Rules
- **Never crash on a missing sensor topic** — use try/except with `self.get_logger().warn()`
- **Always handle missing model files gracefully** — download or use fallback
- **Log at appropriate levels:** DEBUG for per-frame, INFO for state changes, WARN for recoverable errors, ERROR for failures

---

## HARDWARE TRANSITION NOTES (for later — do not implement now)

When RB3 hardware is available, the following changes are needed:
1. **Action Executor** (`~hardware_mode:=true`): replace `/cmd_vel` publishing with `xgolib.py` SDK calls
2. **Camera**: replace Gazebo plugin with real V4L2 USB camera node (`ros2 run usb_cam usb_cam_node`)
3. **LIDAR**: replace Gazebo plugin with RPLidar ROS2 driver
4. **IMU**: use XGo's built-in IMU via BLE (`/imu/data` already published by `xgo_bt_node.py`)
5. **Mission Planner** (`~use_ollama:=true`): connect to Ollama on RB3 at `http://localhost:11434`
6. **Network**: set `CYCLONEDDS_URI` on both machines to the same multicast config

---

## QUICK REFERENCE COMMANDS

```bash
# Build everything
cd ~/air_agent_ws && colcon build && source install/setup.bash

# Build single package
colcon build --packages-select <pkg_name> --symlink-install

# Full system launch
ros2 launch air_agent full_system.launch.py

# Simulation only
ros2 launch xgo_gazebo sim.launch.py

# Monitor all topics
ros2 topic list

# Watch a topic
ros2 topic echo /mission/subtasks

# Check node graph
ros2 node list
rqt_graph

# Kill all ROS2 processes
pkill -f ros2 ; pkill -f gzserver ; pkill -f gzclient
```

---

## WHAT TO DO IF SOMETHING FAILS

1. **Gazebo crashes / won't start**: Run `pkill gzserver && pkill gzclient` then retry. If persistent, run `gazebo --verbose` to see the error.
2. **colcon build fails**: Run `colcon build --packages-select <pkg> --event-handlers console_direct+` for verbose output.
3. **Topic not publishing**: Check `ros2 node info <node_name>` to verify publishers. Check `ros2 topic info <topic>` for subscriber count.
4. **URDF errors**: Run `check_urdf urdf/xgo_robot.urdf` to validate.
5. **Python import errors**: Ensure you've run `source install/setup.bash` after every `colcon build`.
6. **YOLOv10n download fails**: Manually download with `python3 -c "from ultralytics import YOLO; YOLO('yolov10n.pt')"` in a terminal with internet.

---

## SESSION LOG (update as phases complete)

| Phase | Status | Date | Notes |
|-------|--------|------|-------|
| 0 — Environment Setup | ⏳ | | |
| 1 — XGo URDF + Gazebo Spawn | ⏳ | | |
| 2 — Indoor Room + Sensor Plugins | ⏳ | | |
| 3 — Perception + Sensor Fusion | ⏳ | | |
| 4 — Mission Planner + Action Executor | ⏳ | | |
| 5 — Room Scan End-to-End | ⏳ | | |
| 6 — Human Detection Mission | ⏳ | | |

---

*End of CLAUDE.md — AIR-Agent Simulation Workspace*
*Last updated: May 2026*
*Model recommendation: Use Claude Opus 4 for code generation phases (1-6)*
*Use Claude Sonnet for planning, debugging discussions, and quick questions*
