# Dual-Arm Cyber-Physical Observation & Tracking System
## Phased Implementation Plan

> [!IMPORTANT]
> **Approval Gate**: Review and approve this plan before issuing the Phase 1 build command. Each phase ends with a mandatory CLI validation checkpoint before the next begins.

---

## System Architecture Overview

```mermaid
flowchart TD
    subgraph SIM["Webots Digital Twin"]
        W1["UR5e Arm A\n(Left Zone)"]
        W2["UR5e Arm B\n(Right Zone)"]
        W3["Global Overhead Camera"]
        W4["E-puck Swarm\n(ArUco Markers)"]
    end

    subgraph ROS2["ROS 2 Middleware Layer"]
        R1["webots_ros2_driver\nHardware Bridge"]
        R2["vision_pipeline_node\n(C++11, OpenCV + ArUco)"]
        R3["swarm_tracker_node\n(C++11, pose estimation)"]
        R4["ik_solver_node\n(C++11, Jacobian / MoveIt2)"]
        R5["task_delegator_node\n(Python, orchestration)"]
        R6["handoff_manager_node\n(Python, hysteresis buffer)"]
    end

    subgraph BACKEND["FastAPI Backend"]
        B1["REST API\n/status /arms /swarm"]
        B2["WebSocket Server\n(teleoperation commands)"]
        B3["WebRTC Signaling\n(end-effector streams)"]
        B4["ROS 2 Bridge\nrclpy subscriber/publisher"]
    end

    subgraph FRONTEND["React Dashboard"]
        F1["Swarm Map\n(live ArUco positions)"]
        F2["Arm Control Panel\n(joint state teleoperation)"]
        F3["WebRTC Video Pane\n(end-effector cameras)"]
        F4["System Log / Alert Feed"]
    end

    SIM --> R1 --> ROS2
    R2 --> R3
    R3 --> R5
    R5 --> R6
    R6 --> R4
    R4 --> R1
    ROS2 --> B4 --> BACKEND
    BACKEND --> FRONTEND
```

---

## Phase 1 — Workspace & Simulation Foundation
**Goal**: Bring up a verified Webots + ROS 2 environment with both UR5e arms and the swarm spawning correctly.

### Deliverables
| File | Description |
|------|-------------|
| `dual_arm_bringup/` | ROS 2 meta-package |
| `dual_arm_webots/` | Webots world + PROTO files |
| `dual_arm_description/` | URDF/xacro for UR5e arms |
| `webots_ros2` config | `ros2_control` hardware interface config |
| Launch files | `bringup.launch.py`, `webots.launch.py` |

### Scope
- Webots world file with 2× UR5e, 1× overhead camera, 5× E-puck (expandable)
- `webots_ros2_driver` integration for both arms
- URDF descriptions with `ros2_control` hardware interface tags
- Base launch file composition
- **No motion yet** — validation is joint state topic publication

### CLI Validation Checkpoint
```bash
# Build
colcon build --symlink-install --packages-select dual_arm_bringup dual_arm_webots dual_arm_description
source install/setup.bash

# Launch
ros2 launch dual_arm_bringup webots.launch.py

# Inspect
ros2 topic list | grep -E "arm|joint|camera"
ros2 topic echo /arm_a/joint_states --once
ros2 topic echo /arm_b/joint_states --once
ros2 service list | grep controller
```

---

## Phase 2 — Vision Pipeline: ArUco Detection & Swarm Pose Estimation
**Goal**: Global camera feeds ArUco detections into a ROS 2 topic; swarm poses published at ≥30 Hz.

### Deliverables
| File | Description |
|------|-------------|
| `vision_pipeline_node.cpp` | C++11 node, OpenCV + `aruco` |
| `swarm_tracker_node.cpp` | C++11 node, pose filter (EKF or simple LP) |
| `SwarmPose.msg` | Custom ROS 2 message |
| `camera_calibration.yaml` | Intrinsics for Webots camera |
| `vision.launch.py` | Composable node launch |

### Scope
- OpenCV `cv::aruco::detectMarkers` pipeline on `/overhead_camera/image_raw`
- `tf2` broadcast of each E-puck pose relative to world frame
- Latency target: detection → topic publish < 33 ms
- Gaussian noise injection toggle for simulation realism

### CLI Validation Checkpoint
```bash
ros2 launch dual_arm_bringup vision.launch.py

ros2 topic echo /swarm/poses          # SwarmPose[] array
ros2 run tf2_tools view_frames        # verify TF tree
ros2 run rqt_image_view rqt_image_view  # visual confirm detections
ros2 topic hz /swarm/poses            # assert ≥ 30 Hz
```

---

## Phase 3 — Inverse Kinematics & Arm Motion Control
**Goal**: Both arms receive Cartesian goal poses and execute smooth, collision-aware trajectories.

### Deliverables
| File | Description |
|------|-------------|
| `ik_solver_node.cpp` | C++11, Jacobian pseudo-inverse IK |
| `arm_controller_node.cpp` | C++11, joint trajectory execution |
| `TrackTarget.action` | Custom ROS 2 action |
| `moveit2/` config dir | SRDF, kinematics.yaml, planning pipeline |
| `motion.launch.py` | MoveIt2 + IK node launch |

### Scope
- Primary path: custom Jacobian IK (`ik_solver_node`) for low-latency streaming control
- Fallback: MoveIt 2 OMPL planner for collision-free path planning
- Action server `/arm_a/track_target`, `/arm_b/track_target`
- Joint velocity/acceleration limits from UR5e spec sheet
- Real-time trajectory interpolation at 125 Hz control loop

### CLI Validation Checkpoint
```bash
ros2 launch dual_arm_bringup motion.launch.py

# Send a test goal
ros2 action send_goal /arm_a/track_target \
  dual_arm_msgs/action/TrackTarget \
  "{target_pose: {position: {x: 0.4, y: 0.2, z: 0.5}, orientation: {w: 1.0}}}"

ros2 topic echo /arm_a/joint_trajectory_controller/state --once
ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller
```

---

## Phase 4 — Task Delegator, Handoff Protocol & Orchestration
**Goal**: Autonomous assignment of swarm targets to arms with hysteresis-buffered zone handoff.

### Deliverables
| File | Description |
|------|-------------|
| `task_delegator.py` | Python node, assignment solver |
| `handoff_manager.py` | Python node, hysteresis state machine |
| `zone_config.yaml` | Left/right zone polygons, overlap/buffer region |
| `TaskAssignment.msg` | Custom message |
| `HandoffEvent.msg` | Custom message |
| `orchestration.launch.py` | Full system launch |

### Scope
- Zone partitioning: Left arm owns `x < -δ`, Right arm owns `x > +δ`, `[-δ, +δ]` = hysteresis buffer
- Handoff trigger: target must cross into opposite zone **and** remain there for `T_hold` frames (configurable)
- Prevents oscillation/chatter at the boundary
- Priority override: emergency stop, arm fault, manual teleoperation
- Assignment algorithm: greedy nearest-arm with penalty for mid-trajectory reassignment

### CLI Validation Checkpoint
```bash
ros2 launch dual_arm_bringup orchestration.launch.py

ros2 topic echo /task/assignments
ros2 topic echo /task/handoff_events
# Manually drive an E-puck across the boundary in Webots and observe:
ros2 topic echo /task/handoff_events | grep -i "HANDOFF"
ros2 service call /task/set_zone_config std_srvs/srv/Empty {}
```

---

## Phase 5 — Web Dashboard: FastAPI + React + WebRTC
**Goal**: Live monitoring dashboard with teleoperation, swarm map, and end-effector video.

### Deliverables
| File/Dir | Description |
|----------|-------------|
| `backend/main.py` | FastAPI app entrypoint |
| `backend/ros_bridge.py` | `rclpy` subscriber thread |
| `backend/ws_handler.py` | WebSocket teleoperation endpoint |
| `backend/webrtc_signaling.py` | aiortc-based signaling server |
| `frontend/src/` | React app (Vite + TypeScript) |
| `frontend/src/components/SwarmMap.tsx` | Live 2D swarm position map |
| `frontend/src/components/ArmPanel.tsx` | Joint teleoperation + status |
| `frontend/src/components/VideoPane.tsx` | WebRTC end-effector stream |
| `docker-compose.yml` | Containerized backend + frontend |

### Scope
- FastAPI WebSocket: relay teleoperation commands → ROS 2 `/arm_*/track_target`
- WebRTC: stream end-effector camera frames via `aiortc` at ≤100 ms glass-to-glass latency
- React SwarmMap: canvas-rendered 2D overhead view, ArUco position dots, zone overlays
- System health panel: arm states, IK solve rate, detection FPS, handoff count

### CLI Validation Checkpoint
```bash
# Backend
cd backend && uvicorn main:app --host 0.0.0.0 --port 8000 --reload
curl http://localhost:8000/status
curl http://localhost:8000/swarm/poses
# WebSocket test
websocat ws://localhost:8000/ws/teleop

# Frontend
cd frontend && npm run dev
# Open http://localhost:5173 — verify live swarm map, arm status, video pane
```

---

## Dependency & Integration Map

```mermaid
flowchart LR
    P1["Phase 1\nWebots + ROS 2\nFoundation"] --> P2["Phase 2\nVision Pipeline\nArUco Detection"]
    P2 --> P3["Phase 3\nIK Solver\nArm Motion"]
    P2 --> P4["Phase 4\nTask Delegator\nHandoff Logic"]
    P3 --> P4
    P4 --> P5["Phase 5\nFastAPI + React\nDashboard"]
    P3 --> P5
```

---

## Full Package Tree (Target State)

```
dual_arm_ws/
├── src/
│   ├── dual_arm_bringup/          # Launch compositions
│   ├── dual_arm_webots/           # World files, PROTO, assets
│   ├── dual_arm_description/      # URDF/xacro, meshes
│   ├── dual_arm_msgs/             # Custom msg/srv/action
│   ├── dual_arm_vision/           # C++11 vision + tracker nodes
│   ├── dual_arm_control/          # C++11 IK + trajectory nodes
│   ├── dual_arm_orchestration/    # Python task + handoff nodes
│   └── dual_arm_dashboard/        # FastAPI backend + React frontend
├── config/
│   ├── zone_config.yaml
│   ├── camera_calibration.yaml
│   └── ur5e_limits.yaml
└── docker-compose.yml
```

---

## Technology Versions (Pinned)

| Component | Version |
|-----------|---------|
| ROS 2 | Humble (LTS) |
| Webots | R2025a |
| webots_ros2 | Jazzy release |
| MoveIt 2 | Humble branch |
| OpenCV | 4.8.x |
| FastAPI | 0.111.x |
| aiortc | 1.9.x |
| React | 18.x |
| Vite | 5.x |
| Python | 3.10 |
| CMake | 3.22+ |

---

> [!NOTE]
> **Phase Gate Protocol**: After each phase's CLI checkpoint passes, issue the command `BEGIN PHASE N+1` to trigger code generation for the next phase. Each phase's output will be fully buildable and testable in isolation.
