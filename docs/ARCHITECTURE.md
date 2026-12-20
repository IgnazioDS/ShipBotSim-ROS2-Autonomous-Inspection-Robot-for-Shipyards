# ShipBotSim — Architecture & Interface Contract

This document is the **single source of truth** for package boundaries, topic names,
message definitions, coordinate conventions, and file schemas. All packages MUST
conform to it exactly.

## 1. System overview

ShipBotSim simulates an autonomous inspection robot ("shipbot") operating inside a
ship engine room / dockyard hall. The robot:

1. Localizes on a known map (AMCL) and navigates with **Nav2**.
2. Visits a sequence of inspection waypoints, one per machine.
3. At each waypoint it performs an **inspection routine** (slow 360° scan while the
   camera-based fault detector is gated ON).
4. The perception node detects simulated faults — **LEAK** (green puddle on floor)
   and **HOT_ZONE** (emissive orange panel on machinery) — via OpenCV HSV
   thresholding.
5. Findings are streamed to the reporting node, which logs JSONL and, at mission
   end, renders a final **maintenance report** (Markdown + JSON).

Everything runs inside a single Docker image (ROS 2 **Jazzy**, Gazebo **Harmonic**,
Ubuntu 24.04, arm64/amd64). Simulation is headless; visualization via
`foxglove_bridge` (port 8765) or RViz2 (config provided).

## 2. Repository layout

```
docker/Dockerfile, docker/entrypoint.sh
docker-compose.yml
scripts/*.sh                      # host-side helpers (build, sim, mission, test)
docs/ARCHITECTURE.md              # this file
ros2_ws/src/
  shipbot_msgs/                   # ament_cmake: custom interfaces
  shipbot_description/            # xacro URDF of the robot
  shipbot_gazebo/                 # world generator, worlds, gz launch + bridge
  shipbot_navigation/             # Nav2 params, map, localization+nav launch
  shipbot_perception/             # OpenCV fault detector node
  shipbot_mission/                # mission orchestrator (nav2_simple_commander)
  shipbot_reporting/              # finding logger + report generator service
  shipbot_bringup/                # top-level launch files, rviz/foxglove configs
```

All Python packages are `ament_python`, format-3 `package.xml`, Python ≥ 3.12,
`pytest` tests under `<pkg>/test/`. Pure logic lives in importable modules
(no rclpy import needed) so unit tests run without ROS.

## 3. Conventions

- **Sim time**: every node runs with `use_sim_time: true`.
- **Frames**: `map` → `odom` (AMCL) → `base_link` (diff-drive plugin). Sensors:
  `lidar_link`, `camera_link`, `imu_link`.
- **Robot name / model**: `shipbot`.
- **Units**: meters, radians, ROS REP-103.

## 4. ROS graph contract

| Topic | Type | Publisher → Subscriber |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | gz bridge → Nav2 |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | gz bridge → perception |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | gz bridge → (any) |
| `/odom` | `nav_msgs/msg/Odometry` | gz bridge → Nav2 |
| `/imu` | `sensor_msgs/msg/Imu` | gz bridge → (any) |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Nav2 / mission → gz bridge |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | gz bridge + AMCL |
| `/clock` | `rosgraph_msgs/msg/Clock` | gz bridge → all |
| `/shipbot/finding` | `shipbot_msgs/msg/InspectionFinding` | perception → reporting, mission |
| `/shipbot/mission_status` | `shipbot_msgs/msg/MissionStatus` | mission → (any) |
| `/shipbot/inspection_active` | `std_msgs/msg/Bool` | mission → perception (detector gate) |

| Service | Type | Server |
|---|---|---|
| `/shipbot/generate_report` | `shipbot_msgs/srv/GenerateReport` | shipbot_reporting |

Nav2 is used through its standard actions via `nav2_simple_commander.BasicNavigator`
(`ros-jazzy-nav2-simple-commander`). Nav2 publishes `Twist` (not stamped) —
set `enable_stamped_cmd_vel: false` explicitly in controller/behavior params.

## 5. shipbot_msgs (ament_cmake + rosidl)

`msg/InspectionFinding.msg`:
```
std_msgs/Header header
string finding_id            # unique, e.g. "LEAK-pump_2-001"
string machine_id            # nearest machine id, or "unknown"
string waypoint_id           # waypoint active when detected ("" if none)
string finding_type          # "LEAK" or "HOT_ZONE"
float32 severity             # 0.0 - 1.0 (normalized blob area)
float32 confidence           # 0.0 - 1.0
geometry_msgs/Point position # best-effort estimate in map frame
string description
```

`msg/MissionStatus.msg`:
```
std_msgs/Header header
string state                 # IDLE|NAVIGATING|INSPECTING|GENERATING_REPORT|COMPLETE|ABORTED
string current_waypoint_id
uint32 waypoints_completed
uint32 waypoints_total
uint32 findings_count
```

`srv/GenerateReport.srv`:
```
string report_title
---
bool success
string report_path           # absolute path of Markdown report
string json_path             # absolute path of JSON report
string message
```

## 6. Robot (shipbot_description)

Differential-drive robot, xacro at `urdf/shipbot.urdf.xacro`:

- Chassis: box 0.50 × 0.38 × 0.20 m, `base_link` origin at chassis center,
  z ≈ 0.15 above ground. Two drive wheels (r = 0.09, y = ±0.22), front+rear casters.
- **Lidar** `lidar_link` at (0.0, 0, 0.18 above chassis top): gz `gpu_lidar`,
  360 samples, 360°, range 0.12–14 m, 10 Hz → gz topic `scan`.
- **Camera** `camera_link` at front (0.22, 0, 0.15), pitched **down 12°**
  (to see floor puddles): 640×480 RGB, 1.4 rad HFOV, 15 Hz → gz topic `camera`.
- **IMU** `imu_link` → gz topic `imu`, 50 Hz.
- Gazebo systems via `<gazebo>` tags (Harmonic names):
  `gz-sim-diff-drive-system` (`gz::sim::systems::DiffDrive`; topic `cmd_vel`,
  odom topic `odom`, tf topic `tf`, frames `odom`/`base_link`),
  `gz-sim-joint-state-publisher-system`, sensors declared per-link
  (`<sensor type="gpu_lidar"/"camera"/"imu">`). Wheel separation 0.44,
  wheel radius 0.09.

`robot_state_publisher` publishes the URDF; spawn into gz via `ros_gz_sim create
-topic robot_description`.

## 7. World & map (shipbot_gazebo)

**Engine room**: rectangle **x ∈ [-12, 12], y ∈ [-8, 8]**, walls 0.2 m thick,
2.5 m high. Concrete floor. World SDF must include world-level systems:
`gz-sim-physics-system`, `gz-sim-user-commands-system`,
`gz-sim-scene-broadcaster-system`, `gz-sim-sensors-system`
(`<render_engine>ogre2</render_engine>`), `gz-sim-imu-system`.

**Machines** (id, shape, pose x/y, footprint) — single source of truth is
`config/layout.yaml`, generator renders SDF + map + ground truth from it:

| id | shape | x | y | size |
|---|---|---|---|---|
| main_engine_1 | box | -6.0 | 3.0 | 4.0 × 2.0 × 1.5 |
| main_engine_2 | box | 6.0 | 3.0 | 4.0 × 2.0 × 1.5 |
| pump_1 | cylinder | -8.0 | -4.0 | r 0.45, h 1.2 |
| pump_2 | cylinder | -2.0 | -4.0 | r 0.45, h 1.2 |
| pump_3 | cylinder | 4.0 | -4.0 | r 0.45, h 1.2 |
| generator_1 | box | 0.0 | 6.0 | 2.0 × 1.2 × 1.2 |
| fuel_tank_1 | cylinder | 10.0 | -5.0 | r 1.2, h 2.0 |
| compressor_1 | box | -10.3 | 6.0 | 1.5 × 1.0 × 1.0 |

**Default faults** (seed 42, committed in `config/ground_truth_faults.yaml` —
consumed ONLY by the world generator and integration tests, never by perception):

- `pump_2`: LEAK — flat green puddle cylinder (r 0.55, h 0.01) on floor adjacent
  to the pump (offset ~0.9 m toward open space), material diffuse
  `(0.05, 0.85, 0.15)`, slight emissive `(0.02, 0.4, 0.05)`.
- `compressor_1`: LEAK — same puddle style (r 0.4).
- `main_engine_1`: HOT_ZONE — box panel 0.6 × 0.6 × 0.05 on the machine's south
  face at z ≈ 0.8, emissive orange `(1.0, 0.35, 0.0)`.

**Robot start pose**: `(-10.0, -6.5, yaw 0.0)`.

**Generator** (`shipbot_gazebo/world_builder/`): pure-Python, reads
`config/layout.yaml` + `config/ground_truth_faults.yaml`, writes:
- `worlds/engine_room.sdf`
- `maps/engine_room.pgm` + `maps/engine_room.yaml` (resolution 0.05 m/px,
  standard Nav2 map_server format, machines + walls marked occupied;
  puddles/panels NOT in the map)
Generated artifacts are **committed** so users never need to regenerate.
CLI entry point: `ros2 run shipbot_gazebo generate_world`.

Launch `launch/gazebo.launch.py`: starts `ros_gz_sim` `gz_sim.launch.py` with
`gz_args: -r -s --headless-rendering <world>` (server only), spawns robot,
starts `ros_gz_bridge parameter_bridge` with `config/gz_bridge.yaml` (all topics
of §4 that cross the gz/ROS boundary, incl. `/clock` `GZ_TO_ROS`).

## 8. Navigation (shipbot_navigation)

- `maps/` uses the committed map from shipbot_gazebo (installed via that package's
  share dir; navigation launch takes `map` launch-arg defaulting to the
  shipbot_gazebo share path).
- `config/nav2_params.yaml`: AMCL (initial pose = robot start pose, set
  `set_initial_pose: true`), planner `NavfnPlanner`, controller `DWBLocalPlanner`
  (or MPPI if simpler to tune), robot_radius 0.30, costmap inflation 0.45,
  obstacle layer from `/scan`, local costmap rolling 6×6 m @ 0.05, global from map.
  `enable_stamped_cmd_vel: false` wherever cmd_vel is produced.
- `launch/navigation.launch.py`: map_server + AMCL + nav2 core via
  `nav2_bringup` bringup_launch.py (or explicit lifecycle nodes), all with
  `use_sim_time:=true`.

## 9. Perception (shipbot_perception)

Node `fault_detector` (executable `fault_detector`):
- Subscribes `/camera/image_raw` (cv_bridge), `/shipbot/inspection_active`,
  TF (`map`→`base_link`) for pose.
- Pure module `detection.py`: `detect_faults(bgr_image) -> tuple[Detection, ...]`
  with HSV thresholds — LEAK: H 45–75, S ≥ 100, V ≥ 60; HOT_ZONE: H 5–20,
  S ≥ 150, V ≥ 150; min blob area 400 px. Severity = clamp(area / 20000, 0, 1).
  Returns immutable dataclasses (`frozen=True`).
- Only publishes while `inspection_active` is true. Position estimate: robot pose
  + 1.2 m along camera heading (offset by blob bearing from image center using
  HFOV). Machine association: nearest machine from `layout.yaml` within 3.0 m
  else "unknown". Dedup: one finding per (machine_id, finding_type) per mission —
  keep highest severity, republish only if severity improves by > 0.1.
- Params: `min_blob_area`, `severity_norm_area`, `layout_path`, `publish_debug_image` (bool,
  publishes `/shipbot/detection_debug` annotated Image).
- Unit tests: synthetic numpy images (green blob → LEAK, orange blob → HOT_ZONE,
  empty → none, sub-threshold blob → none).

## 10. Mission (shipbot_mission)

Node `mission_controller` (executable `mission_controller`):
- Loads `config/waypoints.yaml`:
  ```yaml
  waypoints:
    - {id: wp_pump_1, machine_id: pump_1, x: -8.0, y: -5.8, yaw: 1.57}
    # ... one per machine, poses ~1.5-1.8 m off each machine face, in
    # collision-free space, ordered as an efficient tour from the start pose
  ```
- Pure module `state_machine.py`: states IDLE → NAVIGATING → INSPECTING →
  (next wp | GENERATING_REPORT) → COMPLETE; ABORTED on repeated nav failure
  (max 2 retries per waypoint, then skip; abort only if > 50% waypoints failed).
  Immutable `MissionState` dataclass; transition functions return new instances.
- Uses `BasicNavigator`: `waitUntilNav2Active()`, `goToPose()` per waypoint.
  INSPECTING = publish `inspection_active: true`, rotate in place 2π at 0.4 rad/s
  by publishing `/cmd_vel` directly, then `inspection_active: false`.
- Publishes `MissionStatus` at 1 Hz. Counts findings from `/shipbot/finding`.
- On completion calls `/shipbot/generate_report`, logs the returned path, then
  sets COMPLETE (node stays alive, idle).
- Unit tests: state machine transitions, waypoint YAML parsing/validation.

## 11. Reporting (shipbot_reporting)

Node `report_manager` (executable `report_manager`):
- Subscribes `/shipbot/finding`; appends each to
  `<report_dir>/findings_<YYYYmmdd_HHMMSS>.jsonl` (session-stamped at node start;
  flush per line). Param `report_dir` (default `/ws/reports`).
- Serves `/shipbot/generate_report`: renders Markdown + JSON via pure module
  `report_builder.py`.
- Report content: title, generated-at (sim+wall), mission summary (machines
  inspected, counts by type/severity), per-machine table (status OK/FAULT,
  findings, severity, description), severity legend
  (`<0.3 LOW / <0.7 MEDIUM / ≥0.7 HIGH`), recommended actions per finding type
  (LEAK → "isolate line, contain spill, schedule seal replacement";
  HOT_ZONE → "thermal inspection, check cooling/lubrication, derate until cleared"),
  machines list sourced from `layout.yaml` so non-visited machines appear as
  NOT_INSPECTED.
- Unit tests: builder from synthetic finding dicts → assert sections, counts,
  OK/FAULT/NOT_INSPECTED classification; JSONL round-trip.

## 12. Bringup (shipbot_bringup)

- `launch/sim.launch.py`: gazebo.launch.py + robot_state_publisher + bridge +
  foxglove_bridge (port 8765).
- `launch/autonomous_mission.launch.py`: sim.launch.py + navigation.launch.py +
  fault_detector + report_manager + mission_controller (mission delayed ~8 s
  or gated on Nav2 active).
- `config/shipbot.rviz`: map, laser, TF, camera, path.

## 13. Docker & scripts

- `docker/Dockerfile`: `FROM ros:jazzy`, apt: `ros-jazzy-ros-gz`,
  `ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander`,
  `ros-jazzy-cv-bridge python3-opencv`, `ros-jazzy-foxglove-bridge`,
  `ros-jazzy-xacro`, colcon; copy `ros2_ws`, `colcon build --symlink-install`
  in `/ws`. Entrypoint sources ROS + workspace. Env for headless GPU-less
  rendering: `LIBGL_ALWAYS_SOFTWARE=1`.
- `docker-compose.yml`: service `mission` (full autonomous run), `sim` (sim only),
  `dev` (bash), `test` (colcon test). Volume `./reports:/ws/reports`,
  port `8765:8765`.
- `scripts/`: `build.sh`, `sim.sh`, `mission.sh`, `dev.sh`, `test.sh` — thin
  docker compose wrappers with `set -euo pipefail`.

## 14. Quality bar

- Small focused files (<400 lines), pure logic separated from ROS nodes,
  frozen dataclasses (immutability), explicit error handling (bad YAML, missing
  TF, service failures → log + safe fallback, never bare except).
- Every Python package ships pytest unit tests for its pure modules.
- No hardcoded absolute paths outside documented defaults; all tunables are ROS
  params or YAML config.
