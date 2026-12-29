# topographic_planner

2.5D global path planner for ROS 2 (Jazzy).

Drop-in replacement for Nav2's `ComputePathToPose` action server.
Instead of a `GlobalPlanner` plugin (which only receives a 2D costmap), `topographic_planner_node` hosts `compute_path_to_pose` directly so it can consume a `grid_map_msgs/msg/GridMap` containing separate **elevation** and **traversability** layers.

**Contents**
- [topographic\_planner](#topographic_planner)
  - [Overview](#overview)
    - [2.5D A\* global path planner](#25d-a-global-path-planner)
    - [Guarded gradient-descent smoother](#guarded-gradient-descent-smoother)
    - [Offline point cloud preprocessor](#offline-point-cloud-preprocessor)
  - [ROS 2 interfaces](#ros-2-interfaces)
    - [GridMap notes](#gridmap-notes)
    - [`/grid_map` source](#grid_map-source)
  - [Setup \& build](#setup--build)
    - [`topographic_planner`](#topographic_planner-1)
    - [Offline map preprocessor](#offline-map-preprocessor)
  - [Usage](#usage)
    - [Planner node](#planner-node)
    - [Map preprocessor](#map-preprocessor)
  - [Running tests](#running-tests)
    - [C++ unit tests \& ROS 2 integration tests](#c-unit-tests--ros-2-integration-tests)
    - [Python map preprocessor tests](#python-map-preprocessor-tests)


## Overview

### 2.5D A\* global path planner

`pathfinder::Pathfinder`: 8-connected grid search using an octile-distance heuristic (`weight_heuristic`) and per-edge cost:

$$
\text{cost} = w_{\text{grad}} \left| \frac{\Delta z}{d_{xy}} \right| + w_{xy} \, d_{xy} + w_{\text{trav}} \, \text{trav}
$$

Transitions with `|dz / xy_dist| >= max_gradient` (uphill or downhill) and cells with `trav >= 253` or `NaN` are impassable.

### Guarded gradient-descent smoother

`smoother::smooth`: Optional post-processing with configurable data fidelity (`w_data`), 1st-order Laplacian smoothness (`w_smooth`), traversability gradient (`w_trav`), and squared slope gradient along the path (`w_slope`).

Candidate updates use backtracking line search and enforce non-lethal clearance, a traversability increase budget (`max_trav_increase`), and `max_grad`.
The start/end waypoints are maintained.

### Offline point cloud preprocessor

`tools/process_map.py`: Additional tool to convert a raw point cloud (`.e57`, `.pcd`) into a compatible `GridMap` rosbag2.
Performs statistical outlier filtering, optional origin normalization, 2.5D plane-fit roughness, and Nav2-compatible obstacle inflation (`254` lethal, `253` inscribed, `1–252` exponential decay)

## ROS 2 interfaces

| Interface | Name | Type | Notes |
| --- | --- | --- | --- |
| Action Server | `compute_path_to_pose` | `nav2_msgs/action/ComputePathToPose` | Drop-in Nav2 endpoint; populates `path`, `planning_time`, `error_code`, and `error_msg`. |
| Subscription | `grid_map` | `grid_map_msgs/msg/GridMap` | QoS: `transient_local`, depth `1`. Supports both latched static maps and dynamic updates (including resized bounds). |
| Publisher | `plan` | `nav_msgs/msg/Path` | QoS: depth `1`. Publishes successful plans only when subscribed. |
| Publisher | `search_tree` | `visualization_msgs/msg/MarkerArray` | QoS: depth `1`. Publishes one batched `LINE_LIST` per search (including failed searches) only when subscribed and `publish_search_tree: true`. |

### GridMap notes

- The `/grid_map` publisher must configure QoS with **`transient_local`** durability (not `volatile`).
- `GridMap` messages must populate `basic_layers` (e.g., `["elevation", "traversability"]`).
- Traversability scale follows `nav2_costmap_2d` conventions:
  - `0`: free/smooth
  - `1–252`: passable cost
  - `253`: `INSCRIBED_INFLATED_OBSTACLE`
  - `254`: `LETHAL_OBSTACLE` impassable
  - `NaN`: unknown/impassable
- In `ComputePathToPose/goal`,  `use_start: false` looks up `robot_base_frame` in the map frame via TF2; `use_start: true` transforms `goal.start` into the map frame. `planner_id` is ignored.
- Output waypoints sample `pose.position.z` from the elevation layer so paths follow the terrain in RViz2 while remaining compatible with standard 2D Nav2 controllers. The final pose preserves the transformed goal orientation.
- Start and goal waypoints snap to the centers of their containing grid cells.

### `/grid_map` source

`topographic_planner_node` is intentionally decoupled from how the `GridMap` is produced and does not ship a runtime map-publishing node of its own.
Any node that publishes `grid_map_msgs/msg/GridMap` matching the above contract is compatible with the planner:

- **Static / one-time pre-processed maps:** Pre-process a terrain scan offline into a rosbag2 (e.g., using `tools/process_map.py`), then publish it once (e.g., via `grid_map_loader`, `ros2 bag play` with a `transient_local` QoS override, or a simple custom node using `grid_map_ros::GridMapRosConverter::loadFromBag()`).
- **Live-updating / expanding maps:** Swap in a dynamic terrain mapper (e.g., `elevation_mapping`, `elevation_mapping_cupy`, or a custom SLAM/fusion node) publishing periodic updates on `/grid_map` with `transient_local` durability.

## Setup & build

### `topographic_planner`

Install dependencies (ROS 2 Jazzy) and build with `colcon`:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths . --ignore-src -r -y
colcon build --packages-select topographic_planner
source install/setup.bash
```

### Offline map preprocessor

The offline converter requires ROS 2 Jazzy's Python packages (`rclpy`, `rosbag2_py`, `grid_map_msgs`) on `PYTHONPATH`, and `tools/requirements.txt`:

```bash
source /opt/ros/jazzy/setup.bash
python3 -m venv env
source env/bin/activate
pip install -r tools/requirements.txt
```

## Usage

### Planner node

```bash
ros2 launch topographic_planner topographic_planner.launch.py
```

All planner and smoother parameters are documented in `config/planner_params.yaml`.

`topographic_planner.launch.py` automatically transitions the lifecycle node through `configure` → `activate`.
If you manage lifecycle transitions via `nav2_lifecycle_manager` instead, launch the `topographic_planner_node` executable directly without those transition events.

Two options for integrating with Nav2:

1. **Replace `planner_server` directly:** Omit `planner_server` from your Nav2 bringup and run `topographic_planner_node` on the default `compute_path_to_pose` action name.
2. **Run alongside `planner_server`:** Remap `compute_path_to_pose` on `topographic_planner_node` (e.g., to `compute_topographic_path`) and point your Nav2 Behavior Tree's `ComputePathToPose` node at it via `server_name="compute_topographic_path"`.

### Map preprocessor

```bash
source /opt/ros/jazzy/setup.bash
source env/bin/activate
python tools/process_map.py <input.{e57,pcd}> <output_bag_dir> \
  --config tools/process_map_params.yaml \
  [--overwrite]
```

Parameters are documented in `tools/process_map_params.yaml`.

If origin normalization (`normalize_z` / `normalize_xy`) is enabled, the exact applied shift and its inverse (`world -> map` translation) are written to `<output_bag_dir>/processing_info.yaml`.

## Running tests

### C++ unit tests & ROS 2 integration tests

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select topographic_planner --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
colcon test --packages-select topographic_planner
colcon test-result --verbose
```

### Python map preprocessor tests

```bash
source /opt/ros/jazzy/setup.bash
source env/bin/activate
pytest tools/tests -v

# Optionally run the end-to-end smoke test against a real .e57 or .pcd scan:
pytest tools/tests -v --test-cloud /path/to/scan.e57
```

When `build/topographic_planner/verify_grid_map_bag` is built, `pytest` automatically runs the cross-language C++ `GridMapRosConverter::loadFromBag` + `Pathfinder` + `smoother` round-trip test.
