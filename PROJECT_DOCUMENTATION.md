# GoAt Butler Robot — Project Documentation

> **Complete technical documentation** of the development process for a ROS2-based café butler robot, from workspace initialization to full autonomous navigation with all 7 milestones covered.
>
> **Platform:** ROS2 Humble · Ignition Gazebo (Fortress) · BehaviorTree.CPP v3 · Nav2  
> **Assessment:** ROS Developer Position — Goat Robotics

---

## Table of Contents

1. [Problem Statement](#1-problem-statement)
2. [Phase 1 — Workspace Planning & Architecture](#2-phase-1--workspace-planning--architecture)
3. [Phase 2 — Core Logic Build (BehaviorTree.CPP v3)](#3-phase-2--core-logic-build-behaviortreecpp-v3)
4. [Phase 3 — Café World (Gazebo Classic → Ignition Migration)](#4-phase-3--café-world-gazebo-classic--ignition-migration)
5. [Phase 4 — Robot Description & Simulation](#5-phase-4--robot-description--simulation)
6. [Phase 5 — Navigation Package (SLAM + Nav2)](#6-phase-5--navigation-package-slam--nav2)
7. [Phase 6 — BT Logic Migration (TurtleSim → Nav2)](#7-phase-6--bt-logic-migration-turtlesim--nav2)
8. [Phase 7 — GUI Development & Segfault Resolution](#8-phase-7--gui-development--segfault-resolution)
9. [Phase 8 — Nav2 Tuning & Robot Refinement](#9-phase-8--nav2-tuning--robot-refinement)
10. [Phase 9 — Speed Optimization & Final Polish](#10-phase-9--speed-optimization--final-polish)
11. [Milestone Coverage Summary](#11-milestone-coverage-summary)
12. [Final Workspace Architecture](#12-final-workspace-architecture)
13. [How to Run](#13-how-to-run)

---

## 1. Problem Statement

The French Door Café requires a robot butler to replace manual food delivery staff. The robot must:

- Start at a **home position** and navigate to the **kitchen** to collect food upon receiving an order
- Deliver food to the specified **customer tables** (table1, table2, table3)
- Return to **home** after completing deliveries
- Handle **7 milestones** of increasing complexity:

| Milestone | Scenario |
|-----------|----------|
| **M1** | Basic delivery: Home → Kitchen → Table → Home (no confirmation) |
| **M2** | Wait for confirmation at kitchen/table; return home on timeout |
| **M3** | (a) Kitchen timeout → return home (b) Table timeout → return to kitchen first, then home |
| **M4** | Cancellation: if en-route to table → kitchen → home; if en-route to kitchen → home |
| **M5** | Multi-table delivery: sequential delivery to all tables, then home |
| **M6** | Multi-table: if table1 times out → skip to table2, table3; go to kitchen before home |
| **M7** | Multi-table: specific table order canceled → skip that table, deliver rest; kitchen before home |

**Key evaluation criteria:** Clean code, generic (non-hardcoded) approach, ROS concepts, proper documentation, and innovative presentation.

---

## 2. Phase 1 — Workspace Planning & Architecture

### Objective
Initialize a ROS2 workspace with a modular package structure following ROS2 best practices.

### Architecture Decisions Made

| Decision | Choice | Rationale |
|----------|--------|-----------|
| Logic framework | BehaviorTree.CPP v3 | Reactive recovery handling; installed with ROS Humble |
| Navigation backend | Nav2 (NavigateToPose) | Industry standard for autonomous navigation |
| Prototyping | TurtleSim first | Validate BT logic without 3D physics complexity |
| Config approach | YAML-based locations | Generic — coordinates editable without recompilation |
| GUI framework | Tkinter → PySide6 (Qt) | Tkinter segfaulted; PySide6 is thread-safe with ROS2 |

### Workspace Structure Planned

```
goAt_ws/
├── src/
│   ├── goat_butler_interfaces/   # Custom msg/srv (Order.msg, Confirm.srv)
│   ├── goat_butler_logic/        # BT brain + GUI + CLI
│   ├── goat_cafe/                # Ignition café world
│   ├── butler_v1_description/    # Robot URDF + Gazebo plugins
│   └── goat_butler_nav/          # Nav2 config, SLAM, navigation launch
```

### Custom ROS2 Interfaces Created

**`Order.msg`**
```
string[] table_ids
string status
```

**`Confirm.srv`**
```
string location_id
---
bool confirmed
```

---

## 3. Phase 2 — Core Logic Build (BehaviorTree.CPP v3)

### Objective
Implement the complete butler behavior using BehaviorTree.CPP v3, initially targeting TurtleSim as the navigation backend.

### BT Node Registry

| Node | Type | Purpose |
|------|------|---------|
| `WaitForOrder` | StatefulAction | Blocks until `/order` topic sets `table_list` on blackboard |
| `NavigateTo` | StatefulAction | Sends goals to Nav2 `NavigateToPose` action (or TurtleSim P-controller) |
| `WaitForConfirmation` | StatefulAction | Creates `/confirm` service server; waits for operator call or timeout |
| `CheckConfirmed` | Condition | Reads `kitchen_ok`/`table_ok` boolean from blackboard |
| `CheckCancel` | Condition | Reads `cancel_flag`; resets after reading |
| `CheckSkipMatch` | Condition | Compares `skip_table` == `current_table`; does NOT reset (allows recovery logic to differentiate) |
| `IterateTables` | SyncAction | Advances `table_index` through `table_list`; returns FAILURE when exhausted |
| `CheckIsLastTable` | Condition | Reads `is_last_table` from blackboard |

### BT Tree Structure (3 Phases Per Order)

```
KeepRunningUntilFailure
└── Sequence [OrderCycle]
    ├── WaitForOrder                    ← Phase 0: Idle
    │
    ├── Fallback [KitchenPhase]         ← Phase 1: Kitchen
    │   ├── ReactiveSequence              (monitors cancel every tick)
    │   │   ├── Inverter(CheckCancel)
    │   │   └── Sequence [KitchenSteps] (MEMORY)
    │   │       ├── NavigateTo kitchen
    │   │       ├── Timeout → WaitForConfirmation kitchen
    │   │       └── CheckConfirmed kitchen_ok
    │   └── KitchenAbort → NavigateTo home → AlwaysFailure
    │
    ├── ForceSuccess                    ← Phase 2: Delivery Loop
    │   └── KeepRunningUntilFailure
    │       └── Sequence [PerTableCycle]
    │           ├── IterateTables
    │           └── Fallback [TableAttempt]
    │               ├── ReactiveSequence (monitors skip + cancel)
    │               │   ├── Inverter(CheckSkipMatch)
    │               │   ├── Inverter(CheckCancel)
    │               │   └── Sequence [TableSteps] (MEMORY)
    │               │       ├── NavigateTo {current_table}
    │               │       ├── Timeout → WaitForConfirmation
    │               │       └── CheckConfirmed table_ok
    │               └── DeliveryRecovery (kitchen visit on cancel/timeout)
    │
    └── NavigateTo home                 ← Phase 3: Return home
```

### ROS2 Interface Map

| Name | Direction | Type | Purpose |
|------|-----------|------|---------|
| `/order` | Subscribe | `Order` | Triggers delivery run |
| `/skip` | Subscribe | `String` | Skips a specific table |
| `/cancel` | Subscribe | `Empty` | Aborts current run |
| `/turtle1/pose` | Subscribe | `turtlesim/Pose` | TurtleSim feedback |
| `/turtle1/cmd_vel` | Publish | `Twist` | TurtleSim drive |
| `/confirm` | Service Server | `Confirm` | Dynamic — only exists while waiting |
| `/butler_status` | Publish | `String` | Live status for GUI |

### Key Build Issues Resolved

| Issue | Root Cause | Fix |
|-------|-----------|-----|
| `FindBehaviorTreeV3.cmake` not found | Wrong CMake package name | Changed to `behaviortree_cpp_v3` |
| `BehaviorTreeFactory` not a member of `BT` | Missing `#include <bt_factory.h>` | Added to `bt_nodes.hpp` |
| Type mismatch on `confirmation_timeout_ms` | BT Timeout node expects `unsigned int`, stored as `int` | Changed `as<int>()` to `as<unsigned int>()` |
| Launch file race condition | Both nodes started simultaneously | Added `TimerAction(period=2.0)` delay |
| `DISPLAY` override in launch file | Hardcoded `DISPLAY=:0` overriding actual `:1` | Removed explicit `DISPLAY` setting |

### TurtleSim P-Controller Design

Two-phase approach for smooth navigation:
1. **Rotate Phase:** If heading error > 5°, rotate in place (`ω = Kₐ × angle_err`)
2. **Translate Phase:** Move at constant velocity with light angular correction

```
Config: linear_speed=1.5, angular_kp=4.0, goal_tolerance=0.3
```

---

## 4. Phase 3 — Café World (Gazebo Classic → Ignition Migration)

### Objective
Migrate the `two_wheeled_robot` Gazebo Classic café world to Ignition Gazebo (Fortress) for ROS2 Humble.

### Migration Summary

| Element | Classic Gazebo | Ignition Gazebo | Action |
|---------|---------------|-----------------|--------|
| SDF version | 1.6 | 1.7 | Updated |
| Simulator | `gzserver` / `gzclient` | `ign gazebo` | Complete rewrite |
| ROS bridge | `gazebo_ros` | `ros_gz_sim` | New launch file |
| Model URIs | `model://cafe` | `GZ_SIM_RESOURCE_PATH` | Set in launch file |
| Walking actors | `libActorPlugin.so` | Not compatible | **Removed** (not needed for butler) |
| Ground plane | `model://ground_plane` | Inline `<model>` block | Explicit SDF model |
| World systems | Implicit | Explicit | Added Physics, UserCommands, SceneBroadcaster |

### New Package: `goat_cafe`

```
goat_cafe/
├── package.xml              ← ros_gz_sim dependency
├── CMakeLists.txt
├── worlds/
│   └── cafe_world.sdf       ← Ignition SDF 1.7, inline ground_plane
├── launch/
│   └── cafe_world.launch.py ← Sets GZ_SIM_RESOURCE_PATH, launches ign gazebo
└── models/
    ├── cafe/                 ← Building mesh + textures (copied from original)
    └── cafe_table/           ← Table mesh + textures (copied from original)
```

### Texture Resolution Fix
Initial launch showed `Could not resolve file [__auto_xx.jpg]` errors. Fixed by adding texture directories to `GZ_SIM_RESOURCE_PATH`:
- `models/cafe/materials/textures/`
- `models/cafe_table/materials/textures/`

---

## 5. Phase 4 — Robot Description & Simulation

### Objective
Create a simulation-ready robot with differential drive, LiDAR, IMU, and odometry for Nav2 compatibility.

### Evolution of Robot Packages

Two robot description packages were developed during the project:

#### 1. `goat_butler_description` (First Attempt)
- Based on `two_wheeled_robot` URDF from the reference café package
- Added Ignition Gazebo plugins: diff-drive, LiDAR, IMU
- Issues encountered: wheel slip, odom drift during turns, mesh URI resolution

#### 2. `butler_v1_description` (Final Robot)
- Custom-designed robot with STL meshes from CAD
- Properly configured for Ignition Gazebo Fortress
- Contains all necessary plugins and bridge configurations

### Key Simulation Issues Resolved

| Issue | Diagnosis | Fix |
|-------|-----------|-----|
| Robot not moving with teleop | Plugin name `gz-sim-*` is Garden/Harmonic, not Fortress | Changed to `ignition-gazebo-*-system` |
| Robot floating in mid-air | STL collision mesh origin misaligned | Fixed collision box origin `xyz="0 0 0.3"` |
| Wheels not gripping ground | `min_depth` not set, grip loss at mathematical point contact | Added `min_depth=0.001`, `kp=10000000` |
| 2× odom rotation drift | `wheel_separation` interpreted as half-track | Doubled value: `0.46` → `0.92` |
| No `odom → base_footprint` TF | `/tf` bridge missing from `ros_gz_bridge` config | Added `/tf` and `/tf_static` bridge topics |
| KDL root inertia warning | `base_link` as root with inertia | Added `base_footprint` as dummy root link |
| `use_sim_time` not set | RSP not using sim time | Added `use_sim_time: True` parameter |

### Final TF Tree (Required for Nav2)

```
map → odom → base_footprint → base_link → lidar
                                         → left_wheel_1
                                         → right_wheel_1
```

---

## 6. Phase 5 — Navigation Package (SLAM + Nav2)

### Objective
Create a full navigation pipeline: SLAM for mapping, then AMCL + Nav2 for autonomous navigation.

### Package: `goat_butler_nav`

```
goat_butler_nav/
├── config/
│   ├── nav2_params.yaml    ← Full Nav2 configuration
│   └── slam_params.yaml    ← SLAM Toolbox configuration
├── launch/
│   ├── slam.launch.py      ← Gazebo + Robot + SLAM Toolbox + RViz
│   └── navigation.launch.py ← Gazebo + Robot + Nav2 + AMCL + RViz
└── maps/
    ├── cafe_map.yaml        ← Saved occupancy grid metadata
    └── cafe_map.pgm         ← Saved map image
```

### Two-Phase Workflow

**Phase A — Mapping (SLAM, one-time):**
1. Launch `slam.launch.py`
2. Teleoperate robot through entire café
3. Save map: `ros2 run nav2_map_server map_saver_cli -f cafe_map`
4. Note kitchen/table coordinates from RViz for `cafe_config.yaml`

**Phase B — Navigation (autonomous):**
1. Launch `navigation.launch.py` (loads saved map via AMCL)
2. Set 2D Pose Estimate in RViz
3. Butler BT node sends `NavigateToPose` goals to Nav2

### Critical Nav2 Issues Resolved

| Issue | Root Cause | Fix |
|-------|-----------|-----|
| `map` frame doesn't exist | `yaml_filename: ""` and no default map path | Added `default_value` pointing to installed map |
| `cafe_map.pgm` not found | Relative `image:` path in YAML | Changed to absolute path in install directory |
| `Empty Tree. Exiting with failure` | `default_nav_to_pose_bt_xml: ""` | Removed empty string → Nav2 uses built-in default BT |
| Odom drift during turns | Low AMCL alpha values; LiDAR weight too low | Increased `odom_alpha1/4: 0.5`, `laser_z_hit: 0.75` |
| `static_layer` in local_costmap | Configured but not listed in plugins | Removed from local_costmap config |

### Café Location Coordinates (from SLAM mapping)

```yaml
locations:
  home:    { x: -2.69, y:  2.65, theta:  0.0 }
  kitchen: { x:  1.59, y:  5.19, theta: -1.57 }
  table1:  { x: -0.95, y: -1.54, theta:  0.0 }
  table2:  { x: -0.30, y: -5.53, theta:  3.14 }
  table3:  { x:  1.42, y: -5.56, theta:  0.0 }
confirmation_timeout_ms: 10000
```

---

## 7. Phase 6 — BT Logic Migration (TurtleSim → Nav2)

### Objective
Migrate the `NavigateTo` BT node from TurtleSim P-controller to Nav2's `NavigateToPose` action client.

### What Changed

| Component | TurtleSim Version | Nav2 Version |
|-----------|-------------------|--------------|
| Navigation | P-controller → `/turtle1/cmd_vel` | `NavigateToPose` action client |
| Pose feedback | `/turtle1/pose` subscriber | Nav2 action result callback |
| Dependencies | `turtlesim`, `geometry_msgs` | `nav2_msgs`, `rclcpp_action` |
| Goal format | `Pose2D` (x, y) | `geometry_msgs::PoseStamped` with quaternion |

### Dual Launch Files (Both Work with Same BT Logic)

| Launch File | Backend | Command |
|-------------|---------|---------|
| `butler.launch.py` | TurtleSim | `ros2 launch goat_butler_logic butler.launch.py` |
| `butler_nav.launch.py` | Nav2 + Gazebo | `ros2 launch goat_butler_logic butler_nav.launch.py` |

### New Robot Package Integration
The `donar_robot_description` package was brought in as an alternative robot model, but the final solution uses `butler_v1_description` for the Gazebo simulation, while `goat_butler_logic` remains backend-agnostic.

---

## 8. Phase 7 — GUI Development & Segfault Resolution

### Objective
Create an operator control panel with buttons for all order/confirm/skip/cancel operations.

### The Segfault Saga

The Tkinter-based GUI (`butler_gui.py`) suffered persistent segmentation faults across **multiple debugging sessions**:

| Attempt | Strategy | Result |
|---------|----------|--------|
| 1 | Background thread + `rclpy.spin()` | Double-spin collision → SIGSEGV |
| 2 | `MultiThreadedExecutor` + polling | Still crashed |
| 3 | `install_signal_handlers=False` | Parameter not supported in Humble |
| 4 | `SignalHandlerOptions.NO` + `root.after()` | Still segfaulted on `tk.Tk()` init |
| 5 | Conservative spin (20ms interval, try/except) | Still crashed — determined to be display driver conflict |

### Root Cause
The segfault occurred at the `tk.Tk()` initialization level — a conflict between Tkinter's Xlib/Tcl interpreter, ROS2's C++ bindings, and the system's EGL/display drivers (Wayland + libEGL errors). **No code fix could resolve it.**

### Solution: Three Alternatives Implemented

| Option | Technology | Status |
|--------|-----------|--------|
| **A** | `ros2 topic pub` / `ros2 service call` | ✅ Works immediately, no code needed |
| **B** | Terminal CLI (`butler_cli.py`) | ✅ Built — pure `input()` loop, no display stack |
| **C** | PySide6 (Qt) GUI | ✅ Final solution — robust, modern, thread-safe |

### Final GUI: PySide6 (`butler_gui.py`)

| Section | Function | ROS Interface |
|---------|----------|---------------|
| 📋 Send Order | Single table buttons + multi-table checkboxes | Publishes `Order` → `/order` |
| ✅ Confirm Arrival | Kitchen + 3 table buttons | Async service call → `/confirm` |
| ⏭️ Skip Table | One button per table | Publishes `String` → `/skip` |
| 🛑 Cancel | Emergency stop button | Publishes `Empty` → `/cancel` |
| 📟 Activity Log | Read-only live status feed | Subscribes to `/butler_status` |

**Key design:** QTimer-based `rclpy.spin_once()` every 10ms — no background threads, no signal conflicts.

---

## 9. Phase 8 — Nav2 Tuning & Robot Refinement

### Objective
Tune Nav2 parameters for reliable navigation within the café environment.

### `butler_v1_description` Fixes Applied

| Parameter | Before | After | Why |
|-----------|--------|-------|-----|
| Base mass | 514 kg | 10 kg | Realistic physics |
| Plugin namespace | `gz-sim-*` | `ignition-gazebo-*` | Fortress compatibility |
| `base_footprint` | Missing | Added | Nav2 TF chain requirement |
| `use_sim_time` | Not set | `true` | Clock sync with simulation |
| RViz link reference | `lidar_1` | `lidar` | Match actual URDF link name |
| `/tf` bridge | Missing | Added | `odom→base_footprint` TF |
| Wheel joint Z | `-0.05` | `-0.07` → reverted | Ground contact tuning |
| Base friction | Default | `0.00001` | Base extrusions act as casters |
| Spawn Z | `0.32` | `0.32` (collision box fixed) | Collision box origin was the issue |

### AMCL Tuning for Odom Drift

| Parameter | Before | After | Effect |
|-----------|--------|-------|--------|
| `odom_alpha1` | 0.2 | 0.5 | AMCL distrusts rotation-from-rotation |
| `odom_alpha4` | 0.2 | 0.5 | AMCL distrusts rotation-from-translation |
| `laser_z_hit` | 0.5 | 0.75 | 75% weight on LiDAR scan matching |
| `laser_z_rand` | 0.5 | 0.15 | Less weight on random noise |
| `max_particles` | 2000 | 3000 | Better pose tracking during turns |
| `update_min_a` | 0.2 rad | 0.1 rad | AMCL corrects twice as often |

---

## 10. Phase 9 — Speed Optimization & Final Polish

### Objective
Increase robot navigation speed and finalize all milestones.

### Speed Parameters Updated

| Parameter | Before | After |
|-----------|--------|-------|
| `max_vel_x` | 0.20 m/s | 0.45 m/s |
| `max_vel_theta` | 1.5 rad/s | 2.0 rad/s |
| `acc_lim_x` | 2.5 m/s² | 3.2 m/s² |
| `acc_lim_theta` | 3.2 rad/s² | 4.0 rad/s² |
| Controller frequency | 20 Hz | 25 Hz |
| Velocity smoother limits | Matched to old DWB | Synchronized with new DWB values |

### Milestone 6 & 7 — Deferred Kitchen Return Logic

Extended the BT and C++ nodes to handle the "visit kitchen before home" requirement:
- Added `needs_kitchen_return` blackboard flag
- **Skip/Timeout:** Flag is set, robot continues to next table
- **Cancel:** Flag is set, robot breaks loop immediately
- **After loop:** If flag is true, robot visits kitchen before going home

---

## 11. Milestone Coverage Summary

| # | Scenario | BT Implementation | Status |
|---|----------|-------------------|--------|
| **M1** | Basic delivery (no confirmation) | Operator presses Confirm immediately; same generic flow | ✅ Covered |
| **M2** | Wait for confirmation; timeout → home | `Timeout` decorator wraps `WaitForConfirmation`; `KitchenAbort` returns home | ✅ Covered |
| **M3a** | Kitchen timeout → return home | `KitchenAbort` fires on timeout | ✅ Covered |
| **M3b** | Table timeout → kitchen first → home | `DeliveryRecovery` → `NavigateTo kitchen` on timeout | ✅ Covered |
| **M4** | Cancel: table-route → kitchen → home; kitchen-route → home | `CheckCancel` in both `ReactiveSequences`; different recovery paths | ✅ Covered |
| **M5** | Multi-table sequential delivery | `IterateTables` node advances through `table_list` | ✅ Covered |
| **M6** | Multi-table: table1 timeout → skip, deliver rest, kitchen before home | `DeliveryRecovery` + `needs_kitchen_return` flag + `CheckIsLastTable` | ✅ Covered |
| **M7** | Skip specific table via GUI, deliver rest, kitchen before home | `CheckSkipMatch` distinguishes skip from cancel in `RecoveryDecision` | ✅ Covered |

---

## 12. Final Workspace Architecture

```
goAt_ws/
├── src/
│   ├── goat_butler_interfaces/          # Custom Order.msg, Confirm.srv
│   │   ├── msg/Order.msg
│   │   └── srv/Confirm.srv
│   │
│   ├── goat_butler_logic/               # The "Brain" — BT + GUI + CLI
│   │   ├── behavior_trees/
│   │   │   └── butler_tree.xml          # Full 7-milestone BT
│   │   ├── config/
│   │   │   └── cafe_config.yaml         # Locations + timeout config
│   │   ├── src/
│   │   │   ├── bt_nodes.hpp             # BT node declarations
│   │   │   ├── bt_nodes.cpp             # BT node implementations
│   │   │   └── main.cpp                 # ROS2 node + BT executor
│   │   ├── goat_butler_logic/
│   │   │   ├── butler_gui.py            # PySide6 operator GUI
│   │   │   └── butler_cli.py            # Terminal CLI fallback
│   │   └── launch/
│   │       ├── butler.launch.py         # TurtleSim + BT brain
│   │       └── butler_nav.launch.py     # Nav2 + Gazebo + BT brain
│   │
│   ├── butler_v1_description/           # Robot URDF + sim plugins
│   │   ├── urdf/
│   │   │   ├── butler_v1.xacro          # Main URDF
│   │   │   └── butler_v1.gazebo         # Ignition plugins
│   │   ├── meshes/                      # STL models
│   │   ├── config/
│   │   │   └── ros_gz_bridge_gazebo.yaml
│   │   └── launch/
│   │       └── gazebo.launch.py         # Gazebo + RSP + bridge
│   │
│   ├── goat_cafe/                       # Ignition café world
│   │   ├── worlds/cafe_world.sdf
│   │   ├── models/                      # Café + table meshes
│   │   └── launch/cafe_world.launch.py
│   │
│   └── goat_butler_nav/                 # Nav2 configuration
│       ├── config/
│       │   ├── nav2_params.yaml         # Full Nav2 params
│       │   └── slam_params.yaml         # SLAM Toolbox params
│       ├── maps/
│       │   ├── cafe_map.yaml            # Saved map metadata
│       │   └── cafe_map.pgm             # Saved occupancy grid
│       └── launch/
│           ├── slam.launch.py
│           └── navigation.launch.py
```

---

## 13. How to Run

### Prerequisites
```bash
sudo apt install ros-humble-nav2-msgs ros-humble-navigation2 ros-humble-nav2-bringup \
                 ros-humble-ros-gz-sim ros-humble-ros-gz-bridge \
                 ros-humble-slam-toolbox ros-humble-teleop-twist-keyboard
pip install PySide6
```

### Build
```bash
cd ~/goAt_ws
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### Option A — TurtleSim Mode (Logic Prototyping)
```bash
# Terminal 1
ros2 launch goat_butler_logic butler.launch.py

# Terminal 2 — GUI
ros2 run goat_butler_logic butler_gui
```

### Option B — Full Navigation Mode (Gazebo + Nav2)

**Step 1 — SLAM (one-time, to create the map):**
```bash
# Terminal 1
ros2 launch goat_butler_nav slam.launch.py

# Terminal 2
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Terminal 3 (when map is complete)
ros2 run nav2_map_server map_saver_cli -f ~/goAt_ws/src/goat_butler_nav/maps/cafe_map
```

**Step 2 — Autonomous Navigation:**
```bash
# Terminal 1 — Full navigation stack
ros2 launch goat_butler_logic butler_nav.launch.py

# Terminal 2 — GUI
ros2 run goat_butler_logic butler_gui
```

> In RViz, set the **2D Pose Estimate** at the robot's starting location before sending orders.

### Interacting with the Robot (Terminal Commands)
```bash
# Send an order
ros2 topic pub --once /order goat_butler_interfaces/msg/Order \
  '{status: "new", table_ids: ["table1", "table2", "table3"]}'

# Confirm at kitchen
ros2 service call /confirm goat_butler_interfaces/srv/Confirm \
  '{location_id: "kitchen"}'

# Skip table2
ros2 topic pub --once /skip std_msgs/msg/String '{data: "table2"}'

# Cancel current run
ros2 topic pub --once /cancel std_msgs/msg/Empty '{}'
```

---

> **Author:** Kavish  
> **Repository:** [GitHub — Kavish56345/goat_butler](https://github.com/Kavish56345/goat_butler)  
> **Date:** March 2026
