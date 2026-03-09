# GoAt Butler — Autonomous Restaurant Service Robot

A comprehensive ROS 2 workspace for an autonomous butler robot designed for the **French Door Café**. This system manages multi-table food delivery using **BehaviorTree.CPP** for high-level logic and **Nav2** for reliable autonomous navigation in a simulated Gazebo environment.

## 1. Overview
The **GoAt Butler** robot automates the workflow of a restaurant butler:
1.  **Idle**: Waits at the "home" position for an order.
2.  **Kitchen**: Travels to the kitchen to collect food and waits for host confirmation.
3.  **Delivery**: Navigates to one or more tables (table1, table2, table3) sequentially.
4.  **Recovery**: Handles timeouts, manual skips, and cancellations according to 7 distinct business milestones.
5.  **Return**: Returns to the kitchen (if needed) and then to the home station.

### Key Features
- **Behavior Tree Integration**: Complex state management using `BehaviorTree.CPP v3`.
- **Nav2 Stack**: Fully tuned SLAM and autonomous navigation using DWB local planner.
- **PySide6 GUI**: A modern, thread-safe operator panel for the restaurant host.
- **Multi-Milestone Support**: Logic covers skips, timeouts, and multi-order sequencing.

---

## 2. Environment & Prerequisites
- **OS**: Ubuntu 22.04 LTS (Jammy Jellyfish)
- **ROS 2 Distribution**: Humble Hawksbill
- **Simulation**: Ignition Gazebo (Citadel/Fortress)
- **Python Dependencies**: `PySide6` (for GUI), `yaml-cpp` (for config)

### Install Dependencies
```bash
# Update rosdep
sudo rosdep init
rosdep update

# Install workspace dependencies
rosdep install -i --from-path src --rosdistro humble -y

# Ensure PySide6 is installed
pip3 install PySide6
```

---

## 3. Workspace Architecture
```text
goAt_ws/src/
├── goat_butler_logic       # The "Brain" (C++ BT Nodes + Behavior Tree XML)
│   ├── behavior_trees/     # XML tree definitions (butler_tree.xml)
│   ├── goat_butler_logic/  # Python GUI (PySide6) and CLI tools
│   ├── src/                # C++ custom BT node implementations
│   └── config/             # Café coordinates (cafe_config.yaml)
├── goat_butler_nav         # Navigation configuration
│   ├── config/             # Nav2 params (DWB, Planner, Costmaps)
│   ├── maps/               # Pre-saved pgm/yaml maps for AMCL
│   └── launch/             # SLAM and Navigation launch files
├── butler_v1_description   # Robot assets
│   ├── urdf/               # Robot model (butler_v1.urdf)
│   ├── worlds/             # Gazebo worlds (butler_world.sdf)
│   └── launch/             # Gazebo simulation launch
├── goat_butler_interfaces  # Custom ROS 2 interfaces
│   ├── msg/                # Order.msg (table lists)
│   └── srv/                # Confirm.srv (location confirmation)
└── goat_cafe               # Shared café environment assets
```

---

## 4. Build Instructions
```bash
# Navigate to workspace root
cd ~/goAt_ws

# Build all packages
colcon build --symlink-install

# Source the workspace
source install/setup.bash
```

---

## 5. Usage / Quick Start

### Step 1: Launch Simulation & Navigation
This starts Gazebo, the robot, Nav2, and the Behavior Tree brain.
```bash
ros2 launch goat_butler_logic butler_nav.launch.py
```

### Step 2: Open Operator GUI
In a new terminal (sourced), launch the host control panel.
```bash
ros2 run goat_butler_logic butler_gui
```

### Step 3: Trigger a Delivery
In the GUI:
1. Select **TABLE1** (or multiple tables).
2. Click **SEND ORDER**.
3. Once the robot reaches the kitchen, click **CONFIRM KITCHEN**.
4. Once it reaches the table, click **CONFIRM TABLE**.

---

## 6. ROS 2 API Reference

### Key Nodes
| Node Name | Package | Type | Description |
|---|---|---|---|
| `butler_node` | `goat_butler_logic` | C++ | Executes the Behavior Tree and sends Nav2 goals. |
| `butler_gui` | `goat_butler_logic` | Python | PySide6 Host interface for ordering and confirming. |
| `bt_navigator` | `nav2_bt_navigator` | C++ | Nav2's low-level tree executor. |

### Interfaces
| Name | Type | Interface | Description |
|---|---|---|---|
| `/order` | Topic (Pub) | `goat_butler_interfaces/Order` | New delivery requests from host. |
| `/skip` | Topic (Pub) | `std_msgs/String` | Requests to skip a specific table. |
| `/cancel` | Topic (Pub) | `std_msgs/Empty` | Aborts current run immediately. |
| `/confirm` | Service (Srv)| `goat_butler_interfaces/Confirm` | Confirms robot arrival at a waypoint. |
| `/butler_status` | Topic (Sub) | `std_msgs/String` | Human-readable log of robot's activity. |

---

## 7. Troubleshooting
- **GUI Segmentation Fault**: This workspace uses PySide6 with `SignalHandlerOptions.NO` to prevent ROS2 from clashing with the Qt event loop. Always use this option when modifying the GUI entry point.
- **Robot Not Moving**: Ensure you have provided a **2D Pose Estimate** in RViz on startup so AMCL can localize the robot on the map.
- **BT Goal Rejected**: Check if the Nav2 action server is ready. The `butler_node` includes a 10s delay on launch to ensure Nav2 is warmed up.
- **Speed Limits**: To adjust the butler's speed, edit `src/goat_butler_nav/config/nav2_params.yaml` under the `max_vel_x` parameter.
