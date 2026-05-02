# The Intelligent Robotic Sous-Chef

**EEEE 585 – Principles of Robotics | Spring 2026 | Track B: Manipulator Arm**

**Team:** Mohammed Ibrahim Mahir & Daura Luqman

---

## Project Overview

The Robotic Sous-Chef is an autonomous kitchen assistant built on the **WidowX-250 robotic arm**. It uses real-time vision from a simulated **Orbbec Astra depth camera** and a **recipe-driven Finite State Machine (FSM)** to collaboratively assist a human chef — scanning for ingredients, fetching them in sequence, handing them off at a designated zone, and autonomously cleaning up when cooking is complete. All work is implemented in **ROS 2 Humble** simulation using **Gazebo Classic** and **MoveIt 2**.

---

## Repository Structure

```
robotic-sous-chef/
├── sous_chef_gazebo/               # Simulation assets package (ament_cmake)
│   ├── worlds/
│   │   └── kitchen.world           # Gazebo SDF world: shelf, jars, camera
│   ├── launch/
│   │   ├── kitchen_sim.launch.py   # Gazebo + MoveIt + camera TF
│   │   └── sous_chef_full.launch.py # Master launch file (full system)
│   ├── CMakeLists.txt
│   └── package.xml
│
├── sous_chef_brain/                # Application nodes package (ament_python)
│   ├── sous_chef_brain/
│   │   ├── perception_node.py      # PointCloud2 processing + ingredient detection
│   │   ├── safety_controller_node.py # Human intrusion detection + speed scaling
│   │   └── sous_chef_node.py       # FSM + MoveGroup motion planner
│   ├── recipes/
│   │   └── salad.yaml              # Sample 3-ingredient recipe
│   ├── resource/
│   │   └── sous_chef_brain
│   ├── setup.py
│   └── package.xml
│
└── README.md
```

---

## System Architecture

The system is organised into three layers:

| Layer | Component | Responsibility |
|-------|-----------|---------------|
| Sensing | Orbbec Astra (simulated) | Publishes PointCloud2 depth data |
| Processing | perception_node | Detects and localises ingredient jars |
| Processing | safety_controller_node | Monitors human proximity, scales velocity |
| Processing | sous_chef_node (FSM) | Reads recipe, coordinates all actions |
| Actuation | MoveIt 2 + MoveGroup | Plans and executes collision-free trajectories |

### FSM States

```
IDLE → INVENTORY_CHECK → FETCH_INGREDIENT → HANDOFF_WAIT → CLEANUP → IDLE
                                    ↕
                               SAFETY_HOLD
```

---

## Prerequisites

| Requirement | Version |
|-------------|---------|
| Ubuntu | 22.04 LTS |
| ROS 2 | Humble Hawksbill |
| Gazebo Classic | 11 (gazebo11) |
| MoveIt 2 | Humble |
| Interbotix ROS 2 Packages | Latest |

### Install Interbotix ROS 2 Packages

```bash
sudo apt install curl
curl 'https://raw.githubusercontent.com/Interbotix/interbotix_ros_manipulators/main/interbotix_ros_xsarms/install/amd64/xsarm_amd64_install.sh' > xsarm_install.sh
chmod +x xsarm_install.sh
./xsarm_install.sh -d humble
```

### Python Dependencies

```bash
pip3 install sensor-msgs-py --break-system-packages
```

---

## Setup & Installation

### 1. Clone the Repository

```bash
cd ~/ros2_ws/src
git clone https://github.com/YOUR_USERNAME/robotic-sous-chef.git
```

### 2. Build the Workspace

```bash
cd ~/ros2_ws
colcon build --packages-select sous_chef_gazebo sous_chef_brain
source install/setup.bash
```

> **Note:** Run `source install/setup.bash` in every new terminal session.

### 3. Verify the Build

```bash
ros2 pkg list | grep sous_chef
```

You should see both `sous_chef_gazebo` and `sous_chef_brain` listed.

---

## Running the System

### Launch the Full Simulation

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch sous_chef_gazebo sous_chef_full.launch.py
```

Wait approximately **20 seconds** for all components to initialise. You should see:

- **Gazebo** window with the kitchen shelf and ingredient jars
- **RViz** window with the WidowX-250 arm and MoveIt planning scene
- Terminal log: `[sous_chef_node]: SousChefNode ready. Waiting for /recipe_path`

### Verify Components Are Running

```bash
# Check all nodes are active
ros2 node list

# Verify camera is publishing
ros2 topic hz /camera/astra/points

# Verify ingredients are detected
ros2 topic echo /detected_ingredients
```

You should see all three jars detected with coordinates close to their known shelf positions.

### Start a Recipe

In a second terminal:

```bash
source ~/ros2_ws/install/setup.bash
ros2 topic pub --once /recipe_path std_msgs/String \
  "{data: '/home/user/ros2_ws/src/robotic-sous-chef/sous_chef_brain/recipes/salad.yaml'}"
```

Monitor the FSM state:

```bash
ros2 topic echo /fsm_state
```

### Acknowledge Each Handoff

After the arm reaches the handoff zone (terminal will print `waiting for /handoff_ack`), confirm the human has collected the ingredient:

```bash
ros2 topic pub --once /handoff_ack std_msgs/Bool "{data: true}"
```

Repeat once for each ingredient (3 times for the salad recipe).

---

## Safety System

The safety controller node continuously monitors the workspace for human intrusion using the depth camera point cloud.

### Safety Policy

| Distance to End-Effector | Response |
|--------------------------|----------|
| d > 0.30 m | Normal operation (speed = 1.0) |
| 0.05 m < d ≤ 0.30 m | Proportional slowdown |
| d ≤ 0.05 m | Emergency stop |

### Testing the Safety System

While the arm is executing a fetch sequence, spawn a sphere in Gazebo to simulate a human hand:

```bash
ros2 service call /spawn_entity gazebo_msgs/srv/SpawnEntity \
  "{name: 'human_hand', \
    xml: '<sdf version=\"1.6\"><model name=\"human_hand\"><static>true</static><link name=\"link\"><visual name=\"v\"><geometry><sphere><radius>0.05</radius></sphere></geometry></visual><collision name=\"c\"><geometry><sphere><radius>0.05</radius></sphere></geometry></collision></link></model></sdf>', \
    initial_pose: {position: {x: 0.15, y: 0.25, z: 0.35}}}"
```

Monitor the safety response:

```bash
ros2 topic echo /speed_override    # Should drop below 1.0
ros2 topic echo /safety_alert      # Should become true if very close
```

Remove the sphere to resume:

```bash
ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity \
  "{name: 'human_hand'}"
```

---

## Configuration

### Changing the Recipe

Recipes are YAML files in `sous_chef_brain/recipes/`. Each step specifies an action (`fetch` or `cleanup`) and an ingredient name matching a jar in the world file.

```yaml
recipe_name: "My Recipe"
steps:
  - step: 1
    action: fetch
    ingredient: jar_A
    label: "Croutons"
  - step: 2
    action: fetch
    ingredient: jar_B
    label: "Dressing"
  - step: 3
    action: cleanup
```

### Adjusting Jar Positions

If jar positions change, update these three files to keep them in sync:

| File | Variable |
|------|----------|
| `kitchen.world` | `<pose>` of each jar model |
| `perception_node.py` | `SHELF_SLOTS` dictionary |
| `safety_controller_node.py` | `STATIC_OBJECTS` list |

### Key Parameters

**perception_node.py**

| Parameter | Default | Description |
|-----------|---------|-------------|
| `SLOT_RADIUS` | 0.20 | Search sphere radius around each shelf slot (m) |
| `MIN_POINTS` | 1 | Minimum cluster points to count as detected |
| `CLUSTER_TOLERANCE` | 0.06 | Euclidean distance for cluster membership (m) |

**safety_controller_node.py**

| Parameter | Default | Description |
|-----------|---------|-------------|
| `SLOW_DIST` | 0.30 | Distance at which arm begins slowing (m) |
| `STOP_DIST` | 0.05 | Distance at which arm fully stops (m) |
| `STATIC_RADIUS` | 0.08 | Exclusion sphere radius per known static object (m) |

**sous_chef_node.py**

| Parameter | Default | Description |
|-----------|---------|-------------|
| `APPROACH_HEIGHT` | 0.18 | How far above a jar to position before descending (m) |
| `GRIPPER_OPEN` | 0.037 | Open gripper joint position |
| `GRIPPER_CLOSED` | 0.022 | Closed gripper joint position |

---

## Quick Command Reference

| Command | Purpose |
|---------|---------|
| `ros2 launch sous_chef_gazebo sous_chef_full.launch.py` | Launch entire system |
| `ros2 topic echo /detected_ingredients` | Monitor ingredient detections |
| `ros2 topic echo /fsm_state` | Monitor FSM state transitions |
| `ros2 topic echo /speed_override` | Monitor velocity scaling |
| `ros2 topic pub --once /recipe_path std_msgs/String "{data: 'PATH'}"` | Start a recipe |
| `ros2 topic pub --once /handoff_ack std_msgs/Bool "{data: true}"` | Acknowledge handoff |
| `ros2 run tf2_ros tf2_echo world astra_depth_optical_frame` | Verify camera TF |
| `ros2 topic hz /camera/astra/points` | Check camera publish rate |
| `colcon build --packages-select sous_chef_gazebo sous_chef_brain` | Rebuild packages |

---

## Troubleshooting

| Symptom | Likely Cause | Fix |
|---------|-------------|-----|
| `/detected_ingredients` is empty | TF not ready | Run `ros2 run tf2_ros tf2_echo world astra_depth_optical_frame` to verify |
| Only 1–2 jars detected | Camera angle occlusion | Increase `SLOT_RADIUS` in perception_node.py |
| FSM skips to CLEANUP with no arm motion | MoveIt IK failing | Check arm is upright in Gazebo/RViz before running recipe |
| Arm not visible in Gazebo | Spawn conflict | Remove duplicate spawn block from launch file |
| Safety triggers with no human present | Jars detected as dynamic | Verify `STATIC_OBJECTS` matches jar positions |

---

## AI Disclosure

Google NotebookLM was used to gather information from ROS 2 Humble documentation. Google Gemini assisted with writing and organisation. Claude (Anthropic) assisted with code development, debugging, and documentation throughout the project.

---

## License

MIT License — see LICENSE file for details.
