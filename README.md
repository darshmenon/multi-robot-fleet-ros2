# multi-robot-fleet-ros2

[![CI](https://github.com/darshmenon/multi-robot-fleet-ros2/actions/workflows/ci.yml/badge.svg)](https://github.com/darshmenon/multi-robot-fleet-ros2/actions/workflows/ci.yml)
![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)

A ROS 2 monorepo for multi-robot fleet management, combining autonomous mobile robots (AMRs), mobile manipulators (UR3), and fleet coordination via Open-RMF.

**What it does:** AMRs navigate a warehouse with Nav2 and SLAM, hand payloads to a UR3 arm, and take natural-language pick-and-place commands through an LLM planner. Open-RMF handles fleet coordination. Parts are verified in simulation or with stubbed unit tests only; see the Roadmap for what is still unproven.

<!-- TODO: add a GIF of the AMR to UR3 handoff in Gazebo: docs/assets/handoff.gif -->

## Architecture

```mermaid
flowchart LR
    User([Operator / NL command]) --> LLM[ur_llm_planner<br/>Ollama or Claude]
    LLM --> HC[Handoff coordinator FSM]
    RMF[Open-RMF<br/>schedule + dispatcher] --> FA[diff_drive_fleet_adapter]
    FA -->|navigate_to_pose| NAV[Nav2 + SLAM<br/>diff_drive_robot AMRs]
    HC --> NAV
    HC --> MOVEIT[MoveIt 2<br/>UR3 + gripper]
    HC --> LLM
    FH[fleet_health / deadlock_recovery<br/>collision_monitor] -.monitors.-> NAV
    FH -.doctor findings.-> DOC[/fleet/doctor/*/]
```

## AMR to UR3 handoff

```mermaid
sequenceDiagram
    participant A as AMR (Nav2)
    participant H as Handoff coordinator
    participant L as LLM planner
    participant U as UR3 (MoveIt 2)
    A->>H: arrived at handoff zone
    H->>L: /vla_instruction (pick box from AMR)
    L->>U: action sequence
    U->>U: pick, place
    U-->>H: done
    H-->>L: /vla/task_feedback
    H->>A: continue delivery
```

---

## Repository Structure

```
multi-robot-fleet-ros2/
├── mobile_robots/               # AMR navigation and mobile pick-place robots
│   ├── diff_drive_robot-main/   # AMR (Differential Drive) with Nav2 and SLAM
│   └── pickplace_rl_mobile/     # Mobile Manipulator with RL-based pick & place
│
├── manipulation/                # Arm descriptions, MoveIt config, and demos
│   ├── ur_description/          # UR3 URDF/xacro robot description
│   ├── onrobot_description/     # OnRobot gripper description
│   ├── robotiq_description/     # Robotiq gripper description
│   ├── robotiq_2f_85_gripper_visualization/
│   ├── moveit_config/           # MoveIt 2 configuration for UR3
│   └── ur_moveit_demos/         # MoveIt planning and execution demos
│
├── fleet_management/            # Multi-robot fleet coordination
│   └── rmf_demos/               # Open-RMF demos and fleet adapter
│
├── simulation/                  # Gazebo simulation environments
│   └── ur_gazebo/               # Warehouse and pick & place worlds (Gazebo Harmonic/GZ)
│
├── ai_skills/                   # AI-powered robot capabilities
│   └── ur_data_collector/       # Data collection for robot learning
│
├── interfaces/                  # Shared ROS 2 message/service interfaces
│   └── ur_interfaces/
│
├── tests/                       # Unit tests (test_*.py), planner evaluator, sim scripts
│   └── testing/
│
├── TODO.md
└── setup.sh
```

---

## Packages Overview

### Mobile Robots & AMRs
| Package | Description |
|---|---|
| `diff_drive_robot-main` | Autonomous Mobile Robot (AMR) platform with Nav2, SLAM Toolbox, and multi-robot coordination support. |
| `pickplace_rl_mobile` | Mobile Manipulator platform using Reinforcement Learning policies for intelligent warehouse pick & place. |

### Manipulation
| Package | Description |
|---|---|
| `ur_description` | UR3 robot URDF and xacro description |
| `moveit_config` | MoveIt 2 config — planning pipelines, kinematics, controllers |
| `ur_moveit_demos` | Demo nodes for planning, execution, and custom motions |
| `robotiq_description` | Robotiq 2F-85 gripper URDF |
| `onrobot_description` | OnRobot gripper description |

| Perception |
|:---:|
| <img src="docs/assets/manipulation/ur3_pointcloud_rviz.png" alt="UR3 with gripper and point cloud in RViz" width="260"><br>UR3 with gripper and depth point cloud in RViz |

### Fleet Management
| Package | Description |
|---|---|
| `rmf_demos` | Open-RMF fleet adapter, task dispatcher, and map demos for heterogeneous fleet coordination. |
| `diff_drive_fleet_adapter` | Custom Open-RMF fleet adapter for `diff_drive_robot` — talks directly to its namespaced Nav2 `navigate_to_pose` action and tf, no REST layer. Connects to the RMF schedule node; end-to-end task dispatch against real Nav2 navigation is not yet verified (see Roadmap). |

### Multi-Agent Path Finding (MAPF)
| Component | Description |
|---|---|
| `cbs_planner.py` | Conflict-Based Search over a downsampled `/map`: computes joint conflict-free grid paths for a batch of robots and sends each as dense waypoints to Nav2 `NavigateThroughPoses`. Complements the reactive `priority_collision_avoidance.py`. See the docstring in `mobile_robots/diff_drive_robot-main/scripts/cbs_planner.py` for parameters and usage. |

### Simulation
| Package | Description |
|---|---|
| `ur_gazebo` | Gazebo worlds and simulation setup. Optimized for Gazebo Harmonic (GZ). Includes warehouse and pick & place environments. |

### AI Skills
| Package | Description |
|---|---|
| `ur_data_collector` | ROS 2 node for collecting training data from robot demos |
| `ur_llm_planner` | Natural-language motion planner — converts free-text commands to UR arm action sequences via a local Ollama model (default) or Anthropic Claude. Wired into the handoff coordinator FSM via `/vla_instruction` / `/vla/task_feedback`. |

---

## Getting Started

### Prerequisites
- ROS 2 Humble
- MoveIt 2
- Nav2
- Gazebo Harmonic (GZ)
- Open-RMF Core

### Open-RMF Setup (Avoiding Gazebo Conflicts)
If you are using Gazebo Harmonic/GZ, avoid installing the full `ros-humble-rmf-dev` package as it may conflict with Gazebo Classic. Instead, install the core components:

```bash
sudo apt install -y \
  ros-humble-rmf-traffic \
  ros-humble-rmf-traffic-ros2 \
  ros-humble-rmf-fleet-adapter \
  ros-humble-rmf-fleet-adapter-python \
  ros-humble-rmf-fleet-msgs \
  ros-humble-rmf-task \
  ros-humble-rmf-task-ros2 \
  ros-humble-rmf-task-msgs \
  ros-humble-rmf-task-sequence \
  ros-humble-rmf-building-map-msgs \
  ros-humble-rmf-utils \
  ros-humble-rmf-api-msgs \
  ros-humble-rmf-websocket
```

### Build
```bash
cd multi-robot-fleet-ros2
colcon build --symlink-install
source install/setup.bash
```

### Launch AMR (Nav2 + SLAM)
```bash
ros2 launch diff_drive_robot-main bringup.launch.py
```

### Launch UR3 with MoveIt
```bash
ros2 launch moveit_config ur3_moveit.launch.py
```

### Launch Fleet Demo (Open-RMF)
```bash
ros2 launch rmf_demos office.launch.xml headless:=true
```
Note: `use_reservation_node` and `use_mutex_group_supervisor` default to `false` since the apt-packaged `rmf_fleet_adapter` (2.1.8) doesn't ship `rmf_reservation_node` or the `mutex_group_supervisor` executable. This launches only the fleet-coordination stack; `ros2 launch rmf_demos_gz office.launch.xml` is meant to add simulated robots but currently fails — its `office.world` uses Classic-era `model://` Fuel URIs (including the robot model itself) that Harmonic's `gz sim` can't resolve.

### Launch RMF Fleet Adapter for diff_drive_robot
```bash
ros2 launch diff_drive_fleet_adapter fleet_adapter.launch.xml use_sim_time:=false
```
Connects directly to `diff_drive_robot`'s namespaced Nav2 `navigate_to_pose` action and tf (no REST fleet manager). Confirmed to register with the RMF schedule node above; dispatching a real RMF task against a live `diff_drive_robot` Nav2 stack has not yet been tested end-to-end. Uses a hand-authored seed nav graph (`diff_drive_fleet_adapter/config/nav_graphs/0.yaml`) based on `diff_drive_robot`'s `config/locations.yaml`, not a Traffic Editor export — see the Roadmap.

### Launch LLM Planner (Ollama)
Install and start Ollama, then pull a model:
```bash
ollama pull llama2   # or mistral, llama3.2, etc.
```

Launch the planner node (defaults to `llama2` on `http://localhost:11434`):
```bash
ros2 launch ur_llm_planner llm_planner.launch.py

# Different model
ros2 launch ur_llm_planner llm_planner.launch.py model:=mistral

# Anthropic Claude fallback
ros2 launch ur_llm_planner llm_planner.launch.py backend:=anthropic model:=claude-haiku-4-5-20251001
```

Send a natural language command directly:
```bash
ros2 service call /ur/execute_command ur_interfaces/srv/ExecuteCommand \
  '{command: "pick the red box from the AMR and place it on the shelf"}'
```

Or trigger via the handoff coordinator (the planner subscribes to `/vla_instruction` automatically):
```bash
ros2 topic pub --once /vla_instruction std_msgs/msg/String \
  '{data: "pick the box_A from the AMR and place it on the shelf"}'
```

### Evaluate planner accuracy
Run the offline accuracy evaluator against a live Ollama instance (no ROS 2 needed):
```bash
python3 tests/eval_planner_accuracy.py

# Different model or URL
python3 tests/eval_planner_accuracy.py --model mistral
python3 tests/eval_planner_accuracy.py --url http://192.168.1.10:11434 --model llama3.2

# Show full plan output for every test case
python3 tests/eval_planner_accuracy.py --verbose
```

Checks each plan for: valid JSON, known actions only, correct gripper ordering (open before close), starts with a named pose, ends at home, and valid Cartesian field types.
Exit code 0 if ≥ 60% of checks pass, 1 otherwise — suitable for CI.

### Fleet doctor (offline checks)
`mobile_robots/diff_drive_robot-main/scripts/fleet_doctor.py` is a ROS-free module of fleet checks that return findings in one schema (`code`, `level`, `robot`, `evidence`, wrapped with `schema_version` and `overall`). It covers the health, stuck-robot and collision-monitor rules from `fleet_health.py`, `deadlock_recovery.py` and `collision_monitor.py`, plus namespace collisions (duplicate, nested, empty, duplicate nodes) and TF-prefix collisions (shared, unprefixed or wrong-prefix frames).
```bash
python3 -m pytest -q tests/test_fleet_doctor.py
```
Those three scripts can also publish these findings when started with `-p emit_doctor:=true` (default off):

| Script | Topic | Findings |
|---|---|---|
| `fleet_health.py` | `/fleet/doctor/health` | odom/scan rates, Nav2 presence, stall, collision state |
| `deadlock_recovery.py` | `/fleet/doctor/deadlock` | stuck and blocking robots |
| `collision_monitor.py` | `/<ns>/collision_monitor/doctor` | collision stop, dead sensor |

The namespace and TF-prefix checks are not called by any node. Tested only on synthetic fleet states with ROS stubbed; **not run on a live fleet**.

Fixed: `deadlock_recovery.py` no longer raises `UnboundLocalError`, or starts recovery early, for a navigating robot that has not moved but has not yet timed out. Covered by a stubbed regression test; **not run on a live fleet**.

---

## Roadmap
- [x] Multi-robot Nav2 navigation with SLAM
- [x] UR3 MoveIt 2 integration
- [x] Open-RMF fleet coordination demos
- [x] LLM motion planner (Ollama + Anthropic backends)
- [ ] RMF fleet adapter for diff_drive_robot AMRs — adapter built (`diff_drive_fleet_adapter`), registers with the RMF schedule node; still needs a real Traffic Editor nav graph and an end-to-end task-dispatch test against live Nav2
- [ ] RMF fleet adapter for UR3 mobile manipulator
- [ ] Centralized heterogeneous fleet dispatcher (AMRs + arms)
- [ ] RMF traffic editor map for the Gazebo warehouse world
- [x] Inter-robot handoff — AMR delivers object to UR3 pick zone
- [ ] Sim-to-real transfer for RL pick & place policies
- [ ] Object detection node wired to DetectedObject msgs
- [ ] Multi-robot map merging (SLAM Toolbox multirobot mode)
- [ ] Docker / devcontainer for reproducible builds

---

## What We Can Build Next
Ideas beyond the Roadmap checklist above.

### RMF Integration
| Feature | Description |
|---|---|
| **Verify custom fleet adapter end-to-end** | `diff_drive_fleet_adapter` is built and registers with the RMF schedule node (see Launch section); still needs a live test dispatching an RMF task and confirming `diff_drive_robot` actually navigates via Nav2 in response. |
| **Traffic editor map** | Replace `diff_drive_fleet_adapter/config/nav_graphs/0.yaml` (a hand-authored seed graph) with a real `.building.yaml`/nav graph made in the RMF Traffic Editor matching `diff_drive_robot`'s actual map, enabling lift/door/charger integration. |
| **Patrol & delivery tasks** | Configure RMF `patrol` and `delivery` task types dispatched through the RMF web dashboard or API. |
| **RMF web dashboard** | Launch the Open-RMF web UI (`rmf-web`) to visualize robot states, task queues, and traffic lanes in real time. |
| **Mobile manipulator adapter** | Extend RMF to treat the `pickplace_rl_mobile` robot as a `robot_type` that can accept pick-and-place task payloads. |
| **Heterogeneous task dispatch** | Use RMF's task bidding system to route delivery tasks to AMRs and manipulation tasks to UR3 robots based on capability. |

### Multi-Robot Capabilities
| Feature | Description |
|---|---|
| **Map merging** | Use SLAM Toolbox's multirobot mode (already has config) to merge maps from multiple AMRs into a single global costmap. |
| **Inter-robot handoff** | AMR navigates to a handoff zone → UR3 arm picks the payload → AMR continues delivery. Coordinate via shared ROS 2 topics or RMF tasks. |
| **Centralized mission server** | Extend the existing `mission_server.py` to accept high-level goals (e.g. "deliver box from A to B") and decompose them into Nav2 + MoveIt subtasks. |
| **Fleet health dashboard** | Extend `fleet_health.py` and `fleet_gui.py` with battery, pose, and task-status telemetry for all robots in a single Tkinter or web view. |
| **Dynamic task reallocation** | If a robot fails mid-task, the task allocator re-bids and assigns to another available robot. |
| **Priority-based traffic management** | Assign lane priority so high-priority robots (e.g. emergency delivery) preempt lower-priority AMRs at intersections. |

### AI / Learning
| Feature | Description |
|---|---|
| **Swap Ollama model** | Try `mistral` or `llama3.2` by launching with `model:=mistral` — no code changes needed. |
| **Object detection node** | Add a YOLO or DepthAI node publishing `DetectedObjectArray`; feed detected poses directly into the LLM planner prompt. |
| **Rosbag training loop** | Automate: record demo → replay → extract episodes → run `train_bc.py` behavior cloning in one launch file. |
| **Restore SmolVLA inference** | Rebuild the deleted `ur_smolvla` package with an updated model checkpoint wired as a second LLM planner backend. |

---

## License

MIT, see [LICENSE](LICENSE). Vendored third-party packages (for example `rmf_demos`, `ur_description`, gripper descriptions) keep the licenses declared in their own `package.xml` and source headers.

---

## Author
**darshmenon** — [github.com/darshmenon](https://github.com/darshmenon)
