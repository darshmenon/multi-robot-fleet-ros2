# multi-robot-fleet-ros2

[![CI](https://github.com/darshmenon/multi-robot-fleet-ros2/actions/workflows/ci.yml/badge.svg)](https://github.com/darshmenon/multi-robot-fleet-ros2/actions/workflows/ci.yml)
![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)

A ROS 2 workspace for a small fleet of simulated warehouse robots: wheeled robots (AMRs) that drive themselves, a UR3 robot arm that picks and places, and the code that makes them work together.

## What is in here

| Part | What it does | Where |
|---|---|---|
| Wheeled robots (AMRs) | Drive around a map on their own using Nav2 and SLAM | `mobile_robots/diff_drive_robot-main` |
| Robot arm | UR3 with a gripper, planned with MoveIt 2 | `manipulation/` |
| Handoff | An AMR brings a box to a spot and the arm picks it up | `handoff_coordinator.py`, `mission_server.py` |
| Collision and deadlock handling | Keeps robots from hitting each other and recovers when two get stuck | `collision_monitor.py`, `priority_collision_avoidance.py`, `deadlock_recovery.py` |
| Multi-robot path planning | Plans routes for several robots at once with Conflict-Based Search | `cbs_planner.py` |
| Fleet doctor | Offline health checks: dead sensors, stuck robots, name clashes | `fleet_doctor.py`, [docs](docs/fleet-doctor.md) |
| Fleet management | Open-RMF decides which robot does which job; a custom adapter connects it to the AMRs | `fleet_management/`, `diff_drive_fleet_adapter`, [docs](docs/open-rmf.md) |
| Language commands | Type "pick the red box and place it on the shelf" and an LLM (Ollama or Claude) turns it into arm movements | `manipulation/ur_llm_planner`, [docs](docs/llm-planner.md) |

## Status

Most of this has only been run in simulation or with stubbed unit tests. Nothing has been run on a real fleet. Statuses below come from the repo notes and tests, not from a fresh run.

| Component | Status |
|---|---|
| AMR navigation (Nav2, SLAM) | Marked done in the Roadmap; not re-run for this README |
| UR3 and MoveIt 2 | Marked done in the Roadmap; not re-run for this README |
| AMR to UR3 handoff | Coordinator exists and has unit tests; not verified end to end here |
| Open-RMF fleet adapter | Registers with the RMF schedule node; task dispatch against live Nav2 not tested |
| Fleet doctor | Tested on synthetic fleet states only |
| Deadlock recovery fix | Covered by a stubbed regression test only |
| CBS planner | Code present; not verified on a live Nav2 fleet |
| LLM planner | Needs a local Ollama instance (or an Anthropic key); offline accuracy evaluator included |

<!-- TODO: add a GIF of the AMR to UR3 handoff in Gazebo: docs/assets/handoff.gif -->

## Quick start

Requires ROS 2 Humble, MoveIt 2, Nav2, Gazebo Harmonic and Open-RMF core. The Open-RMF packages to install, and how to avoid Gazebo conflicts, are in [docs/open-rmf.md](docs/open-rmf.md).

```bash
git clone https://github.com/darshmenon/multi-robot-fleet-ros2.git
cd multi-robot-fleet-ros2
colcon build --symlink-install
source setup.sh
```

Launch the AMR (Nav2 and SLAM):
```bash
ros2 launch diff_drive_robot bringup_launch.py
```

Launch the UR3 with MoveIt 2:
```bash
ros2 launch moveit_config demo.launch.py
```

Launch files for the other pieces are in each package's `launch/` folder; Open-RMF and the LLM planner are covered in [docs/open-rmf.md](docs/open-rmf.md) and [docs/llm-planner.md](docs/llm-planner.md).

Run the unit tests (no ROS needed):
```bash
python3 -m pytest -q tests/
```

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
├── docs/                        # Setup and how-to guides (RMF, LLM planner, fleet doctor)
├── TODO.md
└── setup.sh
```


---

## Packages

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

### AI
| Package | Description |
|---|---|
| `ur_data_collector` | ROS 2 node for collecting training data from robot demos |
| `ur_llm_planner` | Natural-language motion planner — converts free-text commands to UR arm action sequences via a local Ollama model (default) or Anthropic Claude. Wired into the handoff coordinator FSM via `/vla_instruction` / `/vla/task_feedback`. |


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


More ideas are in [docs/ideas.md](docs/ideas.md).

---

## License

MIT, see [LICENSE](LICENSE). Vendored third-party packages (for example `rmf_demos`, `ur_description`, gripper descriptions) keep the licenses declared in their own `package.xml` and source headers.

---

## Author
**darshmenon** — [github.com/darshmenon](https://github.com/darshmenon)
