# Ideas

Ideas beyond the Roadmap checklist in the README.

## RMF Integration
| Feature | Description |
|---|---|
| **Verify custom fleet adapter end-to-end** | `diff_drive_fleet_adapter` is built and registers with the RMF schedule node (see Launch section); still needs a live test dispatching an RMF task and confirming `diff_drive_robot` actually navigates via Nav2 in response. |
| **Traffic editor map** | Replace `diff_drive_fleet_adapter/config/nav_graphs/0.yaml` (a hand-authored seed graph) with a real `.building.yaml`/nav graph made in the RMF Traffic Editor matching `diff_drive_robot`'s actual map, enabling lift/door/charger integration. |
| **Patrol & delivery tasks** | Configure RMF `patrol` and `delivery` task types dispatched through the RMF web dashboard or API. |
| **RMF web dashboard** | Launch the Open-RMF web UI (`rmf-web`) to visualize robot states, task queues, and traffic lanes in real time. |
| **Mobile manipulator adapter** | Extend RMF to treat the `pickplace_rl_mobile` robot as a `robot_type` that can accept pick-and-place task payloads. |
| **Heterogeneous task dispatch** | Use RMF's task bidding system to route delivery tasks to AMRs and manipulation tasks to UR3 robots based on capability. |

## Multi-Robot Capabilities
| Feature | Description |
|---|---|
| **Map merging** | Use SLAM Toolbox's multirobot mode (already has config) to merge maps from multiple AMRs into a single global costmap. |
| **Inter-robot handoff** | AMR navigates to a handoff zone → UR3 arm picks the payload → AMR continues delivery. Coordinate via shared ROS 2 topics or RMF tasks. |
| **Centralized mission server** | Extend the existing `mission_server.py` to accept high-level goals (e.g. "deliver box from A to B") and decompose them into Nav2 + MoveIt subtasks. |
| **Fleet health dashboard** | Extend `fleet_health.py` and `fleet_gui.py` with battery, pose, and task-status telemetry for all robots in a single Tkinter or web view. |
| **Dynamic task reallocation** | If a robot fails mid-task, the task allocator re-bids and assigns to another available robot. |
| **Priority-based traffic management** | Assign lane priority so high-priority robots (e.g. emergency delivery) preempt lower-priority AMRs at intersections. |

## AI / Learning
| Feature | Description |
|---|---|
| **Swap Ollama model** | Try `mistral` or `llama3.2` by launching with `model:=mistral` — no code changes needed. |
| **Object detection node** | Add a YOLO or DepthAI node publishing `DetectedObjectArray`; feed detected poses directly into the LLM planner prompt. |
| **Rosbag training loop** | Automate: record demo → replay → extract episodes → run `train_bc.py` behavior cloning in one launch file. |
