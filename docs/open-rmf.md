# Open-RMF setup and demos

## Open-RMF Setup (Avoiding Gazebo Conflicts)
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

## Launch Fleet Demo (Open-RMF)
```bash
ros2 launch rmf_demos office.launch.xml headless:=true
```
Note: `use_reservation_node` and `use_mutex_group_supervisor` default to `false` since the apt-packaged `rmf_fleet_adapter` (2.1.8) doesn't ship `rmf_reservation_node` or the `mutex_group_supervisor` executable. This launches only the fleet-coordination stack; `ros2 launch rmf_demos_gz office.launch.xml` is meant to add simulated robots but currently fails — its `office.world` uses Classic-era `model://` Fuel URIs (including the robot model itself) that Harmonic's `gz sim` can't resolve.

## Launch RMF Fleet Adapter for diff_drive_robot
```bash
ros2 launch diff_drive_fleet_adapter fleet_adapter.launch.xml use_sim_time:=false
```
Connects directly to `diff_drive_robot`'s namespaced Nav2 `navigate_to_pose` action and tf (no REST fleet manager). Confirmed to register with the RMF schedule node above; dispatching a real RMF task against a live `diff_drive_robot` Nav2 stack has not yet been tested end-to-end. Uses a hand-authored seed nav graph (`diff_drive_fleet_adapter/config/nav_graphs/0.yaml`) based on `diff_drive_robot`'s `config/locations.yaml`, not a Traffic Editor export — see the Roadmap.
