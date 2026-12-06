# Fleet doctor (offline checks)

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
