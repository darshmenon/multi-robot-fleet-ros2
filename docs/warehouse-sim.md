# Warehouse micro-world (offline)

A ROS-free, standard-library-only grid simulation in `simulation/warehouse_sim/`. It exists to run long, repeatable gridlock tests that unit tests with stubs cannot.

## What it models
- A grid warehouse with racks, one conveyor feed cell and two docks.
- An order layer: each order moves through `queued`, `released`, `on_carter`, `delivered`.
- AMRs that serialise pickups, deliver to a dock and return to a parking cell.
- People who random-walk and have right of way: robots never enter a person's cell and do not close in on one.
- Robot yielding plus an optional recovery step: replan around robots and people, sidestep, or pull over to a junction.

It is a coarse abstraction. It does not use Nav2, the CBS planner or the real `deadlock_recovery.py`.

## Run it
```bash
python3 simulation/warehouse_sim/soak.py --seeds 20 --ticks 5000
python3 simulation/warehouse_sim/soak.py --no-recovery     # baseline
python3 -m pytest -q tests/test_warehouse_sim.py
```
The soak run prints deliveries, gridlock events (a robot with a goal that has not moved for 40 ticks), abandoned goals, person contacts and robot collisions. It exits non-zero on any collision or person contact.

## Current result
Over 10 seeds of 3000 ticks with 4 robots and 3 people, with recovery: 774 orders delivered, 0 collisions, 0 person contacts, 19 gridlock events. Without recovery: delivery almost stops (about 5). Nearly all remaining gridlocks are a person standing in a one-cell aisle in the robot's path. These numbers come from this toy model only.

## Priority option
`Warehouse(priority='wait')` lets the longest-waiting robot move first instead of ordering by id. Over 20 seeds x 3000 ticks it cut gridlock events from 35 to 26 (4 robots) and from 103 to 85 (6 robots) in this toy model, with 0 collisions either way. It is not a PBS search and not a result for the real fleet.

## Not done yet
- Robots and the order layer are not connected to real ROS topics.
- No web dashboard or E-stop.
- No arm station; the handoff is reduced to a dock delivery.

Inspired by the lessons in a public post by another author about long runs finding gridlocks that short tests miss. No code from their repository was used.
