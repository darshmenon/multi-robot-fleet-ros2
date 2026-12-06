#!/usr/bin/env python3
"""Long-run soak test: many seeds, thousands of ticks, count gridlocks.

  python3 simulation/warehouse_sim/soak.py --seeds 20 --ticks 5000
  python3 simulation/warehouse_sim/soak.py --no-recovery   # baseline
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from warehouse_sim.sim import Warehouse  # noqa: E402


def soak(seeds, ticks, robots, people, recovery):
    tot = {'delivered': 0, 'orders': 0, 'gridlock_events': 0,
           'abandoned_goals': 0, 'person_contacts': 0, 'robot_collisions': 0}
    bad_seeds = []
    for s in range(seeds):
        r = Warehouse(seed=s, n_robots=robots, n_people=people,
                      recovery=recovery).run(ticks)
        for k in tot:
            tot[k] += r[k]
        if r['gridlock_events'] or r['person_contacts'] or r['robot_collisions']:
            bad_seeds.append(s)
    tot['seeds'] = seeds
    tot['ticks_per_seed'] = ticks
    tot['seeds_with_problems'] = bad_seeds
    return tot


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=20)
    ap.add_argument('--ticks', type=int, default=3000)
    ap.add_argument('--robots', type=int, default=4)
    ap.add_argument('--people', type=int, default=3)
    ap.add_argument('--no-recovery', action='store_true')
    a = ap.parse_args()
    res = soak(a.seeds, a.ticks, a.robots, a.people, not a.no_recovery)
    for k, v in res.items():
        print(f'{k:22} {v}')
    return 1 if res['robot_collisions'] or res['person_contacts'] else 0


if __name__ == '__main__':
    sys.exit(main())
