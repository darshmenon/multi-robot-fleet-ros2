"""Tests for the offline warehouse micro-world (no ROS needed)."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'simulation'))
from warehouse_sim.sim import Warehouse, astar, DELIVERED  # noqa: E402


class TestAstar(unittest.TestCase):
    def test_path_and_blocked_goal(self):
        self.assertEqual(astar(set(), (0, 0), (2, 0), 3, 1), [(1, 0), (2, 0)])
        self.assertIsNone(astar({(2, 0)}, (0, 0), (2, 0), 3, 1))
        self.assertIsNone(astar({(1, 0)}, (0, 0), (2, 0), 3, 1))


class TestWarehouse(unittest.TestCase):
    def test_deterministic_for_a_seed(self):
        a = Warehouse(seed=3).run(500)
        b = Warehouse(seed=3).run(500)
        self.assertEqual(a, b)

    def test_orders_get_delivered(self):
        w = Warehouse(seed=1)
        w.run(800)
        self.assertGreater(sum(o['state'] == DELIVERED for o in w.orders), 0)

    def test_robots_never_collide_or_touch_people(self):
        for seed in range(5):
            r = Warehouse(seed=seed).run(1500)
            self.assertEqual(r['robot_collisions'], 0, seed)
            self.assertEqual(r['person_contacts'], 0, seed)

    def test_recovery_delivers_more_than_none(self):
        with_rec = Warehouse(seed=0, recovery=True).run(1500)['delivered']
        without = Warehouse(seed=0, recovery=False).run(1500)['delivered']
        self.assertGreater(with_rec, without)


if __name__ == '__main__':
    unittest.main()
