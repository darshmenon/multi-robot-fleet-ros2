"""emit_doctor wiring in the three fleet scripts, on synthetic states with ROS stubbed."""

import json
import sys
import time
import types
import unittest
from unittest.mock import MagicMock, patch

sys.path.insert(0, 'mobile_robots/diff_drive_robot-main/scripts')
import fleet_doctor  # noqa: E402,F401


class String:
    def __init__(self):
        self.data = ''


class Node:
    overrides = {}

    def __init__(self, name):
        self.params, self.pubs = {}, {}

    def declare_parameter(self, name, default):
        self.params[name] = self.overrides.get(name, default)

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self.params[name])

    def create_publisher(self, msg_type, topic, qos):
        self.pubs[topic] = MagicMock()
        return self.pubs[topic]

    def create_subscription(self, *a):
        return MagicMock()

    def create_timer(self, *a):
        return MagicMock()

    def get_logger(self):
        return MagicMock()

    def get_topic_names_and_types(self):
        return [('/robot1/cmd_vel', [])]

    def get_node_names_and_namespaces(self):
        return []


def _stubs():
    mods = {}
    for name, attrs in {
        'rclpy': {}, 'rclpy.node': {'Node': Node},
        'rclpy.utilities': {'remove_ros_args': MagicMock()},
        'rclpy.action': {'ActionClient': MagicMock()},
        'nav_msgs': {}, 'nav_msgs.msg': {'Odometry': MagicMock()},
        'sensor_msgs': {}, 'sensor_msgs.msg': {'LaserScan': MagicMock()},
        'geometry_msgs': {}, 'geometry_msgs.msg': {'Twist': MagicMock(), 'PoseStamped': MagicMock()},
        'nav2_msgs': {}, 'nav2_msgs.action': {'NavigateToPose': MagicMock()},
        'std_msgs': {}, 'std_msgs.msg': {'String': String},
    }.items():
        mods[name] = types.ModuleType(name)
        mods[name].__dict__.update(attrs)
    return mods


with patch.dict(sys.modules, _stubs()):
    import collision_monitor
    import deadlock_recovery
    import fleet_health


def make(cls, **params):
    with patch.object(Node, 'overrides', params):
        return cls()


def last_report(node, topic):
    return json.loads(node.pubs[topic].publish.call_args[0][0].data)


def codes(report):
    return sorted(f['code'] for f in report['findings'])


class TestDefaultOff(unittest.TestCase):
    def test_no_doctor_topic_without_flag(self):
        for cls in (fleet_health.FleetHealthMonitor, deadlock_recovery.DeadlockRecovery,
                    collision_monitor.CollisionMonitor):
            node = make(cls, use_pulse='false')
            self.assertIsNone(node._doctor)
            self.assertFalse([t for t in node.pubs if 'doctor' in t])

    def test_ticks_run_without_flag(self):
        make(fleet_health.FleetHealthMonitor, use_pulse='false')._tick()
        make(deadlock_recovery.DeadlockRecovery)._check_all()
        make(collision_monitor.CollisionMonitor)._tick()


class TestHealthWiring(unittest.TestCase):
    def test_silent_robot_in_stop(self):
        node = make(fleet_health.FleetHealthMonitor, use_pulse='false', emit_doctor=True)
        node._collision_states['robot1'] = {'state': 'STOP'}
        node._tick()
        r = last_report(node, '/fleet/doctor/health')
        self.assertEqual(codes(r), ['COLLISION_STOP', 'NAV2_MISSING', 'ODOM_DEAD', 'SCAN_DEAD'])
        self.assertEqual(r['overall'], 'ERROR')
        legacy = last_report(node, '/fleet/health')
        self.assertEqual(legacy['robot1']['overall'], 'ERROR')


class TestDeadlockWiring(unittest.TestCase):
    def test_stuck_and_blocking(self):
        node = make(deadlock_recovery.DeadlockRecovery, emit_doctor=True, stuck_timeout=5.0)
        a, b = node._trackers['robot1'], node._trackers['robot2']
        a.mission_state = b.mission_state = 'NAVIGATING'
        a.last_progress_time = time.monotonic() - 10
        b.pos = b.last_progress_pos = (0.5, 0.0)
        before = (a.last_progress_time, a.recovering)
        node._emit_doctor()
        r = last_report(node, '/fleet/doctor/deadlock')
        self.assertEqual(codes(r), ['BLOCKING', 'STUCK'])
        self.assertEqual((a.last_progress_time, a.recovering), before)

    def test_idle_fleet_is_ok(self):
        node = make(deadlock_recovery.DeadlockRecovery, emit_doctor=True)
        node._check_all()
        self.assertEqual(last_report(node, '/fleet/doctor/deadlock')['overall'], 'OK')


class TestDeadlockCheckAll(unittest.TestCase):
    """Regression: recovery must start only for a robot that has timed out."""

    def run_check(self, ages):
        node = make(deadlock_recovery.DeadlockRecovery, stuck_timeout=5.0)
        for ns, age in ages.items():
            t = node._trackers[ns]
            t.mission_state = 'NAVIGATING'
            t.last_progress_time = time.monotonic() - age
        with patch.object(deadlock_recovery.threading, 'Thread') as thread:
            node._check_all()
        return node, [c.kwargs['args'][0] for c in thread.call_args_list]

    def test_not_timed_out_does_nothing(self):
        node, started = self.run_check({'robot1': 1})
        self.assertEqual(started, [])
        self.assertFalse(node._trackers['robot1'].recovering)

    def test_only_timed_out_robot_recovers(self):
        node, started = self.run_check({'robot1': 10, 'robot2': 1})
        self.assertEqual(started, ['robot1'])
        self.assertFalse(node._trackers['robot2'].recovering)


class TestCollisionWiring(unittest.TestCase):
    def test_dead_sensor(self):
        node = make(collision_monitor.CollisionMonitor, emit_doctor=True, robot_ns='robot1')
        node._last_scan_t = time.monotonic() - 10
        node._tick()
        r = last_report(node, '/robot1/collision_monitor/doctor')
        self.assertEqual(codes(r), ['COLLISION_SENSOR_DEAD'])
        self.assertEqual(r['findings'][0]['robot'], 'robot1')


if __name__ == '__main__':
    unittest.main()
