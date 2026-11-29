"""Unit tests for fleet_doctor.py on synthetic fleet states (no ROS, no live fleet)."""

import json
import sys
import unittest

sys.path.insert(0, 'mobile_robots/diff_drive_robot-main/scripts')
import fleet_doctor as fd  # noqa: E402


def codes(findings):
    return sorted(f.code for f in findings)


class TestSchema(unittest.TestCase):
    def test_report_envelope(self):
        r = fd.report([fd.Finding('X', fd.WARN, 'robot1', {'a': 1})])
        self.assertEqual(r['schema_version'], 1)
        self.assertEqual(r['overall'], 'WARN')
        self.assertEqual(set(r['findings'][0]), {'code', 'level', 'robot', 'evidence'})

    def test_overall_levels(self):
        self.assertEqual(fd.report([])['overall'], 'OK')
        both = [fd.Finding('A', fd.WARN), fd.Finding('B', fd.ERROR)]
        self.assertEqual(fd.report(both)['overall'], 'ERROR')

    def test_json_roundtrip(self):
        out = json.loads(fd.report_json([fd.Finding('A', fd.OK)]))
        self.assertEqual(out['findings'][0]['code'], 'A')


class TestHealth(unittest.TestCase):
    def test_healthy(self):
        r = {'robot1': {'odom_hz': 20, 'scan_hz': 10, 'nav2': True}}
        self.assertEqual(fd.check_health(r), [])

    def test_dead_and_slow(self):
        r = {'robot1': {'odom_hz': 0.0, 'scan_hz': 2.0, 'nav2': False}}
        self.assertEqual(codes(fd.check_health(r)), ['NAV2_MISSING', 'ODOM_DEAD', 'SCAN_SLOW'])

    def test_stalled_fleet(self):
        r = {'robot1': {'odom_hz': 20, 'scan_hz': 10}, 'robot2': {'odom_hz': 20, 'scan_hz': 10}}
        self.assertEqual(codes(fd.check_health(r, stalled=True)), ['FLEET_STALLED'] * 2)


class TestStuck(unittest.TestCase):
    def robot(self, **kw):
        s = {'navigating': True, 'pos': (1.0, 1.0), 'last_progress_pos': (1.0, 1.05),
             'seconds_since_progress': 25.0}
        s.update(kw)
        return s

    def test_stuck(self):
        f = fd.check_stuck({'robot1': self.robot()})
        self.assertEqual(codes(f), ['STUCK'])
        self.assertEqual(f[0].evidence['seconds'], 25.0)

    def test_moved_enough(self):
        self.assertEqual(fd.check_stuck({'robot1': self.robot(pos=(2.0, 1.0))}), [])

    def test_not_timed_out(self):
        self.assertEqual(fd.check_stuck({'robot1': self.robot(seconds_since_progress=5)}), [])

    def test_idle_robot_ignored(self):
        self.assertEqual(fd.check_stuck({'robot1': self.robot(navigating=False)}), [])

    def test_blocking(self):
        robots = {'robot1': {'navigating': True, 'pos': (0, 0), 'stuck': True},
                  'robot2': {'navigating': True, 'pos': (0.5, 0), 'stuck': False},
                  'robot3': {'navigating': True, 'pos': (9, 9), 'stuck': False}}
        f = fd.check_blocking(robots)
        self.assertEqual(codes(f), ['BLOCKING'])
        self.assertEqual(f[0].evidence['blocked_robot'], 'robot2')


class TestCollision(unittest.TestCase):
    def test_states(self):
        f = fd.check_collision_state({
            'robot1': {'state': 'CLEAR'},
            'robot2': {'state': 'STOP', 'min_range': 0.2, 'stop_dist': 0.3},
            'robot3': {'state': 'STOP', 'sensor_dead': True}})
        self.assertEqual([(x.robot, x.code) for x in f],
                         [('robot2', 'COLLISION_STOP'), ('robot3', 'COLLISION_SENSOR_DEAD')])


class TestNamespaces(unittest.TestCase):
    def test_clean(self):
        nodes = [('bt_navigator', '/robot1'), ('bt_navigator', '/robot2')]
        self.assertEqual(fd.check_namespaces(['robot1', 'robot2'], nodes), [])

    def test_duplicate_including_slash_forms(self):
        self.assertEqual(codes(fd.check_namespaces(['robot1', '/robot1/'])), ['NS_DUPLICATE'])

    def test_empty(self):
        self.assertEqual(codes(fd.check_namespaces(['robot1', ''])), ['NS_EMPTY'])

    def test_nested(self):
        self.assertEqual(codes(fd.check_namespaces(['robot1', 'robot1/arm'])), ['NS_NESTED'])

    def test_prefix_that_is_not_nested(self):
        self.assertEqual(fd.check_namespaces(['robot1', 'robot10']), [])

    def test_duplicate_node(self):
        nodes = [('controller_server', '/robot1'), ('controller_server', '/robot1')]
        f = fd.check_namespaces(['robot1'], nodes)
        self.assertEqual(codes(f), ['NODE_DUPLICATE'])
        self.assertEqual(f[0].evidence['count'], 2)

    def test_unnamespaced_nav2(self):
        f = fd.check_namespaces(['robot1'], [('bt_navigator', '/')])
        self.assertEqual(codes(f), ['NODE_UNNAMESPACED'])


class TestTfPrefixes(unittest.TestCase):
    def test_clean(self):
        frames = {'robot1': ['robot1/base_link', 'robot1/odom', 'map'],
                  'robot2': ['robot2/base_link', 'robot2/odom', 'map']}
        self.assertEqual(fd.check_tf_prefixes(frames), [])

    def test_shared_unprefixed_frame(self):
        frames = {'robot1': ['base_link'], 'robot2': ['base_link']}
        f = fd.check_tf_prefixes(frames)
        self.assertIn('TF_FRAME_COLLISION', codes(f))
        self.assertEqual(f[0].evidence['robots'], ['robot1', 'robot2'])

    def test_unprefixed_single_robot(self):
        self.assertEqual(codes(fd.check_tf_prefixes({'robot1': ['base_link']})), ['TF_UNPREFIXED'])

    def test_wrong_prefix(self):
        f = fd.check_tf_prefixes({'robot1': ['robot2/base_link']})
        self.assertEqual(codes(f), ['TF_WRONG_PREFIX'])

    def test_leading_slash_normalised(self):
        frames = {'robot1': ['/robot1/base_link'], 'robot2': ['/robot2/base_link']}
        self.assertEqual(fd.check_tf_prefixes(frames), [])


class TestRunAll(unittest.TestCase):
    def test_combined(self):
        f = fd.run_all(namespaces=['robot1', 'robot1'],
                       tf_frames={'robot1': ['base_link']},
                       robots={'robot1': {'odom_hz': 0, 'scan_hz': 10}})
        self.assertEqual(codes(f), ['NS_DUPLICATE', 'ODOM_DEAD', 'TF_UNPREFIXED'])
        self.assertEqual(fd.report(f)['overall'], 'ERROR')


if __name__ == '__main__':
    unittest.main()
