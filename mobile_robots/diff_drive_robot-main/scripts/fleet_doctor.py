"""
fleet_doctor.py - pure-Python fleet checks with one stable report schema.

No ROS imports: every check takes plain data (a snapshot of what a node saw)
and returns a list of Finding objects. The rules mirror the ones in
fleet_health.py, deadlock_recovery.py and collision_monitor.py, plus new
namespace and TF-prefix collision checks. Those three scripts publish these
findings only when started with emit_doctor:=true; their own logic is separate.

Report schema (schema_version 1), one JSON object per finding:
    code      stable upper-case id, e.g. STUCK, NS_DUPLICATE
    level     OK | WARN | ERROR
    robot     robot namespace, or "" for fleet-wide findings
    evidence  dict with the numbers or names behind the finding
"""

import json
import math
from dataclasses import dataclass, field

SCHEMA_VERSION = 1
OK, WARN, ERROR = 'OK', 'WARN', 'ERROR'

# Same thresholds as fleet_health.py / deadlock_recovery.py / collision_monitor.py
ODOM_WARN_HZ = 5.0
SCAN_WARN_HZ = 5.0
DEAD_HZ = 0.1
STUCK_TIMEOUT_S = 20.0
STUCK_PROGRESS_M = 0.15


@dataclass
class Finding:
    code: str
    level: str
    robot: str = ''
    evidence: dict = field(default_factory=dict)

    def to_dict(self):
        return {'code': self.code, 'level': self.level,
                'robot': self.robot, 'evidence': self.evidence}


def report(findings):
    """Wrap findings in the versioned envelope; overall is the worst level."""
    levels = [f.level for f in findings]
    overall = ERROR if ERROR in levels else WARN if WARN in levels else OK
    return {'schema_version': SCHEMA_VERSION, 'overall': overall,
            'findings': [f.to_dict() for f in findings]}


def report_json(findings):
    return json.dumps(report(findings), sort_keys=True)


# -- health (fleet_health.py rules) -------------------------------------------

def check_health(robots, stalled=False):
    """robots: {ns: {odom_hz, scan_hz, nav2, collision}}; stalled: fleet progress stalled."""
    out = []
    for ns, s in sorted(robots.items()):
        odom, scan = s.get('odom_hz', 0.0), s.get('scan_hz', 0.0)
        ev = {'odom_hz': odom, 'scan_hz': scan}
        if odom < DEAD_HZ:
            out.append(Finding('ODOM_DEAD', ERROR, ns, ev))
        elif odom < ODOM_WARN_HZ:
            out.append(Finding('ODOM_SLOW', WARN, ns, ev))
        if scan < DEAD_HZ:
            out.append(Finding('SCAN_DEAD', ERROR, ns, ev))
        elif scan < SCAN_WARN_HZ:
            out.append(Finding('SCAN_SLOW', WARN, ns, ev))
        if not s.get('nav2', True):
            out.append(Finding('NAV2_MISSING', WARN, ns, {'node': 'bt_navigator'}))
        if stalled:
            out.append(Finding('FLEET_STALLED', WARN, ns, {}))
    return out


# -- deadlock (deadlock_recovery.py rule) -------------------------------------

def check_stuck(robots, timeout_s=STUCK_TIMEOUT_S, threshold_m=STUCK_PROGRESS_M):
    """robots: {ns: {navigating, pos, last_progress_pos, seconds_since_progress}}."""
    out = []
    for ns, s in sorted(robots.items()):
        if not s.get('navigating'):
            continue
        (x, y), (lx, ly) = s['pos'], s['last_progress_pos']
        moved = math.hypot(x - lx, y - ly)
        elapsed = s['seconds_since_progress']
        if moved < threshold_m and elapsed >= timeout_s:
            out.append(Finding('STUCK', ERROR, ns,
                               {'seconds': elapsed, 'moved_m': round(moved, 3)}))
    return out


def check_blocking(robots, near_m=1.0):
    """A stuck robot within near_m of a moving robot's position may be blocking it.

    robots: {ns: {navigating, pos, stuck}}.
    """
    out = []
    for a, sa in sorted(robots.items()):
        if not sa.get('stuck'):
            continue
        for b, sb in sorted(robots.items()):
            if a == b or not sb.get('navigating') or sb.get('stuck'):
                continue
            d = math.hypot(sa['pos'][0] - sb['pos'][0], sa['pos'][1] - sb['pos'][1])
            if d <= near_m:
                out.append(Finding('BLOCKING', WARN, a,
                                   {'blocked_robot': b, 'distance_m': round(d, 2)}))
    return out


# -- collision monitor (collision_monitor.py rule) ----------------------------

def check_collision_state(robots):
    """robots: {ns: payload published on <ns>/collision_monitor/state}."""
    out = []
    for ns, p in sorted(robots.items()):
        if p.get('sensor_dead'):
            out.append(Finding('COLLISION_SENSOR_DEAD', ERROR, ns, {}))
        elif p.get('state') == 'STOP':
            out.append(Finding('COLLISION_STOP', WARN, ns,
                               {'min_range': p.get('min_range'), 'stop_dist': p.get('stop_dist')}))
    return out


# -- new: namespace collisions ------------------------------------------------

def _norm(ns):
    return '/' + ns.strip('/')


def check_namespaces(robot_namespaces, nodes=()):
    """Namespace collisions.

    robot_namespaces: configured namespaces, e.g. ['robot1', 'robot2'].
    nodes: iterable of (node_name, namespace) seen in the ROS graph.
    """
    out = []
    seen = {}
    for ns in robot_namespaces:
        key = _norm(ns)
        if key == '/':
            out.append(Finding('NS_EMPTY', ERROR, '', {'configured': ns}))
            continue
        if key in seen:
            out.append(Finding('NS_DUPLICATE', ERROR, ns.strip('/'),
                               {'also_configured_as': seen[key]}))
        seen.setdefault(key, ns)
    keys = sorted(seen)
    for i, a in enumerate(keys):
        for b in keys[i + 1:]:
            if b.startswith(a + '/'):
                out.append(Finding('NS_NESTED', ERROR, a.strip('/'), {'inside': b.strip('/'),
                                                                      'outer': a.strip('/')}))
    # Same node name in the same namespace twice (e.g. two launches of one robot)
    counts = {}
    for name, ns in nodes:
        counts[(name, _norm(ns))] = counts.get((name, _norm(ns)), 0) + 1
    for (name, ns), n in sorted(counts.items()):
        if n > 1:
            out.append(Finding('NODE_DUPLICATE', ERROR, ns.strip('/'),
                               {'node': name, 'count': n}))
    # Nav2 nodes outside every robot namespace share global names across robots
    configured = set(seen)
    for name, ns in sorted(set((n, _norm(s)) for n, s in nodes)):
        if name in ('bt_navigator', 'controller_server', 'planner_server') and ns not in configured:
            out.append(Finding('NODE_UNNAMESPACED', WARN, '', {'node': name, 'namespace': ns}))
    return out


# -- new: TF prefix collisions ------------------------------------------------

def check_tf_prefixes(robot_frames, shared_frames=('map', 'world')):
    """TF frame collisions.

    robot_frames: {ns: set/list of frame ids published for that robot}.
    shared_frames: frames that are allowed to be unprefixed and common.
    """
    out = []
    owners = {}
    for ns, frames in sorted(robot_frames.items()):
        for f in sorted(set(frames)):
            owners.setdefault(f.lstrip('/'), []).append(ns)
    for frame, nss in sorted(owners.items()):
        if len(nss) > 1 and frame not in shared_frames:
            out.append(Finding('TF_FRAME_COLLISION', ERROR, nss[0],
                               {'frame': frame, 'robots': nss}))
    for ns, frames in sorted(robot_frames.items()):
        bare = sorted(f for f in set(frames)
                      if '/' not in f.lstrip('/') and f.lstrip('/') not in shared_frames)
        wrong = sorted(f for f in set(frames)
                       if '/' in f.lstrip('/') and f.lstrip('/').split('/')[0] != ns.strip('/'))
        if bare:
            out.append(Finding('TF_UNPREFIXED', WARN, ns, {'frames': bare}))
        if wrong:
            out.append(Finding('TF_WRONG_PREFIX', ERROR, ns, {'frames': wrong}))
    return out


def run_all(robots=None, stuck=None, collision=None, namespaces=(), nodes=(),
            tf_frames=None, stalled=False):
    """Run every check that has input; returns the list of Finding."""
    out = []
    out += check_namespaces(namespaces, nodes)
    out += check_tf_prefixes(tf_frames or {})
    out += check_health(robots or {}, stalled)
    out += check_stuck(stuck or {})
    out += check_collision_state(collision or {})
    return out
