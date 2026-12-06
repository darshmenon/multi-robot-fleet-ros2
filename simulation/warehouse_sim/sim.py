"""ROS-free warehouse micro-world on a grid.

A conveyor feeds crates at one end. A small order layer (WMS) releases crates
against orders, assigns the nearest idle AMR, and tracks each order:
queued -> released -> on_carter -> delivered. People random-walk between the
racks and have right of way. AMRs yield to people and to each other, and an
optional recovery step breaks gridlocks.

Everything is deterministic for a given seed. Standard library only.
"""

import heapq
import random

# Order states
QUEUED, RELEASED, ON_CARTER, DELIVERED = 'queued', 'released', 'on_carter', 'delivered'

# Robot states
IDLE, TO_PICKUP, TO_DOCK = 'idle', 'to_pickup', 'to_dock'

DEFAULT_MAP = [
    "####################",
    "#..................#",
    "#.##.##.##.##.##.#.#",
    "#.##.##.##.##.##.#.#",
    "#..................#",
    "#.##.##.##.##.##.#.#",
    "#.##.##.##.##.##.#.#",
    "#..................#",
    "####################",
]
NEIGHBOURS = ((1, 0), (-1, 0), (0, 1), (0, -1))


def astar(blocked, start, goal, w, h, extra_blocked=frozenset()):
    """4-connected A*. Returns a list of cells after start, or None."""
    if start == goal:
        return []
    if goal in blocked or goal in extra_blocked:
        return None
    openq = [(0, 0, start)]
    came = {start: None}
    cost = {start: 0}
    while openq:
        _, g, cur = heapq.heappop(openq)
        if cur == goal:
            path = []
            while cur != start:
                path.append(cur)
                cur = came[cur]
            return path[::-1]
        for dx, dy in NEIGHBOURS:
            nxt = (cur[0] + dx, cur[1] + dy)
            if not (0 <= nxt[0] < w and 0 <= nxt[1] < h):
                continue
            if nxt in blocked or nxt in extra_blocked:
                continue
            ng = g + 1
            if ng < cost.get(nxt, 1 << 30):
                cost[nxt] = ng
                came[nxt] = cur
                f = ng + abs(nxt[0] - goal[0]) + abs(nxt[1] - goal[1])
                heapq.heappush(openq, (f, ng, nxt))
    return None


class Robot:
    def __init__(self, rid, cell):
        self.id = rid
        self.cell = cell
        self.home = cell
        self.state = IDLE
        self.order = None
        self.goal = None
        self.path = []
        self.pull_over = None
        self.wait = 0          # consecutive ticks blocked
        self.stuck_ticks = 0   # consecutive ticks with a goal and no movement


class Warehouse:
    def __init__(self, seed=0, n_robots=4, n_people=3, grid=None,
                 recovery=True, wait_limit=6, gridlock_ticks=40,
                 priority='fixed'):
        self.rng = random.Random(seed)
        rows = grid or DEFAULT_MAP
        self.h = len(rows)
        self.w = len(rows[0])
        self.blocked = {(x, y) for y, r in enumerate(rows)
                        for x, c in enumerate(r) if c == '#'}
        self.free = [(x, y) for y in range(self.h) for x in range(self.w)
                     if (x, y) not in self.blocked]
        self.conveyor = (1, 1)        # crates appear here
        self.docks = [(self.w - 2, 1), (self.w - 2, self.h - 2)]
        self.recovery = recovery
        self.priority = priority  # 'fixed' (by id) or 'wait' (longest-waiting first)
        self.wait_limit = wait_limit
        self.gridlock_ticks = gridlock_ticks
        self.tick = 0
        starts = [(1, self.h - 2), (3, self.h - 2), (5, self.h - 2), (7, self.h - 2),
                  (9, self.h - 2), (11, self.h - 2)]
        self.robots = [Robot(i, starts[i]) for i in range(n_robots)]
        self.people = [self.rng.choice(self.free) for _ in range(n_people)]
        self.orders = []
        self.next_order = 0
        # metrics
        self.gridlock_events = 0
        self.abandoned_goals = 0
        self.person_contacts = 0
        self.robot_collisions = 0
        self._in_gridlock = set()

    # ---- order layer -------------------------------------------------
    def add_order(self):
        self.orders.append({'id': self.next_order, 'state': QUEUED,
                            'dock': self.rng.choice(self.docks), 'robot': None})
        self.next_order += 1

    def _assign(self):
        queued = [o for o in self.orders if o['state'] == QUEUED]
        idle = [r for r in self.robots if r.state == IDLE]
        # One crate at the conveyor at a time: serialise pickups.
        if any(r.state == TO_PICKUP for r in self.robots):
            return
        for o in queued:
            if not idle:
                return
            r = min(idle, key=lambda r: abs(r.cell[0] - self.conveyor[0]) +
                    abs(r.cell[1] - self.conveyor[1]))
            idle.remove(r)
            o['state'] = RELEASED
            o['robot'] = r.id
            r.order = o
            r.state = TO_PICKUP
            r.goal = self.conveyor
            r.path = []
            return

    # ---- movement ----------------------------------------------------
    def _people_near(self, cell, radius=1):
        return any(abs(cell[0] - p[0]) + abs(cell[1] - p[1]) <= radius
                   for p in self.people)

    def _step_people(self):
        # People see robots and never step onto an occupied cell.
        robot_cells = {r.cell for r in self.robots}
        new = []
        for p in self.people:
            opts = [(p[0] + dx, p[1] + dy) for dx, dy in NEIGHBOURS
                    if (p[0] + dx, p[1] + dy) not in self.blocked
                    and (p[0] + dx, p[1] + dy) not in robot_cells
                    and (p[0] + dx, p[1] + dy) not in new]
            opts.append(p)
            new.append(self.rng.choice(opts))
        self.people = new

    def _plan(self, r, extra=frozenset()):
        r.path = astar(self.blocked, r.cell, r.goal, self.w, self.h, extra) or []

    def _step_robots(self):
        occupied = {r.cell: r for r in self.robots}
        moves = {}
        if self.priority == 'wait':
            order = sorted(self.robots, key=lambda r: (-r.wait, r.id))
        else:
            order = sorted(self.robots, key=lambda r: r.id)
        for r in order:
            if r.goal is None or r.cell == r.goal:
                continue
            if not r.path:
                self._plan(r)
            if not r.path:
                continue
            nxt = r.path[0]
            # people have right of way: refuse to close in on a person
            closing = self._people_near(nxt) and not self._people_near(r.cell)
            if closing or nxt in self.people or nxt in moves.values():
                moves[r.id] = None
                continue
            other = occupied.get(nxt)
            if other and other.id != r.id:
                moves[r.id] = None
                continue
            moves[r.id] = nxt
        # head-on swaps are not allowed
        for r in self.robots:
            nxt = moves.get(r.id)
            if nxt is None:
                continue
            for o in self.robots:
                if o.id != r.id and moves.get(o.id) == r.cell and nxt == o.cell:
                    moves[r.id] = None
        for r in self.robots:
            if r.goal is None or r.cell == r.goal:
                continue
            nxt = moves.get(r.id)
            if nxt is None:
                r.wait += 1
                r.stuck_ticks += 1
                if self.recovery and r.wait >= self.wait_limit:
                    self._recover(r)
            else:
                r.cell = nxt
                r.path = r.path[1:]
                r.wait = 0
                r.stuck_ticks = 0

    def _recover(self, r):
        """Replan around other robots; if still stuck, sidestep randomly."""
        others = frozenset(o.cell for o in self.robots if o.id != r.id)
        ring = frozenset(c for c in self.free if self._people_near(c)
                         and c != r.cell and c != r.goal)
        others = others | ring
        self._plan(r, others)
        if r.path and r.path[0] not in others:
            r.wait = 0
            return
        opts = [(r.cell[0] + dx, r.cell[1] + dy) for dx, dy in NEIGHBOURS]
        opts = [c for c in opts if c not in self.blocked and c not in others
                and not self._people_near(c)]
        if opts:
            r.path = [self.rng.choice(opts)]
            r.wait = 0
            return
        # No room to sidestep (one-cell aisle): pull over to the nearest
        # junction cell, off the other robots' cells.
        junctions = [c for c in self.free if c not in others and
                     not self._people_near(c) and
                     sum((c[0] + dx, c[1] + dy) not in self.blocked
                         for dx, dy in NEIGHBOURS) >= 3]
        junctions.sort(key=lambda c: abs(c[0] - r.cell[0]) + abs(c[1] - r.cell[1]))
        for c in junctions[:6]:
            if c == r.cell:
                continue
            path = astar(self.blocked, r.cell, c, self.w, self.h, others)
            if path:
                r.path = path
                r.wait = 0
                r.pull_over = c
                return

    def _park_idle(self):
        for r in self.robots:
            if r.state == IDLE and r.goal is None and r.cell != r.home:
                r.goal = r.home
                r.path = []

    def _arrivals(self):
        for r in self.robots:
            if r.goal is None or r.cell != r.goal:
                continue
            if r.state == IDLE:
                r.goal = None
                r.path = []
            elif r.state == TO_PICKUP:
                r.order['state'] = ON_CARTER
                r.state = TO_DOCK
                r.goal = r.order['dock']
                r.path = []
            elif r.state == TO_DOCK:
                r.order['state'] = DELIVERED
                r.order = None
                r.state = IDLE
                r.goal = None
                r.path = []

    def _metrics(self):
        for r in self.robots:
            if r.goal is not None and r.stuck_ticks >= self.gridlock_ticks:
                if r.id not in self._in_gridlock:
                    self._in_gridlock.add(r.id)
                    self.gridlock_events += 1
                    if self.recovery:
                        # recovery has failed for this long: give the goal up
                        self.abandoned_goals += 1
            elif r.id in self._in_gridlock and r.stuck_ticks == 0:
                self._in_gridlock.discard(r.id)
        cells = [r.cell for r in self.robots]
        self.robot_collisions += len(cells) - len(set(cells))
        self.person_contacts += sum(1 for r in self.robots if r.cell in self.people)

    def step(self, order_every=12):
        self.tick += 1
        if self.tick % order_every == 0:
            self.add_order()
        self._assign()
        self._park_idle()
        self._step_people()
        self._step_robots()
        self._arrivals()
        self._metrics()

    def run(self, ticks):
        for _ in range(ticks):
            self.step()
        return self.summary()

    def summary(self):
        delivered = sum(1 for o in self.orders if o['state'] == DELIVERED)
        return {
            'ticks': self.tick,
            'orders': len(self.orders),
            'delivered': delivered,
            'gridlock_events': self.gridlock_events,
            'abandoned_goals': self.abandoned_goals,
            'person_contacts': self.person_contacts,
            'robot_collisions': self.robot_collisions,
        }
