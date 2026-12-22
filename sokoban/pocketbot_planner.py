"""Pocketbot cap-pushing planner (Python port of planner.js, same model and same results).

Map: 4 x 5 line-following grid, node n = y * 4 + x, (0, 0) top-left, y grows downwards, north = up.
Headings: 0 = N, 1 = E, 2 = S, 3 = W.  Goals by default: nodes 0..5 = (0..3, 0) and (0..1, 1).

Model
- One to fifteen Pocketbots on the field. Every time step each car does one op:
  0 stay, 1 forward one node, 2 rotate 90 deg clockwise, 3 rotate 90 deg counter-clockwise.
  All cars act at the same time. Driving forward into a cap pushes it one node further.
- Conservative collision rules: a car never enters a node occupied by a car at the start of the
  step (no following, no swapping); a pushed cap needs an empty node (no cap, no car) behind it;
  all destinations of cars and pushed caps differ. After a push, the pusher retreats to the
  cap's starting node, matching the firmware's retreat-to-B behavior.
- Objective: fewest time steps; among those, fewest car actions (non-zero digits).
- Caps and cars may start on goals. Finished = every cap on a goal and no car parked on an empty goal.
- Petoi (preliminary, depends on the Petoi team's design): it acts only at the start (lift the
  fewest caps needed off the field) and at the end (put caps on the goals that are still empty).

Program string: one token per step, comma separated, e.g. "112,101,200" for two Pocketbots.
  digit 1 = Petoi (1 not acting, 2 acting; all cars stay)
  following digits = one op per Pocketbot (0 stay, 1 forward, 2 cw, 3 ccw)

Command line examples
  python pocketbot_planner.py --scene demo
  python pocketbot_planner.py --caps 6,8,9,10,14,15 --robots 12:N,17:N
  python pocketbot_planner.py --caps 6,8,9,10,14,15 --robots 12:N,17:N --json
  python pocketbot_planner.py --scene demo --check "112,101,101"
  python pocketbot_planner.py --scene corner --lift 16,17,18,19 --check "200,200,200,200,102,..."

Use from Python
  from pocketbot_planner import plan, node, N, E, S, W
  result = plan(caps=[6, 8, 9, 10, 14, 15], robots=[(12, N), (17, N)])
  print(result["sequence"])          # "112,101,..."
  for token in result["tokens"]: ...  # send one token per step
"""
import itertools
import json
import math
import sys
import time

W_, H_ = 4, 5
N_NODES = W_ * H_
GOALS = (0, 1, 2, 3, 4, 5)
MAX_GOALS, MAX_ROBOTS = 8, 15
N, E, S, W = 0, 1, 2, 3
DIR = ((0, -1), (1, 0), (0, 1), (-1, 0))
OP_NAMES = ("stay", "forward", "cw", "ccw")
HEADING_NAMES = "NESW"
BIG = 1000  # cost = steps * BIG + actions (lexicographic)
INF = math.inf


def node(x, y):
    """Grid coordinates -> node number."""
    if not (0 <= x < W_ and 0 <= y < H_):
        raise ValueError(f"({x}, {y}) is outside the 4 x 5 map")
    return y * W_ + x


def xy(n):
    return n % W_, n // W_


def neighbor(n, d):
    x, y = xy(n)
    dx, dy = DIR[d]
    x2, y2 = x + dx, y + dy
    return y2 * W_ + x2 if 0 <= x2 < W_ and 0 <= y2 < H_ else -1


def opposite(d):
    return (d + 2) % 4


def manhattan(a, b):
    return abs(a % W_ - b % W_) + abs(a // W_ - b // W_)


def turns(a, b):
    return min((a - b + 4) % 4, (b - a + 4) % 4)


def _sign(v):
    return (v > 0) - (v < 0)


# A state is {"caps": sorted list of nodes, "robots": list of (node, heading)}.
def make_state(caps, robots):
    return {"caps": sorted(caps), "robots": [(int(n), int(d)) for n, d in robots]}


def clone(s):
    return make_state(s["caps"], s["robots"])


def goal_count(s, goals):
    return sum(1 for n in s["caps"] if n in goals)


def caps_home(s, goals):
    return all(n in goals for n in s["caps"])


def done(s, goals):
    if not caps_home(s, goals):
        return False
    return not any(n in goals and n not in s["caps"] for n, _ in s["robots"])


def solved(s, goals):
    return len(s["caps"]) == len(goals) and done(s, goals)


def validate(s, goals):
    nodes = list(s["caps"]) + [n for n, _ in s["robots"]]
    if not 1 <= len(goals) <= MAX_GOALS:
        raise ValueError(f"number of goals must be 1..{MAX_GOALS}")
    if len(s["caps"]) != len(goals):
        raise ValueError(f"number of caps ({len(s['caps'])}) must equal number of goals ({len(goals)})")
    if not 1 <= len(s["robots"]) <= MAX_ROBOTS:
        raise ValueError(f"number of cars must be 1..{MAX_ROBOTS}")
    if any(not isinstance(n, int) or n < 0 or n >= N_NODES for n in nodes) or len(set(nodes)) != len(nodes):
        raise ValueError("objects overlap or lie outside the map")
    if len(set(goals)) != len(goals) or any(not isinstance(n, int) or n < 0 or n >= N_NODES for n in goals):
        raise ValueError("invalid goal positions")
    if any(not isinstance(d, int) or d < 0 or d > 3 for _, d in s["robots"]):
        raise ValueError("invalid car heading")


# ---------- Lower bounds shared by both searches ----------
_distance_cache = {}


def reverse_distances(goals):
    """Fewest pushes from each node to each goal; the pushing car must stand inside the map."""
    k = tuple(goals)
    if k not in _distance_cache:
        out = []
        for goal in goals:
            dist = [INF] * N_NODES
            dist[goal] = 0
            q = [goal]
            i = 0
            while i < len(q):
                for d in range(4):
                    prev = neighbor(q[i], opposite(d))
                    stand = neighbor(prev, opposite(d)) if prev >= 0 else -1
                    if stand >= 0 and dist[prev] == INF:
                        dist[prev] = dist[q[i]] + 1
                        q.append(prev)
                i += 1
            out.append(dist)
        _distance_cache[k] = out
    return _distance_cache[k]


def match_caps(caps, goals, dist):
    """Cheapest cap-goal assignment (sum of pushes) and smallest longest single push distance."""
    size = 1 << len(goals)
    sm = [INF] * size
    mx = [INF] * size
    sm[0] = 0
    mx[0] = 0
    G = len(goals)
    for c in caps:
        ns = [INF] * size
        nm = [INF] * size
        for mask in range(size):
            a, b0 = sm[mask], mx[mask]
            if a == INF and b0 == INF:
                continue
            for g in range(G):
                if mask & (1 << g):
                    continue
                d = dist[g][c]
                if d == INF:
                    continue
                m2 = mask | (1 << g)
                if a + d < ns[m2]:
                    ns[m2] = a + d
                b = b0 if b0 > d else d
                if b < nm[m2]:
                    nm[m2] = b
        sm, mx = ns, nm
    return {"sum": min(sm), "max": min(mx)}


def make_bounds(goals):
    dist = reverse_distances(goals)
    cache = {}

    def bounds(caps):
        k = tuple(caps)
        b = cache.get(k)
        if b is None:
            b = match_caps(caps, goals, dist)
            if len(cache) > 80000:
                cache.clear()
            cache[k] = b
        return b
    return bounds


_static_dead_cache = {}


def static_dead(goals):
    k = tuple(goals)
    if k not in _static_dead_cache:
        dist = reverse_distances(goals)
        gs = set(goals)
        _static_dead_cache[k] = {n for n in range(N_NODES)
                                 if n not in gs and all(ds[n] == INF for ds in dist)}
    return _static_dead_cache[k]


def frozen_caps(cap_list, goals):
    """Freeze deadlock: caps that can never be pushed horizontally nor vertically (cars ignored)."""
    caps = set(cap_list)
    dead = static_dead(goals)

    def blocked(n, axis, walls):
        a, b = (0, 2) if axis else (3, 1)
        na, nb = neighbor(n, a), neighbor(n, b)
        if na < 0 or nb < 0 or na in walls or nb in walls:
            return True
        if na in dead and nb in dead:
            return True
        for m in (na, nb):
            if m in caps and is_frozen(m, walls | {n}):
                return True
        return False

    def is_frozen(n, walls):
        return blocked(n, 0, walls) and blocked(n, 1, walls)

    return [n for n in cap_list if is_frozen(n, frozenset())]


def deadlock(s, goals, bounds=None):
    """Quick proof that the caps can never all reach goals (cars ignored). None = no proof found."""
    if bounds is None:
        bounds = make_bounds(goals)
    if caps_home(s, goals):
        return None
    caps = set(s["caps"])
    goals_set = set(goals)
    dist = reverse_distances(goals)
    dead = [n for n in s["caps"] if n not in goals_set and all(ds[n] == INF for ds in dist)]
    if dead:
        return {"code": "STATIC_DEAD_SQUARE", "reason": "cap on a node from which no goal can be reached", "nodes": dead}
    for y in range(H_ - 1):
        for x in range(W_ - 1):
            block = [y * W_ + x, y * W_ + x + 1, (y + 1) * W_ + x, (y + 1) * W_ + x + 1]
            if all(n in caps for n in block) and any(n not in goals_set for n in block):
                return {"code": "FROZEN_BLOCK", "reason": "caps form a 2 x 2 block that cannot be pushed", "nodes": block}
    stuck = [n for n in frozen_caps(s["caps"], goals) if n not in goals_set]
    if stuck:
        return {"code": "FREEZE_DEADLOCK", "reason": "caps stuck against the edge or each other in every direction", "nodes": stuck}
    if bounds(s["caps"])["sum"] == INF:
        return {"code": "NO_GOAL_MATCHING", "reason": "caps cannot be paired one-to-one with reachable goals",
                "nodes": [n for n in s["caps"] if n not in goals_set]}
    return None


class _Heap:
    """Binary heap ordered by (f, h); same tie-breaking as planner.js, so results are identical."""
    __slots__ = ("a",)

    def __init__(self):
        self.a = []

    def push(self, v):
        a = self.a
        i = len(a)
        a.append(v)
        f, h = v[0], v[1]
        while i:
            p = (i - 1) >> 1
            ap = a[p]
            if ap[0] < f or (ap[0] == f and ap[1] <= h):
                break
            a[i] = ap
            i = p
            a[i] = v

    def pop(self):
        a = self.a
        top = a[0]
        end = a.pop()
        if a:
            a[0] = end
            i = 0
            n = len(a)
            while True:
                c = i * 2 + 1
                if c >= n:
                    break
                if c + 1 < n and (a[c + 1][0] < a[c][0] or (a[c + 1][0] == a[c][0] and a[c + 1][1] < a[c][1])):
                    c += 1
                if a[i][0] < a[c][0] or (a[i][0] == a[c][0] and a[i][1] <= a[c][1]):
                    break
                a[i], a[c] = a[c], a[i]
                i = c
        return top

    def __len__(self):
        return len(self.a)


# ---------- Compact search encoding ----------
# Caps = bitmask over the 20 nodes; a car = node * 4 + heading (0..79).
BIT = [1 << n for n in range(N_NODES)]


def mask_of(caps):
    m = 0
    for n in caps:
        m |= 1 << n
    return m


NB = [neighbor(n, d) for n in range(N_NODES) for d in range(4)]

# NEED[car*80 + stand*4 + d]: fewest steps before a car can push from `stand` in direction d.
NEED = [0] * (80 * 80)
for _rc in range(80):
    _rn, _rd = _rc >> 2, _rc & 3
    for _st in range(N_NODES):
        for _d in range(4):
            _m = manhattan(_rn, _st)
            if _m == 0:
                _need = turns(_rd, _d)
            else:
                (_rx, _ry), (_sx, _sy), (_dx, _dy) = xy(_rn), xy(_st), DIR[_rd]
                _good = (_dx and _sign(_sx - _rx) == _dx) or (_dy and _sign(_sy - _ry) == _dy)
                _need = _m + (0 if _good else 1)
            NEED[_rc * 80 + _st * 4 + _d] = _need

# PUSHES[c]: stand*4 + d for every direction in which a cap at c can be pushed at all.
PUSHES = []
for _c in range(N_NODES):
    _out = []
    for _d in range(4):
        _st = NB[_c * 4 + opposite(_d)]
        if _st >= 0 and NB[_c * 4 + _d] >= 0:
            _out.append(_st * 4 + _d)
    PUSHES.append(tuple(_out))


def caps_of_mask(m):
    return [n for n in range(N_NODES) if m & (1 << n)]


def make_info(goals):
    """Per cap layout: matching bounds and the quick deadlock test, cached."""
    dist = reverse_distances(goals)
    cache = {}

    def info(m):
        e = cache.get(m)
        if e is None:
            caps = caps_of_mask(m)
            b = match_caps(caps, goals, dist)
            e = (caps, b["sum"], b["max"], deadlock({"caps": caps, "robots": []}, goals, lambda _c: b) is not None)
            if len(cache) > 200000:
                cache.clear()
            cache[m] = e
        return e
    return info


# ---------- Solvability oracle: cars one at a time, turning free ----------
def feasible(initial, goals, max_nodes=400000):
    """A* in the one-car-at-a-time model. Returns {"status": "solvable"|"unsolvable"|"unknown", ...}."""
    info = make_info(goals)
    goal_mask = mask_of(goals)
    R = len(initial["robots"])

    def blockers(m, r):
        return sum(1 for n in r if (goal_mask & BIT[n]) and not (m & BIT[n]))

    def h(m, r):
        caps, sm, _mx, _dead = info(m)
        if sm == INF:
            return INF
        if sm == 0:
            return 1 if blockers(m, r) else 0
        best = INF
        for n in r:
            for c in caps:
                d = manhattan(n, c) - 1
                if d < best:
                    best = d
        return sm + (best if best > 0 else 0)

    def k_of(m, r):
        return m, tuple(sorted(r))

    m0 = mask_of(initial["caps"])
    r0 = tuple(n for n, _ in initial["robots"])
    h0 = h(m0, r0)
    if h0 == INF:
        return {"status": "unsolvable", "expanded": 0}
    heap = _Heap()
    best = {k_of(m0, r0): 0}
    # node = (f, h, g, m, r, parent, action)
    heap.push((h0, h0, 0, m0, r0, None, None))
    expanded = 0
    while heap:
        nd = heap.pop()
        _f, _h, g0, m, r, _p, _a = nd
        if best.get(k_of(m, r)) != g0:
            continue
        if (m & ~goal_mask) == 0 and not blockers(m, r):
            plan = []
            x = nd
            while x[5] is not None:
                plan.append(x[6])
                x = x[5]
            plan.reverse()
            return {"status": "solvable", "plan": plan, "expanded": expanded}
        expanded += 1
        if expanded > max_nodes:
            return {"status": "unknown", "expanded": expanded}
        occ = 0
        for n in r:
            occ |= BIT[n]
        for i in range(R):
            for d in range(4):
                to = NB[r[i] * 4 + d]
                if to < 0 or (occ & BIT[to]):
                    continue
                m2 = m
                if m & BIT[to]:
                    dest = NB[to * 4 + d]
                    if dest < 0 or (m & BIT[dest]) or (occ & BIT[dest]):
                        continue
                    m2 = (m & ~BIT[to]) | BIT[dest]
                    if info(m2)[3]:
                        continue
                r2 = list(r)
                r2[i] = to
                r2 = tuple(r2)
                k = k_of(m2, r2)
                g = g0 + 1
                if g >= best.get(k, INF):
                    continue
                ht = h(m2, r2)
                if ht == INF:
                    continue
                best[k] = g
                heap.push((g + ht, ht, g, m2, r2, nd, (i, d)))
    return {"status": "unsolvable", "expanded": expanded}


# ---------- Simultaneous model ----------
def _car_options(code, m, occ):
    """Options for one car: [op, new code, cap from, cap to]."""
    n, d = code >> 2, code & 3
    out = [(0, code, -1, -1), (2, n * 4 + ((d + 1) & 3), -1, -1), (3, n * 4 + ((d + 3) & 3), -1, -1)]
    t = NB[n * 4 + d]
    if t >= 0 and not (occ & BIT[t]):
        if m & BIT[t]:
            dest = NB[t * 4 + d]
            if dest >= 0 and not (m & BIT[dest]) and not (occ & BIT[dest]):
                out.append((1, t * 4 + d, t, dest))
        else:
            out.append((1, t * 4 + d, -1, -1))
    return out


def _expand(m, cars):
    """All legal joint steps from (m, cars): (ops, cars', m', pushed, actions)."""
    occ = 0
    for c in cars:
        occ |= BIT[c >> 2]
    out = []
    options = [_car_options(car, m, occ) for car in cars]
    chosen, destinations = [], set()

    def expand(index, m2, pushed_from, pushed_to, actions):
        if index == len(cars):
            if actions:
                out.append((tuple(option[0] for option in chosen),
                            tuple(option[1] for option in chosen), m2,
                            bool(pushed_from), actions))
            return
        for option in options[index]:
            destination = option[1] >> 2
            if destination in destinations or destination in pushed_to:
                continue
            source, cap_destination = option[2], option[3]
            if source >= 0:
                if source in pushed_from or cap_destination in pushed_to or cap_destination in destinations:
                    continue
                next_m = (m2 & ~BIT[source]) | BIT[cap_destination]
                pushed_from.add(source)
                pushed_to.add(cap_destination)
            else:
                next_m = m2
            destinations.add(destination)
            chosen.append(option)
            expand(index + 1, next_m, pushed_from, pushed_to, actions + (option[0] != 0))
            chosen.pop()
            destinations.remove(destination)
            if source >= 0:
                pushed_from.remove(source)
                pushed_to.remove(cap_destination)

    expand(0, m, set(), set(), 0)
    return out


def _state_cars(s):
    return tuple(n * 4 + d for n, d in s["robots"])


def _from_code(m, cars):
    return {"caps": caps_of_mask(m), "robots": [(c >> 2, c & 3) for c in cars]}


def joint_actions(s):
    return [{"ops": list(ops), "actions": actions, "pushed": pushed, "state": _from_code(m2, cars)}
            for ops, cars, m2, pushed, actions in _expand(mask_of(s["caps"]), _state_cars(s))]


def apply_ops(s, ops):
    """Checked transition, e.g. ops [1, 3] = car 1 forward, car 2 rotate ccw."""
    ops = [int(o) for o in ops]
    if len(ops) != len(s["robots"]):
        raise ValueError("illegal step: wrong number of car digits")
    for a in joint_actions(s):
        if a["ops"] == ops:
            return a["state"]
    raise ValueError("illegal step: " + "".join(map(str, ops)))


def _code_key(m, cars):
    return m, tuple(sorted(cars))


def _make_code_heuristic(goals, R, info):
    goal_mask = mask_of(goals)

    def heuristic(m, cars):
        caps, sm, mx, _dead = info(m)
        if sm == INF:
            return INF
        if sm == 0:
            blocking = 0
            for c in cars:
                n = c >> 2
                if (goal_mask & BIT[n]) and not (m & BIT[n]):
                    blocking += 1
            return BIG + blocking if blocking else 0
        ready = 255
        for c in cars:
            row = c * 80
            for cap in caps:
                for p in PUSHES[cap]:
                    v = NEED[row + p]
                    if v < ready:
                        ready = v
        return (ready + max(-(-sm // R), mx)) * BIG + sm + ready
    return heuristic


def seq_to_joint(initial, seq):
    """A one-car-at-a-time plan as simultaneous steps: turn the moving car (shortest way), then go."""
    s = clone(initial)
    steps = []
    for robot, d in seq:
        rd = s["robots"][robot][1]
        need = (d - rd + 4) % 4
        rot = [3] if need == 3 else [2, 2] if need == 2 else [2] if need == 1 else []
        for op in rot + [1]:
            ops = [op if i == robot else 0 for i in range(len(s["robots"]))]
            steps.append(ops)
            s = apply_ops(s, ops)
    return steps


def cost(plan_steps):
    return len(plan_steps) * BIG + sum(sum(1 for o in ops if o != 0) for ops in plan_steps)


def solve_joint(initial, goals, witness=None, bound=INF, seconds=120.0, max_nodes=3000000, progress=None):
    """A* over simultaneous steps. Returns {"status", "plan", "optimal", "expanded", "ms"}."""
    start = time.perf_counter()
    info = make_info(goals)
    R = len(initial["robots"])
    heuristic = _make_code_heuristic(goals, R, info)
    goal_mask = mask_of(goals)
    incumbent, limit = None, bound
    if witness is not None and cost(witness) < limit:
        incumbent, limit = witness, cost(witness)
    m0, c0 = mask_of(initial["caps"]), _state_cars(initial)
    h0 = heuristic(m0, c0)
    heap = _Heap()
    best = {_code_key(m0, c0): 0}
    # node = (f, h, g, m, cars, parent, ops)
    if h0 < limit:
        heap.push((h0, h0, 0, m0, c0, None, None))
    expanded = 0

    def finish(plan_steps, optimal):
        return {"status": "solved" if plan_steps else "none", "plan": plan_steps, "optimal": optimal,
                "expanded": expanded, "ms": (time.perf_counter() - start) * 1000}

    while heap:
        if heap.a[0][0] >= limit:
            break
        nd = heap.pop()
        _f, _h, g0, m, c, _p, _o = nd
        if best.get(_code_key(m, c)) != g0:
            continue
        if (m & ~goal_mask) == 0:
            ok = True
            for x in c:
                n = x >> 2
                if (goal_mask & BIT[n]) and not (m & BIT[n]):
                    ok = False
            if ok:
                plan_steps = []
                x = nd
                while x[5] is not None:
                    plan_steps.append(list(x[6]))
                    x = x[5]
                plan_steps.reverse()
                return finish(plan_steps, True)
        expanded += 1
        if expanded > max_nodes or (expanded % 500 == 0 and time.perf_counter() - start > seconds):
            return finish(incumbent, False)
        for ops, c2, m2, pushed, actions in _expand(m, c):
            if pushed and info(m2)[3]:
                continue
            g = g0 + BIG + actions
            k = _code_key(m2, c2)
            if g >= best.get(k, INF):
                continue
            h = heuristic(m2, c2)
            if h == INF or g + h >= limit:
                continue
            best[k] = g
            heap.push((g + h, h, g, m2, c2, nd, ops))
        if progress and expanded % 2000 == 0:
            progress(expanded)
    return finish(incumbent, True)


# ---------- Whole task: Petoi lifts (start), cars, Petoi places (end) ----------
def plan(caps=None, robots=None, goals=GOALS, state=None, seconds=120.0, max_nodes=3000000,
         feasible_nodes=600000, progress=None):
    """Plan the whole task.

    caps:   list of cap nodes; robots: list of (node, heading); goals: list of goal nodes.
    Returns a dict with "status" ("solved" or "failed"), "sequence" (program string),
    "tokens" (list of 3-digit strings), "steps", "states", "lift", "placed", "car_steps",
    "actions", "optimal", "expanded", "ms".
    """
    goals = list(goals)
    initial = clone(state) if state is not None else make_state(caps, robots)
    validate(initial, goals)
    t0 = time.perf_counter()
    bounds = make_bounds(goals)
    # 1. Fewest caps the Petoi must lift so that the cars can put the rest on goals.
    options, unknown = [], False
    proof = deadlock(initial, goals, bounds)
    suspects = set(proof["nodes"]) if proof else set()
    order = sorted(initial["caps"], key=lambda n: (0 if n in suspects else 1, n))
    for k in range(len(initial["caps"]) + 1):
        if options:
            break
        for lift in itertools.combinations(order, k):
            sub = {"robots": list(initial["robots"]), "caps": [n for n in initial["caps"] if n not in lift]}
            if deadlock(sub, goals, bounds):
                continue
            if progress:
                progress({"phase": "feasible", "lift": list(lift)})
            f = feasible(sub, goals, max_nodes=feasible_nodes)
            if f["status"] == "unknown":
                unknown = True
            if f["status"] == "solvable":
                options.append({"lift": list(lift), "state": sub, "witness": seq_to_joint(sub, f["plan"])})
    if not options:
        return {"status": "failed",
                "reason": "solvability check hit its limit" if unknown else "no feasible Petoi plan found",
                "ms": (time.perf_counter() - t0) * 1000}
    # 2. Shortest simultaneous car plan; with several lift choices, keep the best one.
    options.sort(key=lambda o: cost(o["witness"]))
    best_option, best_plan, optimal, expanded = None, None, True, 0
    for option in options:
        r = solve_joint(option["state"], goals, witness=option["witness"],
                        bound=cost(best_plan) if best_plan else INF, seconds=seconds, max_nodes=max_nodes,
                        progress=(lambda n, e=expanded: progress({"phase": "search", "expanded": e + n})) if progress else None)
        expanded += r["expanded"]
        optimal = optimal and r["optimal"]
        if r["plan"] and (best_plan is None or cost(r["plan"]) < cost(best_plan)):
            best_plan, best_option = r["plan"], option
    return build_result(initial, goals, best_option["lift"], best_plan,
                        {"optimal": optimal, "expanded": expanded,
                         "ms": (time.perf_counter() - t0) * 1000, "proof": proof})


def build_result(initial, goals, lift, car_plan, extra=None):
    """Full step list: Petoi lifts, car steps, Petoi places; each Petoi step keeps every car still."""
    steps, states = [], [clone(initial)]
    for cap in lift:
        last = states[-1]
        steps.append({"type": "petoi", "phase": "lift", "cap": cap})
        states.append({"robots": list(last["robots"]), "caps": [n for n in last["caps"] if n != cap]})
    for ops in car_plan:
        steps.append({"type": "cars", "ops": list(ops)})
        states.append(apply_ops(states[-1], ops))
    empty = [g for g in goals if g not in states[-1]["caps"]]
    for goal in empty:
        last = states[-1]
        steps.append({"type": "petoi", "phase": "place", "cap": goal})
        states.append({"robots": list(last["robots"]), "caps": sorted(last["caps"] + [goal])})
    if not solved(states[-1], goals):
        raise RuntimeError("replay of the plan did not fill every goal")
    seq = sequence(steps, len(initial["robots"]))
    out = {"status": "solved", "lift": list(lift), "placed": empty, "steps": steps, "states": states,
           "car_steps": len(car_plan), "actions": sum(sum(1 for o in ops if o != 0) for ops in car_plan),
           "sequence": seq, "tokens": seq.split(",") if seq else []}
    out.update(extra or {})
    return out


def sequence(steps, robot_count=2):
    """Pocketbot program string: Petoi digit followed by one digit per Pocketbot."""
    tokens = []
    width = max(2, robot_count)
    for st in steps:
        if st["type"] == "petoi":
            tokens.append("2" + "0" * width)
        else:
            ops = st["ops"]
            if len(ops) != robot_count or any(op not in range(4) for op in ops):
                raise ValueError("each car step must contain one valid operation per Pocketbot")
            tokens.append("1" + "".join(str(op) for op in ops).ljust(width, "0"))
    return ",".join(tokens)


def replay_sequence(initial, goals, text, lift=()):
    """Inverse of sequence(): replays a string from the start, checking every step. Returns the states."""
    s = clone(initial)
    states = [clone(s)]
    lifts = list(lift)
    tokens = [t.strip() for t in text.split(",") if t.strip()]
    for step, token in enumerate(tokens, 1):
        try:
            s = _replay_token(s, goals, token, lifts)
        except ValueError as err:
            raise ValueError(f"step {step} ({token}): {err}") from None
        states.append(clone(s))
    return states


def _replay_token(s, goals, token, lifts):
    """One step of replay_sequence(): Petoi action or one op digit per Pocketbot."""
    width = max(2, len(s["robots"]))
    if len(token) != width + 1 or token[0] not in "12" or any(ch not in "0123" for ch in token[1:]):
        raise ValueError("bad token: " + token)
    if token[0] == "2":
        if any(ch != "0" for ch in token[1:]):
            raise ValueError("cars must stay while the Petoi acts: " + token)
        if lifts:
            cap = lifts.pop(0)
            return {"robots": s["robots"], "caps": [n for n in s["caps"] if n != cap]}
        g = next((g for g in goals if g not in s["caps"] and all(n != g for n, _ in s["robots"])), None)
        if g is None:
            raise ValueError("no empty goal to place a cap on")
        return {"robots": s["robots"], "caps": sorted(s["caps"] + [g])}
    if any(ch != "0" for ch in token[1 + len(s["robots"]):]):
        raise ValueError("unused Pocketbot token digits must be zero: " + token)
    return apply_ops(s, [int(token[i + 1]) for i in range(len(s["robots"]))])


# ---------- Scenarios (heading 0 = north) ----------
def _rng(seed):
    """mulberry32, bit-identical to the simulator's random generator."""
    a = seed & 0xFFFFFFFF

    def imul(x, y):
        return (x * y) & 0xFFFFFFFF

    def random():
        nonlocal a
        a = (a + 0x6D2B79F5) & 0xFFFFFFFF
        t = a
        t = imul(t ^ (t >> 15), t | 1)
        t = (t ^ ((t + imul(t ^ (t >> 7), t | 61)) & 0xFFFFFFFF)) & 0xFFFFFFFF
        return ((t ^ (t >> 14)) & 0xFFFFFFFF) / 4294967296
    return random


def _shuffled(lst, random):
    a = list(lst)
    for i in range(len(a) - 1, 0, -1):
        j = int(random() * (i + 1))
        a[i], a[j] = a[j], a[i]
    return a


def _random_layout(random):
    nodes = _shuffled(range(N_NODES), random)
    return {"caps": sorted(nodes[:6]), "robots": [(n, int(random() * 4)) for n in nodes[6:8]]}


def solvable_random(seed=1):
    """Random layout the cars can finish without the Petoi: at most two caps already on goals."""
    random, goals = _rng(seed), list(GOALS)
    bounds = make_bounds(goals)
    for _ in range(400):
        s = _random_layout(random)
        if goal_count(s, goals) > 2 or deadlock(s, goals, bounds):
            continue
        f = feasible(s, goals, max_nodes=60000)
        if f["status"] == "solvable" and len(f["plan"]) > 0:
            return s
    raise RuntimeError("random generation failed")


SCENES = {
    "demo": ([6, 8, 9, 10, 14, 15], [(12, 0), (17, 0)]),
    "ongoal": ([0, 1, 4, 7, 10, 14], [(5, 0), (13, 0)]),
    "edge": ([8, 9, 10, 11, 13, 15], [(16, 0), (17, 0)]),
    "bottom": ([6, 8, 9, 10, 14, 19], [(12, 0), (17, 0)]),
    "frozen": ([8, 9, 10, 12, 13, 14], [(7, 3), (11, 3)]),
    "corner": ([12, 15, 16, 17, 18, 19], [(8, 2), (9, 0)]),
}


def scenario(name, seed=12):
    """Initial state of a simulator scene: demo, ongoal, edge, bottom, frozen, corner, random, arbitrary."""
    if name == "random":
        return solvable_random(seed)
    if name == "arbitrary":
        return _random_layout(_rng(seed))
    caps, robots = SCENES.get(name, SCENES["demo"])
    return make_state(caps, robots)


# ---------- Text helpers ----------
def pose_text(n, d):
    x, y = xy(n)
    return f"({x},{y}){HEADING_NAMES[d]}"


def describe(result):
    """Human-readable step list."""
    lines = []
    for i, (st, token) in enumerate(zip(result["steps"], result["tokens"]), 1):
        after = result["states"][i]
        if st["type"] == "petoi":
            x, y = xy(st["cap"])
            what = f"Petoi {'lifts the cap at' if st['phase'] == 'lift' else 'places a cap on goal'} ({x},{y})"
        else:
            what = ", ".join(f"car {j + 1} {OP_NAMES[o]}" for j, o in enumerate(st["ops"]))
        poses = "  ".join(f"car {j + 1} {pose_text(n, d)}" for j, (n, d) in enumerate(after["robots"]))
        lines.append(f"{i:3d}  {token}  {what:<40s} -> {poses}")
    return "\n".join(lines)


def _parse_nodes(text):
    """'6,8,9' or '(2,1);(0,3)' -> node list."""
    text = text.strip()
    if not text:
        return []
    if "(" in text:
        out = []
        for part in text.replace(" ", "").split(";"):
            x, y = part.strip("()").split(",")
            out.append(node(int(x), int(y)))
        return out
    return [int(v) for v in text.split(",")]


def _parse_robots(text):
    """'12:N,17:E' (node:heading) -> [(12, 0), (17, 1)]; heading N/E/S/W or 0..3."""
    out = []
    for part in text.split(","):
        n, d = part.split(":")
        d = d.strip().upper()
        out.append((int(n), HEADING_NAMES.index(d) if d in HEADING_NAMES else int(d)))
    return out


def main(argv=None):
    import argparse
    p = argparse.ArgumentParser(description="Pocketbot cap-pushing planner (simultaneous steps).")
    p.add_argument("--scene", help="demo, ongoal, edge, bottom, frozen, corner, random, arbitrary")
    p.add_argument("--seed", type=int, default=12, help="seed for --scene random / arbitrary")
    p.add_argument("--caps", help="cap nodes, e.g. 6,8,9,10,14,15 or (2,1);(0,2);...")
    p.add_argument("--robots", help="cars as node:heading, e.g. 12:N,17:N (heading N/E/S/W or 0-3)")
    p.add_argument("--goals", help="goal nodes (default 0,1,2,3,4,5)")
    p.add_argument("--seconds", type=float, default=120.0, help="search time limit (default 120)")
    p.add_argument("--json", action="store_true", help="print the result as JSON")
    p.add_argument("--check", metavar="SEQUENCE", help="replay a program string instead of planning")
    p.add_argument("--lift", help="with --check: caps the Petoi lifts at the start, in order (nodes)")
    a = p.parse_args(argv)
    goals = _parse_nodes(a.goals) if a.goals else list(GOALS)
    if a.caps or a.robots:
        if not (a.caps and a.robots):
            p.error("--caps and --robots go together")
        state = make_state(_parse_nodes(a.caps), _parse_robots(a.robots))
    else:
        state = scenario(a.scene or "demo", a.seed)
    if a.check:
        validate(state, goals)
        try:
            states = replay_sequence(state, goals, a.check, _parse_nodes(a.lift) if a.lift else ())
        except ValueError as err:
            print("ILLEGAL:", err)
            return 1
        print(f"OK: {len(states) - 1} steps replayed; all goals filled: {solved(states[-1], goals)}")
        return 0
    r = plan(state=state, goals=goals, seconds=a.seconds)
    if a.json:
        out = {k: r.get(k) for k in ("status", "reason", "sequence", "tokens", "lift", "placed",
                                     "car_steps", "actions", "optimal", "expanded", "ms")}
        out.update({"initial": state, "goals": goals})
        print(json.dumps(out, ensure_ascii=False))
        return 0 if r["status"] == "solved" else 1
    print("caps:  ", " ".join(pose_text(n, 0)[:-1] for n in state["caps"]))
    print("cars:  ", "  ".join(pose_text(n, d) for n, d in state["robots"]))
    if r["status"] != "solved":
        print("FAILED:", r["reason"])
        return 1
    petoi = "no Petoi" if not r["lift"] else \
        f"Petoi lifts {len(r['lift'])} cap(s) at the start and places {len(r['placed'])} at the end"
    print(f"plan:   {r['car_steps']} car steps, {r['actions']} actions, {petoi}, "
          f"{'proven shortest' if r['optimal'] else 'NOT proven shortest (time limit)'}, "
          f"{r['expanded']} states, {r['ms'] / 1000:.1f} s")
    print()
    print(describe(r))
    print()
    print("SEQUENCE:", r["sequence"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
