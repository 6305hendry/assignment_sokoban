"""A* and BFS search over joint Pocketbot states."""
from collections import deque
import heapq
import itertools
import json
from ..domain.transitions import transition

ACTIONS = ("forward", "left", "right")


def _key(state):
    return json.dumps([sorted((r["id"], r["node"], r["heading"]) for r in state["robots"]),
                       sorted((c["track_id"], c["node"]) for c in state["active_caps"])], separators=(",", ":"))


def _done(state, goals):
    return {c["node"] for c in state["active_caps"]} == set(goals)


def _expand(field, state):
    for i, robot in enumerate(state["robots"]):
        for action in ACTIONS:
            nxt, pushed = transition(field, state, i, action)
            if nxt is not None:
                yield nxt, {"robot_id": robot["id"], "action": action, "pushed_cap": pushed}


def bfs(field, state, goals, max_expanded=120000):
    queue = deque([(state, [])])
    visited = {_key(state)}
    expanded = 0
    while queue:
        current, path = queue.popleft()
        if _done(current, goals):
            return {"status": "planned", "actions": path, "expanded": expanded, "optimal": True}
        expanded += 1
        if expanded >= max_expanded:
            return {"status": "limit", "actions": [], "expanded": expanded, "optimal": False}
        for nxt, action in _expand(field, current):
            k = _key(nxt)
            if k not in visited:
                visited.add(k)
                queue.append((nxt, path + [action]))
    return {"status": "no_plan", "actions": [], "expanded": expanded, "optimal": True}


def astar(field, state, goals, max_expanded=120000):
    # Zero heuristic is deliberately used until an admissible lower bound is proven
    # for these field graphs and phase constraints. This is uniform-cost A*.
    counter = itertools.count()
    heap = [(0, next(counter), state, [])]
    best = {_key(state): 0}
    expanded = 0
    while heap:
        cost, _, current, path = heapq.heappop(heap)
        if best.get(_key(current)) != cost:
            continue
        if _done(current, goals):
            return {"status": "planned", "actions": path, "expanded": expanded, "optimal": True,
                    "note": "A* currently uses h=0 until an admissible heuristic is established."}
        expanded += 1
        if expanded >= max_expanded:
            return {"status": "limit", "actions": [], "expanded": expanded, "optimal": False}
        for nxt, action in _expand(field, current):
            k = _key(nxt)
            new_cost = cost + 1
            if new_cost < best.get(k, 10**12):
                best[k] = new_cost
                heapq.heappush(heap, (new_cost, next(counter), nxt, path + [action]))
    return {"status": "no_plan", "actions": [], "expanded": expanded, "optimal": True}
