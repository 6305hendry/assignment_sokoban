"""Forward-only Sokoban transitions on a field graph."""
HEADINGS = ("N", "E", "S", "W")
DELTA = {"N": (0, -1), "E": (1, 0), "S": (0, 1), "W": (-1, 0)}


def transition(field, state, robot_index: int, action: str):
    robots = [dict(r) for r in state["robots"]]
    caps = [dict(c) for c in state["active_caps"]]
    robot = robots[robot_index]
    if action in ("left", "right"):
        offset = -1 if action == "left" else 1
        robot["heading"] = HEADINGS[(HEADINGS.index(robot["heading"]) + offset) % 4]
        return {**state, "robots": robots, "active_caps": caps}, None
    if action != "forward":
        return None, None
    x, y = field.xy(robot["node"])
    dx, dy = DELTA[robot["heading"]]
    target_xy = (x + dx, y + dy)
    target = next((n for n in field.nodes if field.xy(n) == target_xy), None)
    if target is None or target not in field.neighbors(robot["node"]):
        return None, None
    if any(r["node"] == target for i, r in enumerate(robots) if i != robot_index):
        return None, None
    cap = next((c for c in caps if c["node"] == target), None)
    if cap:
        beyond_xy = (target_xy[0] + dx, target_xy[1] + dy)
        beyond = next((n for n in field.nodes if field.xy(n) == beyond_xy), None)
        if beyond is None or beyond not in field.neighbors(target):
            return None, None
        if any(c["node"] == beyond for c in caps) or any(r["node"] == beyond for r in robots):
            return None, None
        cap["node"] = beyond
    robot["node"] = target
    return {**state, "robots": robots, "active_caps": caps}, (cap["track_id"] if cap else None)
