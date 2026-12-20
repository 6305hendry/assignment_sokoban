"""Request validation and stable API diagnostics."""
from .field import get_field


def validate_plan_request(data: dict) -> list[dict]:
    issues = []
    if data.get("schema_version") != 2:
        issues.append({"code": "SCHEMA_VERSION", "message": "schema_version must be 2"})
        return issues
    try:
        field = get_field(data.get("field_id", ""))
    except ValueError as exc:
        return [{"code": "FIELD_ID", "message": str(exc)}]
    robots = data.get("robots")
    caps = data.get("active_caps")
    if not isinstance(robots, list) or not 1 <= len(robots) <= 3:
        issues.append({"code": "ROBOT_COUNT", "message": "Configure one to three Pocketbots"})
        robots = []
    if not isinstance(caps, list) or len(caps) > 4:
        issues.append({"code": "ACTIVE_CAP_LIMIT", "message": "At most four caps may be active on the field"})
        caps = []
    remaining = data.get("remaining_caps", 0)
    if not isinstance(remaining, int) or not 0 <= remaining <= 8 - len(caps):
        issues.append({"code": "TOTAL_CAP_LIMIT", "message": "Active and remaining caps must total at most eight"})
    if len({r.get("id") for r in robots if isinstance(r, dict)}) != len(robots):
        issues.append({"code": "ROBOT_IDS", "message": "Pocketbot IDs must be unique"})
    for robot in robots:
        if not isinstance(robot, dict) or robot.get("id") not in (20, 21, 22):
            issues.append({"code": "ROBOT_ID", "message": "Pocketbot IDs must be 20, 21 or 22"})
            continue
        if robot.get("node") not in field.nodes or robot.get("heading") not in ("N", "E", "S", "W"):
            issues.append({"code": "ROBOT_POSE", "message": f"Invalid pose for Pocketbot {robot['id']}"})
    ids = set()
    for cap in caps:
        if not isinstance(cap, dict) or not cap.get("track_id"):
            issues.append({"code": "CAP_TRACK_ID", "message": "Each active cap needs a virtual track_id"})
            continue
        if cap["track_id"] in ids:
            issues.append({"code": "CAP_TRACK_ID_DUPLICATE", "message": "Cap track IDs must be unique"})
        ids.add(cap["track_id"])
        if cap.get("node") not in field.nodes:
            issues.append({"code": "CAP_OFF_LINE", "message": f"Cap {cap['track_id']} needs Petoi recovery before planning"})
    occupied = [r.get("node") for r in robots if isinstance(r, dict)] + [c.get("node") for c in caps if isinstance(c, dict)]
    if len(occupied) != len(set(occupied)):
        issues.append({"code": "OCCUPIED_NODE", "message": "Robots and caps cannot occupy the same node"})
    goals = data.get("goals")
    if goals is None:
        completed = set(data.get("completed_goals", []))
        goals = [n for n in field.goals if n not in completed][:len(caps)]
        data["goals"] = goals
    if not isinstance(goals, list) or len(goals) != len(caps) or any(n not in field.nodes for n in goals):
        issues.append({"code": "GOALS", "message": "Provide one valid field node as a goal for each active cap"})
    elif len(set(goals)) != len(goals):
        issues.append({"code": "GOAL_DUPLICATE", "message": "Each active cap needs a distinct goal node"})
    completed = data.get("completed_goals", [])
    if not isinstance(completed, list) or any(n not in field.nodes for n in completed):
        issues.append({"code": "COMPLETED_GOALS", "message": "Completed goals must be valid field nodes"})
    if set(goals or []) & set(completed or []):
        issues.append({"code": "GOAL_ALREADY_COMPLETE", "message": "Current goals cannot include completed goals"})
    for cap in caps:
        if isinstance(cap, dict) and isinstance(cap.get("confidence", 1), (int, float)) and cap.get("confidence", 1) < 0.5:
            issues.append({"code": "CAP_CONFIDENCE", "message": f"Cap {cap.get('track_id')} confidence is too low to plan"})
    return issues
