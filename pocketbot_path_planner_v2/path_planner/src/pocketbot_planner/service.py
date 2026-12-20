"""Planner service used by the local HTTP API."""
from .domain.field import FIELDS, get_field
from .domain.validation import validate_plan_request
from .algorithms.search import astar, bfs


def fields_response():
    return {"schema_version": 2, "fields": [
        {"field_id": f.field_id, "rows": f.rows, "columns": f.columns,
         "nodes": list(f.nodes), "edges": [list(e) for e in f.edges], "goals": list(f.goals)}
        for f in FIELDS.values()]}


def plan_request(data: dict) -> dict:
    errors = validate_plan_request(data)
    if errors:
        return {"schema_version": 2, "status": "invalid", "diagnostics": errors}
    field = get_field(data["field_id"])
    state = {"robots": data["robots"], "active_caps": data["active_caps"]}
    goals = data["goals"]
    backend = data.get("algorithm", "astar")
    search = {"astar": astar, "bfs": bfs}.get(backend)
    if search is None:
        return {"schema_version": 2, "status": "invalid", "diagnostics": [{"code": "ALGORITHM", "message": "algorithm must be astar or bfs"}]}
    result = search(field, state, goals)
    barriers = []
    for index, action in enumerate(result.get("actions", []), 1):
        if action.get("pushed_cap"):
            barriers.append({"after_action": index, "kind": "post_push_recovery", "required_robot_ids": [action["robot_id"]]})
    result.update({"schema_version": 2, "run_id": data.get("run_id"), "field_id": field.field_id,
                   "phase_id": data.get("phase_id", 1), "robot_plans": result.pop("actions", []),
                   "barriers": barriers, "goals": goals, "completed_goals": data.get("completed_goals", []),
                   "petoi_request": None, "diagnostics": []})
    return result
