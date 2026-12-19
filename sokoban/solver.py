"""Typed and file-based entry points to the existing Pocketbot path planner."""

# This logic/func is from Pocketbot_Path_Planner/python/pocketbot_planner.py;
# modified by the Sokoban integration only for puzzle-file and interactive input.
import json
import os
import pocketbot_planner as planner


def parse_robot_pose(value):
    """Parse node:heading using the planner's N/E/S/W convention."""
    node_text, heading_text = value.split(":", 1)
    heading_text = heading_text.strip().upper()
    heading = planner.HEADING_NAMES.index(heading_text) if heading_text in planner.HEADING_NAMES else int(heading_text)
    return int(node_text), heading


def solve(caps, robots, goals=None, seconds=120.0):
    """Run the planner and retain the complete before/after state sequence."""
    goals = list(planner.GOALS if goals is None else goals)
    initial = planner.make_state(caps, robots)
    planner.validate(initial, goals)
    if planner.solved(initial, goals):
        result = planner.build_result(initial, goals, [], [])
        result.update({"optimal": True, "expanded": 0, "ms": 0.0})
    else:
        result = planner.plan(state=initial, goals=goals, seconds=seconds)
    if result["status"] != "solved":
        raise RuntimeError(result.get("reason", "planner did not find a solution"))
    return {
        "status": result["status"],
        "initial": initial,
        "goals": goals,
        "sequence": result["sequence"],
        "tokens": result["tokens"],
        "steps": result["steps"],
        "states": result["states"],
        "lift": result["lift"],
        "placed": result["placed"],
        "optimal": result["optimal"],
        "expanded": result["expanded"],
        "ms": result["ms"],
    }


def load_puzzle(path):
    """Load {caps, robots, goals?} JSON; robots may be [[node, heading], ...]."""
    with open(path, "r", encoding="utf-8") as file:
        puzzle = json.load(file)
    robots = []
    for robot in puzzle["robots"]:
        if isinstance(robot, dict):
            robots.append(parse_robot_pose(f'{robot["node"]}:{robot["heading"]}'))
        elif isinstance(robot[1], str):
            robots.append(parse_robot_pose(f"{robot[0]}:{robot[1]}"))
        else:
            robots.append((int(robot[0]), int(robot[1])))
    return solve(puzzle["caps"], robots, puzzle.get("goals"))


def save_solution(result, path):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as file:
        json.dump(result, file, indent=2)


def prompt_puzzle():
    """Interactive position entry for a puzzle using node numbers and headings."""
    caps = [int(value.strip()) for value in input("Cap nodes (comma-separated): ").split(",") if value.strip()]
    robots = [parse_robot_pose(value.strip()) for value in input(
        "Pocketbots as node:heading, e.g. 12:N,17:E: ").split(",") if value.strip()]
    goals_text = input("Goal nodes [0,1,2,3,4,5]: ").strip()
    goals = [int(value.strip()) for value in goals_text.split(",")] if goals_text else None
    return solve(caps, robots, goals)
