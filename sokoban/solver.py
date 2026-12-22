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
    solution = {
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
    solution["command_sequence"] = build_command_sequence(solution)
    return solution


def build_command_sequence(solution):
    """Create open-loop firmware commands, including retreat immediately after each push."""
    if len(solution["states"]) != len(solution["steps"]) + 1:
        raise ValueError("Solution must contain exactly one more state than planner steps.")
    commands = []
    for index, step in enumerate(solution["steps"]):
        robot_count = len(solution["states"][index]["robots"])
        if step["type"] == "petoi":
            commands.append([0] * robot_count)
            continue
        before = solution["states"][index]
        caps = set(before["caps"])
        step_commands = list(step["ops"])
        if len(step_commands) != robot_count:
            raise ValueError("Each car step must contain one operation per Pocketbot.")
        pushers = []
        for robot_index, ((node, heading), operation) in enumerate(zip(before["robots"], step_commands)):
            if operation == 1 and planner.neighbor(node, heading) in caps:
                step_commands[robot_index] = 4
                pushers.append(robot_index)
        commands.append(step_commands)
        if pushers:
            retreat = [0] * robot_count
            for robot_index in pushers:
                retreat[robot_index] = 5
            commands.append(retreat)
    return commands


def load_puzzle(path):
    """Load {caps, robots, goals?} JSON; robots may be [[node, heading], ...]."""
    with open(path, "r", encoding="utf-8") as file:
        puzzle = json.load(file)
    if "pocketbot_count" in puzzle and puzzle["pocketbot_count"] != len(puzzle["robots"]):
        raise ValueError("pocketbot_count must match the number of robot poses in the puzzle.")
    robots = []
    for robot in puzzle["robots"]:
        if isinstance(robot, dict):
            robots.append(parse_robot_pose(f'{robot["node"]}:{robot["heading"]}'))
        elif isinstance(robot[1], str):
            robots.append(parse_robot_pose(f"{robot[0]}:{robot[1]}"))
        else:
            robots.append((int(robot[0]), int(robot[1])))
    result = solve(puzzle["caps"], robots, puzzle.get("goals"))
    if "robot_ids" in puzzle:
        if len(puzzle["robot_ids"]) != len(robots):
            raise ValueError("robot_ids must contain one EEPROM ID per robot pose.")
        result["robot_ids"] = puzzle["robot_ids"]
    return result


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
