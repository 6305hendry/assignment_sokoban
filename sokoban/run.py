"""Command-line entry point for calibration, solving, live vision and execution."""

import argparse
import glob
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from executor import Executor
from solver import load_puzzle, parse_robot_pose, prompt_puzzle, save_solution, solve
from vision import VisionSystem, calibrate_live, load_config, view_live


def latest_calibration(cfg):
    directory = os.path.join(os.path.dirname(__file__), cfg["vision"]["calibration_dir"])
    matches = glob.glob(os.path.join(directory, "*_gvs.json"))
    if not matches:
        raise FileNotFoundError("No saved calibration found. Run: python run.py calibrate")
    return max(matches, key=os.path.getmtime)[:-9]


def load_solution(path):
    with open(path, "r", encoding="utf-8") as file:
        result = json.load(file)
    if result.get("status") != "solved" or "states" not in result or "tokens" not in result:
        raise ValueError(f"{path} is not a saved Sokoban solution.")
    return result


def run_solver(args, cfg):
    if args.input:
        result = load_puzzle(args.input)
    elif args.from_vision:
        prefix = args.calibration or latest_calibration(cfg)
        vision = VisionSystem(cfg, prefix)
        try:
            state = None
            for _ in range(3):
                vision.observe()
                state = vision.board_state()
            result = solve(state["caps"], state["robots"], cfg["field"]["goals"], args.seconds)
        finally:
            vision.close()
    elif args.caps and args.robots:
        caps = [int(value) for value in args.caps.split(",") if value]
        robots = [parse_robot_pose(value) for value in args.robots.split(",") if value]
        goals = [int(value) for value in args.goals.split(",")] if args.goals else None
        result = solve(caps, robots, goals, args.seconds)
    elif args.interactive:
        result = prompt_puzzle()
    else:
        raise ValueError("Choose --interactive, --input FILE, --from-vision, or both --caps and --robots.")
    if args.output:
        save_solution(result, args.output)
        print(f"[solver] saved plan and state sequence to {args.output}")
    print(f"[solver] {len(result['tokens'])} moves; optimal={result['optimal']}; "
          f"sequence: {result['sequence']}")
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["calibrate", "view", "solve", "execute", "run"])
    parser.add_argument("--config", help="integrated system YAML (default: config.yaml)")
    parser.add_argument("--calibration", help="calibration prefix or *_gvs.json file")
    parser.add_argument("--color", choices=["blue", "red", "green"],
                        help="cap color profile for live calibration (click sampling is also available)")
    parser.add_argument("--input", help="puzzle JSON or saved solution JSON")
    parser.add_argument("--output", help="write the solution JSON")
    parser.add_argument("--interactive", action="store_true", help="type cap and Pocketbot nodes")
    parser.add_argument("--from-vision", action="store_true", help="read the initial puzzle from live vision")
    parser.add_argument("--caps", help="comma-separated cap nodes, e.g. 6,8,9,10,14,15")
    parser.add_argument("--robots", help="Pocketbots as node:heading, e.g. 12:N,17:E")
    parser.add_argument("--goals", help="comma-separated goal nodes")
    parser.add_argument("--seconds", type=float, default=120.0, help="planner search time limit")
    parser.add_argument("--plan", help="saved solution JSON for execute")
    parser.add_argument("--live", action="store_true", help="ARM hardware output (otherwise dry-run)")
    args = parser.parse_args(argv)
    cfg = load_config(args.config)
    if args.color:
        cfg["vision"]["color_profile"] = args.color
        cfg["vision"]["_force_color_profile"] = True

    if args.mode == "calibrate":
        prefix = calibrate_live(cfg)
        print(f"[vision] calibration prefix: {prefix}")
        return 0
    if args.mode == "view":
        prefix = args.calibration or latest_calibration(cfg)
        view_live(cfg, prefix)
        return 0
    if args.mode == "solve":
        result = run_solver(args, cfg)
        if not args.output:
            print(json.dumps(result, indent=2))
        return 0
    if args.mode == "execute":
        if not args.plan:
            raise ValueError("execute requires --plan FILE.")
        result = load_solution(args.plan)
        vision = VisionSystem(cfg, args.calibration or latest_calibration(cfg)) if args.live else None
        executor = Executor(cfg, vision, live=args.live)
        try:
            executor.execute(result)
        finally:
            executor.close()
            if vision:
                vision.close()
        return 0
    if args.mode == "run":
        if args.input:
            result = load_solution(args.input) if args.input.lower().endswith(".solution.json") \
                else load_puzzle(args.input)
        elif args.interactive:
            result = prompt_puzzle()
        else:
            prefix = args.calibration or latest_calibration(cfg)
            vision = VisionSystem(cfg, prefix)
            try:
                vision.observe()
                board = vision.board_state()
                result = solve(board["caps"], board["robots"], cfg["field"]["goals"], args.seconds)
                print("[solver] planned from observed positions.")
                executor = Executor(cfg, vision, live=args.live)
                try:
                    executor.execute(result)
                finally:
                    executor.close()
            finally:
                vision.close()
            return 0
        if args.live:
            vision = VisionSystem(cfg, args.calibration or latest_calibration(cfg))
        else:
            vision = None
        executor = Executor(cfg, vision, live=args.live)
        try:
            executor.execute(result)
        finally:
            executor.close()
            if vision:
                vision.close()
        return 0
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, RuntimeError, FileNotFoundError, TimeoutError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        sys.exit(1)
