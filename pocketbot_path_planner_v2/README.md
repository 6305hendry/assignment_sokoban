# Pocketbot Path Planner v2

This folder contains the Pocketbot planner v2 web page and Python logic service. Keep `web/` for page files only, `path_planner/` for Python logic and API, and `assets/` for shared field patterns. The page uses Bootstrap CSS and a light theme.

See [project-structure.md](project-structure.md) for the structure and API boundary.

## Scope baseline

Use the current repository's [requirements](../document/requirement.md) and [system design](../document/design.md) as the behaviour baseline. The existing `Pocketbot_Path_Planner/` remains the v1 reference and is not the v2 app.

The v2 app should support only the supplied A3 3×4 and 3×5 field patterns, one to three Pocketbots, at most four active caps and eight caps across the complete task. It must represent Petoi recovery/refill and the post-push recovery barrier as task states. It must not present a browser-generated plan as EEPROM-ready or claim direct IR execution until those protocols are implemented and verified.

## Initial UI direction

- Light theme only.
- Plain, readable layout with a field selector, setup form, planner choice and result view.
- Keep the three algorithm choices understandable: A* and BFS are path-search options; Finite State Machine (FSM) is the task-flow controller that can coordinate either search option.
- No v1 algorithm report claims should be copied into v2 unless re-verified against the supported A3 graphs and v2 requirements.

## Run locally

Start the web page and Python API together from this directory:

```sh
cd /Users/thorthai/Documents/Codex/assignment_sokoban/pocketbot_path_planner_v2
uv run main.py
```

Open `http://127.0.0.1:8765`. The repository root pins Python 3.12 in `.python-version` and owns the uv project configuration.
