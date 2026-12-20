# Python planner logic

This directory contains the v2 planning logic and a dependency-free local JSON API.

## Start the API

```sh
cd pocketbot_path_planner_v2
uv run main.py
```

The same server provides the API and web page at `http://127.0.0.1:8765`.

## Endpoints

- `GET /api/v2/health`
- `GET /api/v2/fields`
- `POST /api/v2/plan`
- `POST /api/v2/transition`

The request and response shape is described in the parent `project-structure.md`.

## Current implementation limits

- Field node/edge topology is a first-pass 3-row orthogonal graph for 4- and 5-column variants. It has not yet been verified against the exact black-line geometry in the supplied A3 templates. Do not use it to drive hardware.
- The phase state does not yet model already placed goal caps as physical obstacles/cap inventory across later refills. The completed-goal lifecycle still needs agreement and implementation.
- The search is a simple joint state search with one robot action per transition. A* currently uses `h=0` to preserve optimality until a valid heuristic is established; BFS is intended for small states. Both can reach the expansion limit on larger state spaces.
- The service returns a simulated Pocketbot action sequence and push-barrier metadata. It does not compile EEPROM plans, communicate over IR, execute robot motion, or connect a Petoi controller.
- The FSM transition endpoint is an in-memory preview session, not persistent run state.
