# V2 Project Structure Proposal

## Goal

Build a small planner with a light-theme web page and a separate Python logic backend. `web/` contains only page-facing files (HTML, CSS, JavaScript and static assets); `path_planner/` contains Python field/state validation, search algorithms, task-flow simulation and API. Prefer Bootstrap CSS for the page layout and controls. This proposal is for discussion before implementation.

## Algorithm choices

The three named choices do not solve the same problem, so the UI should explain their roles instead of presenting them as equivalent planner modes.

| Choice | Role | Strength | Limitation / fit |
| --- | --- | --- | --- |
| A* | Search for cap-push and robot action plans on the selected field graph | Can search larger state spaces efficiently when its heuristic is valid and admissible | Needs a carefully designed heuristic for the non-rectangular A3 patterns, caps and multiple robots. |
| BFS | Search the same kind of state space by increasing path depth | Simple and gives a shortest path when every transition has equal cost; useful as a reference on small cases | State-space growth can be high, especially with multiple robots and caps. Use it for small layouts and verification. |
| Finite State Machine (FSM) | Control task phases: observe, plan, execute, post-push barrier, recover, refill, replan, complete, hold | Makes recovery and refill transitions explicit and inspectable | FSM is not a path-search algorithm. It should call A* or BFS for a phase's Pocketbot plan. |

**Recommended composition:** FSM as the task coordinator, with A* and BFS selectable as the per-phase search backend. That gives three visible concepts while avoiding the misleading implication that an FSM itself finds shortest robot paths.

## Proposed directory tree

```text
pocketbot_path_planner_v2/
├── README.md
├── project-structure.md
├── assets/
│   └── field-patterns/
│       ├── grid_map_3x4_A3.png
│       └── grid_map_3x5_A3.png
├── web/
│   ├── index.html               # page shell and UI markup
│   ├── styles.css               # Bootstrap-based light theme and small overrides
│   └── app.js                   # page interactions and fetch calls to Python API
└── path_planner/
    ├── README.md
    ├── src/
    │   └── pocketbot_planner/
    │       ├── __init__.py
    │       ├── api.py           # HTTP request/response adapter
    │       ├── schemas.py       # validated request/result models
    │       ├── domain/
    │       │   ├── field.py     # explicit field graphs and A3 transforms
    │       │   ├── state.py     # robots, caps, goals and phase state
    │       │   ├── validation.py
    │       │   └── transitions.py
    │       ├── algorithms/
    │       │   ├── astar.py     # A* search backend
    │       │   ├── bfs.py       # BFS reference/search backend
    │       │   └── task_fsm.py  # phase, barrier, recovery and refill flow
    │       ├── service.py       # selects a backend and plans one phase
    │       └── fixtures.py      # example inputs for local development
```

The tree is a starting point. Keep `web/` limited to the page, its browser script and styles. Shared/static assets such as the supplied field patterns belong in the root `assets/` directory; the page may reference them with relative paths. Do not put search, graph transition, task-flow or backend code under `web/`. Keep all planner logic under `path_planner/`. A small Python HTTP framework can be selected when implementation begins. Prefer Bootstrap CSS and keep project-specific CSS limited to the light-theme palette and small page overrides.

## Web ↔ Python boundary

The page script in `web/app.js` sends JSON requests to the Python service and renders JSON responses. It must not implement a second copy of graph transitions, goal assignment, A*, BFS or FSM rules. Python modules should remain importable independently of the HTTP server.

| Request | Meaning |
| --- | --- |
| `POST /api/v2/plan` | Validate the observed phase state and return a plan or Petoi/hold request. `algorithm` is `astar` or `bfs`; task coordination always uses the FSM. |
| `POST /api/v2/transition` | Apply a simulation event such as observed push completion, cap correction, refill confirmation, timeout or operator resume to the FSM state. |
| `GET /api/v2/fields` | Return supported field IDs, display geometry, valid graph nodes/edges and ordered goal candidates. |
| `GET /api/v2/health` | Report whether the local Python service is ready. |

All endpoints use `schema_version: 2`. Errors return stable codes and human-readable messages. Bind the development service to localhost by default. CORS should allow the local web development origin only. The API is a software boundary, not the Pocketbot IR protocol or EEPROM plan format.

## Module responsibilities

### `path_planner/.../domain/field.py`

- Define exactly the supplied `A3_3X4` and `A3_3X5` templates.
- Store explicit valid nodes and edges; do not derive adjacency from a generic rectangular grid.
- Keep node IDs stable and provide the template-pixel to A3-millimetre transform.
- Expose goal candidates in the required last-row, left-to-right order.

### `path_planner/.../domain/state.py` and `validation.py`

- Represent one to three Pocketbots by robot ID, graph node and heading.
- Represent at most four active caps, completed goals and phase/run metadata.
- Track up to eight total caps separately from active field caps.
- Reject overlaps, invalid edges/nodes, invalid counts, stale field revision and inconsistent phase data with readable messages.
- Preserve off-line/outside cap observations as recovery inputs; never silently snap them onto a graph node.

### `path_planner/.../domain/transitions.py`

- Enumerate legal actions for a robot on the active field graph.
- Permit a cap push only forward along the robot heading and only when the destination is valid and clear.
- Enforce robot collision and safe-wait constraints.
- Return resulting state and push metadata so the coordinator can insert a recovery barrier after every push.

### `path_planner/.../algorithms/astar.py` and `bfs.py`

- Share a small search interface: input state, goals, transition provider and cancellation/limit options; return status, plan, predicted states, expanded count and diagnostics.
- BFS is the simple shortest-path reference for small cases.
- A* is an optimisation only after its heuristic is shown admissible for each field graph and supported robot count.
- Keep cost assumptions explicit; if motion types are not equal-cost, use a weighted shortest-path method such as Dijkstra rather than plain BFS.

### `path_planner/.../algorithms/task_fsm.py`

Proposed states:

```text
OBSERVE → VALIDATE → PLAN_PHASE → PREPARE_PLAN → EXECUTE
   ↑                                      ↓ after each cap push
   └── VERIFY_UPDATE ← PETOI_RECOVERY ← POST_PUSH_BARRIER
         ↑                                      ↓ clear
         └────────── REPLAN ←────── RESUME / continue
                       ↑
                 PETOI_REFILL
                       ↓
                    COMPLETE

Any unresolved timeout or unsafe state → HELD_FOR_OPERATOR
```

The FSM owns phase and safety transitions. It invokes a search backend for a Pocketbot movement plan and sends explicit recovery/refill requests to an external Petoi adapter. The app can simulate these events first; live robot and IR execution are separate integration work.

### `web/`

- Use a simple light palette, high contrast, clear labels and responsive sizing.
- Use Bootstrap CSS components and utilities where suitable; keep custom CSS small.
- Keep browser JavaScript focused on user interaction, API calls and rendering.
- Let the user choose one of the two supplied field patterns and configure robot count, robot poses, caps and phase goals.
- Let the user choose A* or BFS as the search backend and show FSM task flow as a separate mode/visualisation.
- Show validation, search status, explored-state count, route and each post-push barrier.
- Make it clear when a result is a simulation-only plan and when a recovery/refill/operator action is pending.

## Minimal UI flow

1. Choose `3×4 A3` or `3×5 A3`.
2. Place/configure one to three Pocketbots and up to four active caps.
3. Review automatically assigned last-row goals for the current phase; preserve completed goals.
4. Choose A* or BFS and run the current phase through the FSM coordinator.
5. Review route, pushes, barriers and predicted states.
6. Simulate an observation, Petoi recovery/refill, timeout or operator resume to inspect the FSM transitions.

## Design decisions to settle before coding

| Decision | Proposed default | Why it matters |
| --- | --- | --- |
| Search modes in UI | A* and BFS selectable; FSM always coordinates phases | Separates path finding from task flow. |
| Initial scope | Simulation and planning UI only | Avoids implying real EEPROM/IR support before firmware interfaces exist. |
| Rendering | Original A3 field pattern image | Preserves the actual user-provided field geometry; overlays need verified node-to-image calibration. |
| Frontend styling | Bootstrap CSS with small custom light-theme overrides | Familiar responsive layout and controls without a large custom style system. |
| Browser script | Plain JavaScript in `web/app.js` | Keeps the page simple and avoids maintaining planning logic in JS. |
| Backend framework | Choose a small Python HTTP framework during implementation | The algorithm package stays independent of server lifecycle. |

| Shared model | Explicit Python domain model serialized as versioned JSON | Both field templates are irregular; the API keeps frontend and planner in sync. |
## Remaining implementation stages

1. The two user-provided field pattern assets are displayed directly; graph fixtures still need to be mapped and verified against their actual topology.
2. Implement Python field/state validation and legal transitions.
3. Implement BFS as a transparent baseline, then A* and compare results on small states.
4. Implement the FSM and deterministic simulated recovery/refill/barrier events in Python.
5. Add the versioned local HTTP API and contract examples.
6. Build the Bootstrap-based light-theme page in `web/` as a client of that API.
7. Add planner export only after its schema is agreed; EEPROM and IR compilers remain separate firmware-facing modules.

## Current status

The initial app, Python API, search backends and task FSM are implemented. See the root README and `path_planner/README.md` for run instructions and limitations.
