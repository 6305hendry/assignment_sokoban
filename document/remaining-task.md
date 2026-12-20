# Remaining Tasks

This list tracks the repository against [requirement.md](requirement.md) and [design.md](design.md). The repository contains both legacy integrated code and the newer `pocketbot_path_planner_v2` prototype. Findings about the legacy paths remain open even where v2 has a simulated counterpart. Items are not assigned as permanent component ownership; both teams should review and contribute to every component.

## Code Review Summary

| Priority | Finding | Evidence | Required outcome |
|---|---|---|---|
| P0 | The integrated vision/planner still assumes a fixed 4 × 5, 1500 × 1000 mm field and exactly two Pocketbots. | [sokoban/config.yaml](sokoban/config.yaml:1), [sokoban/vision.py](sokoban/vision.py:71), [sokoban/pocketbot_planner.py](sokoban/pocketbot_planner.py:41) | Support only the agreed 3 × 4 and 3 × 5 A3 patterns and one to three Pocketbots, with matching coordinates and goals. |
| P0 | Field calibration still requires four corner ArUco markers, and cap detection still uses HSV colour thresholds and snaps caps to regular grid nodes. | [sokoban/vision.py](sokoban/vision.py:122), [sokoban/cylinder_detector.py](sokoban/cylinder_detector.py:177), [sokoban/cylinder_detector.py](sokoban/cylinder_detector.py:235) | Detect the unmarked A3 field and caps by shape/geometry; retain off-line and outside-field cap positions for recovery. |
| P0 | The planner does not implement the agreed staged eight-cap flow. It plans an initial Petoi lift, Pocketbot phase, and final placements; it requires equal cap/goal counts and allows at most two robots. | [sokoban/pocketbot_planner.py](sokoban/pocketbot_planner.py:114), [sokoban/pocketbot_planner.py](sokoban/pocketbot_planner.py:645), [sokoban/pocketbot_planner.py](sokoban/pocketbot_planner.py:699) | Support up to eight caps total, four active on-field, Petoi replenishment, and replanning across phases. |
| P0 | Live Pocketbot control sends each action from the PC through a serial IR-forwarder. Firmware consumes compound movement commands; it does not execute EEPROM-resident route plans or synchronize peer completion at barriers. | [sokoban/executor.py](sokoban/executor.py:15), [sokoban/executor.py](sokoban/executor.py:326), [pocketbot files/firmware/src/programs/sokoban1.c](pocketbot%20files/firmware/src/programs/sokoban1.c:120) | Implement the required EEPROM plan loader/executor and direct peer IR run/step/robot/done protocol, including barrier, timeout hold, and operator resume. |
| P0 | The Petoi adapter currently picks up and places caps at planner nodes; there is no staged cap replenishment or recovery workflow integrated with the Pocketbot barrier. | [sokoban/executor.py](sokoban/executor.py:216), [sokoban/executor.py](sokoban/executor.py:374) | Implement off-line/outside cap correction and staged cap delivery, then update vision state and replan before resuming. |
| P0 | The standalone Ostfalia GVS task is still a cylinder-stacking state machine, and its optional UDP link is enabled by default. It is a reference implementation, not the agreed cap-recovery task/interface. | [ostfalia_sokoban_global_vison/sokoban/task.py](ostfalia_sokoban_global_vison/sokoban/task.py:1), [ostfalia_sokoban_global_vison/sokoban/link.py](ostfalia_sokoban_global_vison/sokoban/link.py:1), [ostfalia_sokoban_global_vison/config.yaml](ostfalia_sokoban_global_vison/config.yaml:128) | Replace/adapt the task states for cap correction/refill and keep the agreed integrated interface free of GVS-to-Pocketbot UDP control. |
| P1 | The firmware serial forwarder writes into a fixed 128-byte buffer without checking `numPayloadBytes`, so an oversized framed serial payload can write past the buffer. | [pocketbot files/firmware/src/programs/irforwarding.c](pocketbot%20files/firmware/src/programs/irforwarding.c:97) | Bound payload length, reject malformed/oversized frames, and stop safely on invalid commands. |
| P1 | Pocketbot firmware turn handling stops on a timeout even if the center sensor did not find the next line; the caller cannot distinguish a completed turn from a failed turn. | [pocketbot files/firmware/src/programs/sokoban1.c](pocketbot%20files/firmware/src/programs/sokoban1.c:232) | Return/report motion completion or failure and prevent the planner from treating a timed-out turn as a valid pose transition. |
| P1 | The existing `sokoban1.c` function is compiled but not reachable from the firmware program-selection loop. | [pocketbot files/firmware/src/core/main.c](pocketbot%20files/firmware/src/core/main.c:157) | Add the agreed application to the selectable/boot path or document a deliberate dedicated firmware entry point. |
| P2 | The repo contains duplicate GVS source and planner copies, plus two firmware trees; edits can silently diverge. The planner copies currently match, while the two `sokoban1.c` copies differ. | `sokoban/gvs/sokoban/`, `ostfalia_sokoban_global_vison/sokoban/`, `sokoban/pocketbot_planner.py`, `Pocketbot_Path_Planner/python/pocketbot_planner.py`, and both `pocketbot files/firmware/` trees | Choose one source of truth or add a repeatable sync/build step and clearly identify which firmware tree is flashed. |

## Planner v2 Implementation Checkpoint — 2026-12-20

This checkpoint was added after the latest review of `pocketbot_path_planner_v2`. “Implemented” below means present in the v2 software prototype; it does not mean verified on the physical field or robot.

### Implemented in v2

| Area | Current implementation | Evidence |
|---|---|---|
| Field selection | UI and Python service expose the 3 × 4 and 3 × 5 field variants, with node labels and graph rendering. | `pocketbot_path_planner_v2/path_planner/src/pocketbot_planner/domain/field.py`, `web/app.js` |
| Pocketbot setup | Planner accepts one to three Pocketbots and displays configured IDs, headings, and QR tags. | `web/index.html`, `web/app.js` |
| Cap constraints | API validates up to four active caps and up to eight active plus waiting caps; goal count must match active caps. | `domain/validation.py` |
| Pocketbot movement | Search offers A* (`h = 0`) and BFS over forward, left, and right actions; no reverse action is generated. | `algorithms/search.py`, `domain/transitions.py` |
| Petoi simulation | Expanded outer grid, editable `pNN` start node, simulated cap refill and pickup/place recovery are represented in the UI. Recovery tests candidate cap placements and replans Pocketbot from a feasible candidate. | `web/app.js` |
| Playback controls | Play/Pause, Step Back, Step Forward, and Reset control the combined playback simulation. Petoi actions appear in the same sequence, in red. Playback completion keeps the final positions visible. | `web/app.js`, `web/styles.css` |
| Recent recovery fix | Petoi candidate placement no longer excludes goal nodes; a cap may be carried onto an unoccupied goal when that enables a valid Pocketbot plan. | `web/app.js` recovery candidate filter |

### Still open for v2 and integration

| Priority | Remaining task | Team grouping | Completion evidence |
|---|---|---|---|
| P0 | Verify the generated graph against the exact line connectivity and dimensions of both supplied PNG patterns. The current topology is a first-pass orthogonal graph. | Joint: Ostfalia + NTNU | Graph nodes and edges map to measured printed patterns at 100% scale. |
| P0 | Extend Petoi recovery when no single-cap relocation yields a plan; search coordinated placements of multiple caps or provide a clear actionable failure state. | Joint: Ostfalia + NTNU | A multi-cap blocked case recovers when a feasible sequence exists, or reports why no sequence is possible. |
| P0 | Model cap staging, persistent completed goals, and phase inventory across all eight caps. Current refill UI adds a cap and another goal, but does not yet preserve a full task lifecycle with placed caps as obstacles. | Joint: Ostfalia + NTNU | End-to-end simulated phases preserve all cap and goal state from start through completion. |
| P0 | Replace simulated Petoi and Pocketbot motion with camera-verified state, real Petoi control, EEPROM plan loading, and direct IR coordination. | Ostfalia (vision/Petoi) + NTNU (Pocketbot/IR), jointly integrated | Hardware demo verifies pickup/place, pushes, barriers, timeout hold, and safe resume. |
| P1 | Add repeatable software checks for field variants, invalid input, push legality, recovery candidate selection, refill limits, and playback stepping/backtracking. | Joint: Ostfalia + NTNU | Automated checks pass for documented representative cases. |
| P1 | Define Reset semantics for a complete task run, including whether cap, goal, refill, and robot state return to the phase-start snapshot or user-entered setup. | Joint: Ostfalia + NTNU | Design decision documented and reflected in the UI. |
| P1 | Validate field clearance, marker placement/visibility, camera calibration, cap geometry detection, and Petoi reach on the real A3 setup. | Ostfalia, with NTNU field/robot review | Measurements and real-camera evidence recorded for both patterns. |

The older workstream tables below continue to describe outstanding work in the legacy repository paths and hardware integration. The v2 checkpoint above records prototype progress without closing those legacy or hardware tasks.

## Ostfalia Workstream — Vision and Petoi

| Priority | Remaining task | Code area / dependency | Completion evidence |
|---|---|---|---|
| P0 | Replace corner-marker calibration and old arena geometry with markerless detection/calibration for both A3 templates; support manual calibration fallback. | `sokoban/vision.py`, `sokoban/cylinder_detector.py`, `sokoban/config.yaml`; coordinate contract with NTNU | Both templates calibrate at actual size; field boundary/grid mapping is stable and reports calibration validity. |
| P0 | Add the actual A3 pattern generator; current code only calibrates/detects a regular line grid and has no generator for the two supplied templates. | `document/field-patterns/`, `sokoban/cylinder_detector.py`, `sokoban/vision.py` | Generator outputs exactly the supplied 3 × 4 and 3 × 5 templates at print scale and produces reproducible CV test images. |
| P0 | Replace colour-dependent cap detection with shape/geometry detection; preserve continuous positions for caps away from lines or outside the field; add virtual track association/re-association. | `sokoban/cylinder_detector.py`, `sokoban/vision.py` | Real and generated captures work across cap colours; uncertain association and off-line/outside states are exposed to the task coordinator. |
| P0 | Change vision robot configuration from exactly two Pocketbots to one through three, using IDs 20–22 and Petoi ID 10; estimate pose/heading for all active robots. | `sokoban/vision.py`, `sokoban/config.yaml`; shared world-state contract | One-, two-, and three-Pocketbot observations map to the correct identities and poses. |
| P0 | Implement Petoi recovery for any cap off its line, inside or outside the field, and verify return-to-line placement from vision. | `sokoban/executor.py`, Petoi control integration | Recovery state is reported; planner receives the verified updated cap position before Pocketbots resume. |
| P0 | Replace the inherited cylinder-to-target task flow in the standalone GVS baseline with the agreed cap recovery/refill state machine; remove or disable the obsolete UDP Pocketbot-control interface in the integrated path. | `ostfalia_sokoban_global_vison/sokoban/task.py`, `link.py`, `config.yaml` | GVS states and outputs represent cap off-line recovery, phased replenishment, verification, and replan; no GVS-to-Pocketbot UDP command path is used. |
| P0 | Implement staged cap delivery by Petoi, maintaining at most four caps on the field and supporting up to eight total. | `sokoban/executor.py`, phase/refill contract with NTNU | Refill is triggered only when safe; vision confirms additions and the planner receives a new state. |
| P1 | Confirm camera settings and measure marker heights, Pocketbot swept footprint, cap size, Petoi reach, and A3 pattern clearance. | `sokoban/gvs/config.yaml`, `sokoban/config.yaml`, lab/demo setup | Recorded calibration/config values and a clearance decision for both templates. |
| P1 | Add end-to-end vision evidence for robot IDs, cap detection, goal occupancy, off-line detection, and recovery outcomes. | `sokoban/tests/`, generated-image function and actual camera | Reproducible test captures and demo logs for required cases. |

## NTNU Workstream — Planner and Pocketbot

| Priority | Remaining task | Code area / dependency | Completion evidence |
|---|---|---|---|
| P0 | Replace fixed 4 × 5 topology with the two supplied A3 field patterns and their actual line connectivity; derive last-row goals from the selected pattern. | `sokoban/pocketbot_planner.py`, `sokoban/config.yaml`; field mapping from Ostfalia | Planner accepts both patterns and rejects invalid nodes, pushes, or goals consistently. |
| P0 | Generalize planner and executor for one to three Pocketbots; remove fixed two-robot command/state assumptions. | `sokoban/pocketbot_planner.py`, `sokoban/executor.py`, `sokoban/vision.py` | Planner and interface handle each supported robot count without phantom robot state/actions. |
| P0 | Implement phased planning: at most four active caps, up to eight total, goals for each phase, Petoi refill, and replan from updated vision state. | `sokoban/pocketbot_planner.py`, `sokoban/solver.py`, `sokoban/executor.py`; agree goal lifecycle with Ostfalia | End-to-end simulation completes all phases and verifies every required goal placement. |
| P0 | Add compact EEPROM plan encoding, capacity checks against the 1 KB device after existing allocations, and a verified firmware loading/execution path. | `pocketbot files/firmware/src/programs/sokoban1.c`, `store.h`, `main.c`, Python executor | Oversized plans are rejected before movement; supported plans execute fully without a PC sending each action. |
| P1 | Add command validation and payload bounds to the serial/IR forwarding code that remains in use; report line-follow/turn/push completion versus failure. | `pocketbot files/firmware/src/programs/irforwarding.c`, `sokoban1.c` | Malformed/oversized commands cannot corrupt memory or be reported as completed movement. |
| P1 | Wire the Sokoban application into a documented firmware entry/program-selection path and consolidate duplicate firmware copies. | `pocketbot files/firmware/src/core/main.c`, project file, `sokoban/pocketbot files/firmware/` | The flashed build starts the intended Sokoban program and has a single maintained source. |
| P1 | Validate line-following, forward-only cap pushing, side-pusher geometry, turn accuracy, retreat, and safe waiting positions on the real robot. | Firmware, field templates; field dimensions from Ostfalia | Recorded low-speed hardware runs for both patterns and relevant push/turn cases. |

## Joint Integration Tasks

| Priority | Remaining task | Completion evidence |
|---|---|---|
| P0 | Agree one shared coordinate frame, units, IDs, world-state serialization, planner input/output, and phase/recovery state transitions. | Versioned interface description used by both code paths. |
| P0 | Define cap staging location, refill trigger, and how occupied goals/caps persist between phases. | Updated design and executable phase examples for 1–8 total caps. |
| P0 | Integrate barriers after every Pocketbot push with Petoi recovery/refill; automatically resume only after verified normal recovery, and require operator IR resume after timeout. | Simulated and hardware traces show the full state sequence and safe hold behavior. |
| P1 | Exercise camera loss, uncertain cap tracks, blocked Petoi routes, IR loss/repeats, plan overflow, and failed motion; ensure no failure state is treated as success. | Recorded failure-injection results and safe-stop evidence. |
| P1 | Run a complete demo on the Ostfalia setup and prepare shared presentation evidence/contribution records. | Reproducible demo procedure, logs/video, and contribution summary. |

## Review Scope

The legacy repository review remains static. For the v2 checkpoint, JavaScript syntax and whitespace checks passed, and representative planner service states were exercised manually. No automated test suite or physical hardware run was performed; listed prototype features are not hardware-verified.
