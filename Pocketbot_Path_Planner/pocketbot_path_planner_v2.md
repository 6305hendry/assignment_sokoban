# Pocketbot Path Planner v2 — Review and Upgrade Plan

## Purpose

This document reviews the existing `Pocketbot_Path_Planner` implementation against the current [requirements](../document/requirement.md) and [system design](../document/design.md). It specifies the v2 planner architecture and the work needed to bring the planner into scope. It is a design and review document; the current implementation remains v1 until the work below is completed.

## Executive review

The folder contains a substantial, self-contained Sokoban planner and simulator. The JavaScript implementation and Python port model simultaneous Pocketbot actions, forward cap pushes, conservative collision checks, deadlock detection, and A* search. The Python version supports command-line planning, replaying a command sequence, and returning state after each step. The project also has an independent-search verification page and a browser UI check.

The planner is not compatible with the agreed system requirements yet. It models a regular 4 × 5 intersection grid and exactly one or two robots; it requires one goal for every currently modelled cap; its Petoi role is limited to lifting caps before Pocketbot execution and filling remaining goals after execution. It does not model either supplied A3 pattern topology, the four-cap field limit/eight-cap total, refill phases, a recovery barrier after every push, or direct IR and EEPROM execution. The browser interface and report preserve the same v1 assumptions.

### Existing implementation review

| Area | What exists in v1 | Review / limitation |
| --- | --- | --- |
| Core model | Nodes, headings, caps, robot poses, goal cells and state replay | Data model is tied to a regular 4 × 5 grid; it cannot represent the supplied 3 × 4 or 3 × 5 line pattern connectivity. |
| Multi-robot planning | Simultaneous action expansion; stay, forward, clockwise turn, counter-clockwise turn; conservative collision rules | Supports at most two Pocketbots. Three-robot joint action branching and all-robot collision constraints are absent. |
| Sokoban search | Reachability/feasibility A*, simultaneous A*, matching lower bounds, static/frozen deadlock checks | Useful reusable algorithms, but heuristics, cache keys, masks, and transition logic all assume up to 20 regular nodes and two robot states. |
| Goals | Configurable goal node list; equal cap and goal counts; all current caps must end on goals | Current requirement is up to four active caps per phase, with up to eight caps over the whole task. Completed placements and phase-level goal lifecycle need to persist. |
| Petoi actions | Pre-run cap lifts and end-of-run placement of lifted caps | Does not implement recovery of an off-line/outside cap, refill during the task, recovery-window coordination, or verification-driven replan. |
| Output protocol | Fixed three-digit token: Petoi + Pocketbot 1 + Pocketbot 2 | Not suitable for arbitrary one-to-three Pocketbots or direct Pocketbot peer IR. Petoi is encoded as if it were part of the Pocketbot sequence. |
| Execution model | Python can produce per-step tokens and predicted states; docs describe PC/beacon-mediated operation | Conflicts with EEPROM-resident plans and direct inter-Pocketbot IR synchronization; no versioned firmware plan format or barrier event contract. |
| Interfaces | Python function, CLI, JSON output, string replay | No agreed typed input/output schema for selected field pattern, continuous observed cap positions, confidence, recovery state, phase, and robot IDs. |
| UI and docs | Simulator, custom editor, demo scenes, algorithm report | UI, scene presets, map diagrams and report all describe v1 4 × 5/two-car/preliminary Petoi behaviour and must be updated or clearly labelled legacy. |
| Verification | `check.html` has 357 planner assertions and an independent reference search; `ui-check.js` has 33 UI checks | `verify.py` and `browser_preview.py` hard-code Windows browser locations. Current published claims do not establish conformance to the newer field and task requirements. |

## V2 scope and contracts

### Supported fields

Accept only the supplied A3 templates:

| Field ID | Pattern | Source template |
| --- | --- | --- |
| `A3_3X4` | 3 × 4 | [`grid_map_3x4_A3.png`](field-patterns/grid_map_3x4_A3.png) |
| `A3_3X5` | 3 × 5 | [`grid_map_3x5_A3.png`](field-patterns/grid_map_3x5_A3.png) |

Represent each template as an explicit graph of valid line positions and connections derived from its supplied geometry. Do not infer a regular rectangular adjacency matrix from row and column labels. Keep stable logical node IDs for the planner, plus a transform to A3 millimetre coordinates for vision and Petoi integration. Field printing and geometry must preserve the supplied template at 100% / Actual Size. Reject a field setup only when measured robot/cap clearance is insufficient.

### Planning request

The planner should receive an observed, phase-aware state rather than just a list of integer nodes:

```json
{
  "schema_version": 2,
  "run_id": "opaque-run-id",
  "field_id": "A3_3X4",
  "field_revision": 1,
  "robots": [
    {"id": 20, "node": "n07", "heading": "E", "confidence": 0.98}
  ],
  "active_caps": [
    {"track_id": "cap-a", "node": "n10", "confidence": 0.94}
  ],
  "completed_goals": ["n08"],
  "remaining_caps": 3,
  "phase_id": 2,
  "recovery_state": "clear"
}
```

Requirements for the contract:

- One to three Pocketbots with unique IDs from the configured set 20–22.
- At most four active caps on the field; at most eight caps in the whole run.
- One goal per cap assigned to the current phase; goals come from last-row cells, left to right, while completed goal occupancy is preserved across phases.
- Cap track IDs are virtual. Identity can be re-associated; goal occupancy and observed position are authoritative.
- Reject low-confidence, off-line, out-of-field, overlapping, stale-field-revision, and inconsistent phase inputs with structured diagnostics. Off-line/out-of-field caps route to Petoi recovery rather than being snapped to a valid node.

### Planning response

Return a structured plan, not a fixed-width string containing Petoi actions:

```json
{
  "schema_version": 2,
  "run_id": "opaque-run-id",
  "field_id": "A3_3X4",
  "phase_id": 2,
  "status": "planned",
  "optimal": true,
  "robot_plans": [
    {"robot_id": 20, "start_node": "n07", "start_heading": "E", "actions": ["forward"]}
  ],
  "barriers": [
    {"after_action": 1, "required_robot_ids": [20], "kind": "post_push_recovery"}
  ],
  "expected_states": [],
  "petoi_request": null,
  "diagnostics": []
}
```

The serialisation above is illustrative. Final field names and wire format must be agreed with the GVS and firmware code before being treated as an integration protocol. Plan compilation must separately produce a compact, versioned EEPROM representation and verify capacity before loading. Pocketbots exchange direct IR messages containing run ID, step ID, robot ID and completion state; retries must be deduplicated. Timeout leaves robots held until operator IR resume.

## V2 planning and execution model

Model the complete assignment as a task coordinator around a reusable per-phase Pocketbot solver:

1. Validate field identity/revision, graph topology, observed robot poses, cap positions, phase counters, and goal occupancy.
2. If an active cap is off a line or outside the field, return a Petoi recovery request and a hold/barrier state. Do not coerce that cap to a graph node.
3. If the phase needs caps and fewer than four are active, request Petoi refill up to the four-cap limit, then wait for vision verification.
4. Derive phase goals from the selected template's last-row nodes, ordered left to right, excluding goals already completed under the agreed lifecycle.
5. Run the Pocketbot solver on the currently active caps. Enforce line graph movement, forward-only cap pushes, safe waiting cells, collision avoidance, and one-to-three robot count.
6. Insert a recovery barrier after every successful cap push. At the barrier, hold the required Pocketbots while vision checks alignment. On an off-line cap, request Petoi correction, wait for verified updated state, and replan. On a clear state, resume automatically. On timeout, stay held until operator IR resume.
7. Compile and size-check each robot's plan for EEPROM. Reject before starting if the plan cannot fit or any robot plan/IR dependency is inconsistent.
8. Execute local EEPROM plans with peer IR synchronization only for dependent steps. Report completion from observed goal occupancy, not from the planned final step alone.
9. Persist completed goals and task progress. Request another refill/phase until all required goal placements among up to eight caps are verified.

The Petoi action is a task-coordinator request/state transition, not a Pocketbot movement digit. Any Petoi-specific continuous path planning and manipulation stays in the Ostfalia control adapter.

## Work required

| Priority | Component | Work to add/change | Acceptance evidence |
| --- | --- | --- | --- |
| P0 | Field graph/model | Replace `W=4, H=5`, `neighbor()` and node arithmetic with template-specific graph data for both A3 patterns, stable IDs, and pixel/mm mapping. | Every valid line node and edge matches both template images; invalid connections are rejected. |
| P0 | Robot state and actions | Generalize state validation, keys, action expansion, costs, heuristics and result serialization to one, two or three uniquely identified Pocketbots. | No phantom robots/actions; collision tests cover simultaneous turns/moves/pushes for all supported counts. |
| P0 | Cap and goal phases | Separate active caps from total-run inventory and completed goals. Enforce max four active/eight total; add phase/refill/replan state transitions. | Simulations complete 1–8 caps without exceeding four active, preserving prior completed goals. |
| P0 | Petoi recovery contract | Remove initial-lift/final-place as the only Petoi model. Add off-line/outside recovery request, recovery result verification, refill request, and replan transitions. | Traces show push → barrier → correction/refill → vision update → replan and held timeout behaviour. |
| P0 | Post-push barrier planning | Mark every push as requiring recovery verification, include safe waiting location and dependent robot IDs, and prevent unsafe next actions. | Every push has a barrier; timeout cannot advance any affected Pocketbot. |
| P0 | Firmware plan compiler | Add versioned per-robot compact plan encoding, usable EEPROM capacity accounting, load validation and pre-run rejection. | Encoded size is measured; malformed/oversize plans are rejected before motion; decoded plan equals planner actions. |
| P0 | Direct IR synchronization | Define and implement run/step/robot/done messages, repeat, deduplication, barriers, timeout hold and operator resume. | Lost/duplicate messages do not cause a dependent robot to advance; message fits configured receiver buffer. |
| P1 | Vision/planner schema | Define stable request/result schemas with IDs, confidence, continuous off-line coordinates, field revision, phase and recovery status. | Contract examples and validation errors are shared by planner and GVS. |
| P1 | Deadlocks and heuristics | Re-derive reachability and deadlock checks over each template graph and validate admissibility for up to three robots. | Independent exhaustive search agrees on small states for both graphs and all robot counts. |
| P1 | Simulator/editor | Replace the 4×5 board and two-robot cap with selectable A3 templates and one-to-three robot controls; show phase/refill/barrier states. | UI can build and replay representative valid and invalid phase states for both templates. |
| P1 | CLI and replay | Accept schema-backed JSON inputs, output JSON plans, replay per-robot actions, and keep legacy commands behind an explicit v1 mode. | Round-trip plan/replay agrees on every predicted state; invalid schema fails clearly. |
| P1 | Verification portability | Make browser discovery configurable or move planner checks to a platform-neutral automated test runner; refresh Python/JS parity checks. | Checks run on macOS, Linux and Windows without hard-coded Windows paths. |
| P2 | Documentation/report | Update README, map convention, examples, algorithm report, UI text and published optimality claims. Label old results as v1-only until v2 evidence exists. | No v1 assumptions are presented as v2 capabilities; results reproduce on v2 fixtures. |
| P2 | Source of truth | Decide whether Python or JavaScript is canonical; generate or parity-check the other implementation from the same model fixtures. | CI/check script detects divergence and validates shared fixtures. |

## File-by-file review map

| File(s) | Review result | V2 action |
| --- | --- | --- |
| `planner.js` | Core logic is self-contained but hard-codes regular-grid dimensions, two robots and Petoi lift/place phases. | Refactor graph/state/action/task layers; keep A* as a candidate algorithm after proving the new heuristic. |
| `python/pocketbot_planner.py` | CLI/API mirror the v1 model; validates equal active-cap/goal count and one-to-two robots. | Use as canonical v2 API or maintain strict JS parity; add structured phase state and schema validation. |
| `pocketbot-pushing.template.html`, built HTML variants | Editor, board drawing and program display follow v1 4×5/two-robot protocol. | Update after the new graph and result contract stabilise; regenerate derived HTML via build scripts. |
| `check.html`, `verify.py`, `ui-check.js`, `browser_preview.py` | Strong v1 checks but browser automation is Windows-path-specific and cases do not assert new requirements. | Add graph, phase, robot-count, barrier, replay and schema cases; make runner portable. |
| `report/algorithm_report.html`, PDF, README files | Describe 4×5, two Pocketbots, PC/IR-beacon step dispatch and start/end Petoi operation. | Rewrite scope/results after implementation; regenerate PDF from the updated report source. |
| `Assignment_3_Task_Description.md` | Contains task-source wording, not the clarified project requirement baseline. | Keep as source/reference only; use `document/requirement.md` and `document/design.md` for v2 decisions. |

## Suggested implementation sequence

1. Freeze graph data and shared request/result schema for both supplied field templates.
2. Implement graph-based single-robot transitions and exhaustive fixture checks; then extend to two and three robots.
3. Add phase state, goal persistence, active/total cap limits, and Petoi request/verification transitions.
4. Add post-push barriers and safe hold/replan semantics.
5. Add EEPROM plan compiler and direct IR protocol; verify buffer and memory limits on target firmware.
6. Update simulator, CLI, vision adapter, documentation and reports against the same fixtures.
7. Run software checks and physical tests separately; report software optimality only for the model and cases actually verified.

## Review conclusion

V1 is a useful research/simulation baseline for simultaneous Sokoban planning. Its search and deadlock ideas may be reused, but the map model, robot-count encoding, Petoi task lifecycle, execution protocol, UI and verification claims need a v2 pass before it can serve as the requirement-conformant planner. The highest-risk dependencies are exact A3 graph extraction, goal persistence between refill phases, EEPROM capacity/encoding, and the post-push Petoi/IR barrier contract.

This review was static. No planner checks or hardware runs were executed in this review.
