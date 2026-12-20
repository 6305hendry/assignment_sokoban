# System Design

## 1. Purpose and Scope

This design describes the system required by [requirement.md](requirement.md). The task uses bottle caps on one of two A3 playing field templates. One to three Pocketbots push caps toward planner-provided goals while following the field lines. The Petoi can move freely to reposition any cap that is off its line, whether inside or outside the field. The vision system observes the field and robots and provides state estimates for planning and recovery.

The design keeps Pocketbot execution independent of the Global Vision System (GVS) communication link: a Pocketbot plan is stored in EEPROM and Pocketbots synchronize directly with one another. The GVS is not used to send Pocketbot commands over UDP.

## 1.1 Pocketbot Platform Specification

The Pocketbot platform specification describes a 46 × 39 mm footprint and an ATmega328P with 32 KB flash, 2 KB SRAM, and 1 KB EEPROM. Its relevant onboard hardware includes two independently controlled motors, three downward-facing reflectance sensors, an IR transmitter/receiver, five individually addressable RGB LEDs, and a tactile button. It supports line following, printed-grid navigation, and IR communication between multiple Pocketbots. The 46 × 39 mm footprint is the nominal robot envelope for field-clearance checks; verify the assembled robot's actual swept footprint, including wheels and any mounted marker, before accepting a field pattern.

## 2. Design Principles

- Treat the cap task as a grid-based Sokoban problem with physical line following.
- Support exactly two A3 field templates: 3 × 4 and 3 × 5.
- Track caps by position and shape, not by colour.
- Give every Pocketbot a distinct ArUco marker ID so the vision system can identify it.
- Separate global task planning from low-level robot motion.
- Make robot state, plan progress, and recovery outcomes observable for evaluation.
- Keep all robot control and synchronization behaviours explicit and fail safely when a state is uncertain.

## 3. High-Level Architecture

```text
Overhead camera
      |
      v
GVS perception --> Field/grid model + robot/cap state --> Task coordinator
                              |                              |
                              |                              +--> Petoi recovery planner/controller
                              |                                      (free workspace motion)
                              |
                              +--> Sokoban planner --> Pocketbot plans in EEPROM
                                                            |
                                                   direct inter-Pocketbot sync
```

The GVS observes the arena and maintains the shared world model. The Pocketbot planner uses a discrete grid state to generate actions and routes. Those routes are converted into Pocketbot-specific plans and programmed into EEPROM before autonomous execution. Pocketbots exchange step-completion messages directly when a plan dependency requires synchronization. The Petoi recovery controller uses camera observations to find a displaced cap and return it to a valid field line.

## 4. Components

### 4.1 Global Vision System

**Inputs**

- Overhead camera frames.
- Configured A3 field boundary, grid row/column counts, and cell geometry.
- Unique ArUco markers mounted on the Petoi (ID 10) and Pocketbots (IDs 20–22), using `DICT_4X4_50`.
- Planner-provided cap count and goal cells.

**Responsibilities**

1. Detect the A3 sheet and grid lines without relying on fiducial markers on the field.
2. Detect bottle caps independently of cap colour and estimate each cap's field position.
3. Detect each robot from its unique ArUco marker and estimate position and heading.
4. Map detections into a common field coordinate frame and discrete cell/line representation.
5. Track changes over time and flag caps that are outside the field or displaced from a grid line.
6. Supply an updated state to the planner and Petoi recovery controller.
7. Render detections, robot IDs, cap positions, grid, goals, routes, and recovery status for operator observation.

**Output model (proposed)**

```text
WorldState {
  timestamp
  field: { rows, columns, boundary, cell_geometry, calibration_status }
  pocketbots: [{ id, pose, heading, estimated_cell_or_line, plan_step, confidence }]
  petoi: { pose, heading, confidence }
  caps: [{ id, position, cell_or_line, outside_field, confidence }]
  goals: [cell]
  task_status
}
```

The final coordinate units, message serialization, cap identity strategy, and confidence thresholds must be agreed before integration. This proposed structure is an internal design shape, not a committed network protocol.

### 4.2 Field and Grid Model

The field generator supports exactly two printed A3 patterns: [3 × 4](field-patterns/grid_map_3x4_A3.png) and [3 × 5](field-patterns/grid_map_3x5_A3.png). Preserve each template's black/white pattern geometry when printing; do not generate arbitrary row/column counts or normalize the pattern into a regular grid. Print on portrait A3 paper at 100%/Actual Size; do not use Fit to Page. Map template pixel coordinates to the physical A3 sheet dimensions (297 × 420 mm). The field has no fiducial markers. Vision automatically detects the A3 sheet boundary and template geometry. Provide manual calibration as a fallback when automatic detection is unreliable. Re-detect the field or require recalibration if the camera moves; do not continue using stale coordinates after a detected geometry change. Measure the Pocketbot footprint and cap diameter, then validate clearance on both patterns; reject only a pattern whose measured clearance is insufficient.

Use flat-mounted 50 mm ArUco `DICT_4X4_50` markers, oriented toward each robot's front: ID 10 for the Petoi and IDs 20–22 for Pocketbots.

Represent a cell as `(row, column)`, with row/column indexing and origin convention documented in configuration. Store metric coordinates as well so the Petoi can navigate continuously in the workspace. Derive the physical coordinate mapping from the selected template's pixel coordinates and nominal A3 dimensions; do not compute a generic grid from arbitrary row/column counts or infer dimensions from the old 1500 × 1000 mm arena setting.

The overall task supports up to eight caps, with at most four caps on the playing field at a time. The Petoi brings remaining caps onto the field as the task progresses. For each planning phase, the planner receives the current cap count and positions plus the same number of goal cells, selected from the last row left to right. When the Petoi adds caps, Vision updates the world state and the Pocketbot planner replans for the new phase. Caps are interchangeable for task completion; the overall task succeeds when all required goal placements have been completed. The cap staging location, refill trigger, and handling of already occupied goal cells between phases need to be defined and validated.

### 4.3 Cap Perception and Tracking

Use a shape/geometry-based detector as the initial cap detector, with field context to reject likely false positives. Do not use cap colour or attach physical markers. Validate and tune the detector on real camera captures as well as generated test images. Assign virtual track IDs and associate detections across frames using spatial continuity and occupancy constraints. When identity confidence is low after occlusion or crossing, re-associate tracks using current positions; the system does not need to preserve a cap's permanent identity. Task success is based on cap occupancy of goal cells. If a cap moves off its expected line, preserve its measured position as a continuous location and flag it for Petoi correction; replan after vision confirms the cap is back on a line.

### 4.4 Sokoban Planner

The planner receives:

- Grid dimensions and traversable line/cell topology.
- Current cap occupancy and cap count.
- Pocketbot count (1–3), poses, and capabilities.
- Goal cells in the last row, ordered left to right.
- Constraints for forward-only pushing, line following, and robot collision avoidance.

The planner computes cap-push actions and robot routes. A push action is valid only when the Pocketbot can approach the cap along its heading, push forward, and remain on the black line. The planner should avoid actions that push a cap off the field. When vision detects a cap displaced from its line, the task coordinator schedules Petoi correction; after vision verifies that the cap is back on a line, the planner recomputes the state and generates a revised plan.

Before deployment, compile/encode the plan compactly for the Pocketbot firmware and check its size against the platform's 1 KB EEPROM after existing firmware allocations. The reference firmware targets ATmega328P and its current EEPROM map includes a PRNG seed, line calibration values, and robot ID; the inspected examples do not demonstrate route-plan storage. Establish the usable capacity and implement/verify a plan-loading path. Reject the plan with a clear capacity error if it does not fit; do not begin an incomplete plan. The 32 KB flash and 2 KB SRAM also constrain firmware and runtime state, so include code and buffer usage in the firmware build review.

### 4.5 Pocketbot Control and Synchronization

Each Pocketbot executes its EEPROM plan locally. Pocketbots do not require a UDP connection to the GVS. Use direct IR broadcast for synchronization. A completion message includes run ID, step ID, robot ID, and `done` state. A Pocketbot at a synchronization barrier waits for completion from all required peers before continuing.

Repeat IR completion broadcasts until required peers have the completion or the barrier timeout expires. Keep each message within every receiving Pocketbot's configured IR buffer; the reference vision-client example configures 32 bytes. Deduplicate messages by run ID, step ID, and robot ID. If a robot fails to reach a step or a message is still missing at timeout, keep waiting Pocketbots safely stopped; do not advance an unsafe dependent action. Tune repeat interval and timeout with the IR hardware.

### 4.6 Petoi Recovery

When GVS detects a cap displaced from its grid line, whether still inside the field or outside its boundary, the recovery coordinator marks it for Petoi correction. The Petoi approaches the cap, picks it up or repositions it, and places it on a suitable playing-field line. The Petoi also brings staged caps onto the field when the current phase is ready for replenishment, without exceeding four caps on the field. Vision verifies the resulting field state, updates the state, and triggers replanning before the Pocketbot task resumes.

The cap return point should be chosen to avoid occupied cells, goals, and active Pocketbot routes. If the reserved Petoi route is blocked, wait for it to clear and retry within the recovery window. If it remains blocked until timeout, Pocketbots stay held and the operator decides when it is safe to resume. The Petoi's grasp/release method, operating area, and safe interaction with autonomous Pocketbots need to be validated on hardware.

### 4.7 Task Coordinator and Status

The task coordinator maintains states such as:

```text
INITIALIZE -> CALIBRATE -> OBSERVE -> PLAN -> PREPARE_POCKETBOT_PLAN
           -> EXECUTE -> VERIFY
                         | cap off line or outside field
                         v
                   PETOI_RECOVERY -> VERIFY -> REPLAN/RESUME
                         |
                         +-> SUCCESS (all required goal cells occupied)
```

Pocketbot plans shall include a recovery barrier after every cap push. At each barrier, Pocketbots pause at designated safe waiting positions on black lines and outside the Petoi recovery route while Vision checks whether the cap is on its line. If correction is needed, the Petoi uses a route reserved for recovery, repositions the cap, and returns it to a line; Vision then updates state and replanning occurs. During a normal recovery, Pocketbots may resume when the corrected state is verified and the route is clear. If the recovery window expires before the state is safe, Pocketbots remain held; an operator must verify the state and send an IR resume signal. This avoids a GVS-to-Pocketbot UDP dependency. Set the recovery window duration from measured Petoi recovery times.

## 5. Calibration and Configuration

Store field dimensions, grid count, physical margins, camera calibration, marker IDs, cap detection thresholds, robot dimensions, and goal assignment in configuration. Do not reuse the existing 1500 × 1000 mm arena dimensions or marker layout without adapting them to the A3 field.

The existing Ostfalia repository provides a camera baseline of 1920 × 1080, 30 fps, fixed focus, mounted 1.5–2.5 m above the field and pointing down. Confirm these values on the actual demo setup. Assign unique ArUco IDs to the Petoi and each active Pocketbot.

## 6. Safety and Failure Handling

- Pocketbots remain on black field lines and push caps only forward.
- Pocketbot plan execution waits at synchronization barriers until required peers report completion.
- A lost/uncertain robot or cap detection must not be treated as a verified state transition.
- A cap displaced from its line, inside or outside the field, triggers Petoi correction; Pocketbots must not continue a dependent action that could interfere with correction.
- No path, failed recovery, timeout, or unresolved robot state may be treated as success; report the condition and keep affected Pocketbots held until it is resolved.

## 7. Verification Plan

1. Generate A3 field test images using the planned image-generation function.
2. Verify field/template detection for the supplied 3×4 and 3×5 A3 patterns.
3. Verify robot detection and identity for one, two, and three Pocketbots plus the Petoi.
4. Verify cap detection across cap colours and field positions.
5. Verify forward-only line-constrained planning and one-goal-per-cap assignment.
6. Verify synchronization barriers with plans where one Pocketbot must wait for another.
7. Inject or stage a cap displacement and verify vision updates the state and the planner replans.
8. Verify Petoi cap recovery, return-to-line placement, and safe resumption with Pocketbots.
9. Measure full-task success, plan completion, recovery outcome, and failure cases.

## 8. Requirement Traceability

| Design area | Requirements |
|---|---|
| Petoi cap recovery | PTO-0001–0005 |
| Shared vision and outputs | GVS-0001–0006, GVS-0015, GVS-0020 |
| Pocketbot count, movement, pushing | PKB-0002–0006, PKB-0013 |
| EEPROM execution and synchronization | PKB-0007–0010, PKB-0012, GVS-0014 |
| A3 field, caps, goals, success, replanning | GVS-0007–0013 |
| Cross-team contribution | GVS-0003, PKB-0001, PKB-0011 |

## 9. Cross-Team Workflow

Both teams jointly design and review every component. Work may be split into short implementation tasks for each cycle, but there are no permanent component owners. At the end of each cycle, both teams review the interface and integration impact, update shared documentation, and record individual contributions for presentation material.

