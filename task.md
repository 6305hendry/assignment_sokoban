# Assignment 3 Task Plan

This checklist turns the agreed requirements and design into implementation and integration work. Both teams contribute to and review every component; checklist items do not assign permanent ownership.

## 1. Align Existing Code with the Agreed Scope

- [ ] Audit the existing planner, GVS, Petoi control, and Pocketbot firmware paths against [requirement.md](document/requirement.md) and [design.md](document/design.md).
- [ ] Record and remove outdated assumptions from code and run instructions, including the old 4 × 5 board, field corner markers, colour-specific cap detection, fixed two-robot setup, and any GVS-to-Pocketbot UDP/relay path that conflicts with the agreed interface.
- [ ] Agree the shared world-state fields, coordinate frame/units, robot identity mapping, and planner input/output format before connecting components.

## 2. A3 Field and Global Vision

- [ ] Build a field generator that outputs only the supplied 3 × 4 and 3 × 5 A3 patterns without changing their geometry.
- [ ] Support 100%/Actual Size printing and map template pixels to nominal A3 dimensions (297 × 420 mm).
- [ ] Detect the unmarked A3 sheet and field pattern automatically; provide manual calibration as a fallback and invalidate stale calibration after camera/field movement.
- [ ] Measure printed pattern clearance using the assembled Pocketbot footprint, marker overhang, and cap diameter; reject only patterns that fail clearance.
- [ ] Detect robot ArUco markers using `DICT_4X4_50`, 50 mm markers, Petoi ID 10, and Pocketbot IDs 20–22; estimate robot pose and heading.
- [ ] Implement colour-independent cap detection using shape/geometry; maintain virtual track IDs and re-associate ambiguous tracks.
- [ ] Detect caps that are off-line or outside the field and publish confidence, field position, and recovery status to the shared world state.
- [ ] Generate synthetic CV test images for both supported field patterns and collect real camera captures for validation.

## 3. Planner and Eight-Cap Task Flow

- [ ] Adapt the planner to both supported field patterns and the agreed line/grid topology.
- [ ] Accept one to three Pocketbots, current robot poses, current cap positions, and goal cells as planner inputs.
- [ ] Enforce forward-only cap pushes, Pocketbot on-line motion, robot collision avoidance, and safe waiting positions on black lines outside the Petoi recovery route.
- [ ] Support up to eight caps over the full task while limiting the number on the field to four at any time.
- [ ] Define the cap staging location, Petoi refill trigger, and how completed goals/caps are handled between phases.
- [ ] Replan from the observed state whenever Petoi corrects a displaced cap or adds caps to the field.
- [ ] Report task success only after every required goal placement across all phases is verified.
- [ ] Encode Pocketbot plans compactly and reject any plan that exceeds the usable EEPROM capacity before execution.

## 4. Pocketbot Firmware and Synchronization

- [ ] Confirm available EEPROM after firmware allocations and implement a verified plan-loading and execution path within the ATmega328P flash, SRAM, and EEPROM limits.
- [ ] Implement line-following/grid navigation and forward cap pushing with the agreed side-pusher configuration.
- [ ] Support one to three robots with distinct firmware robot IDs and matching vision marker IDs.
- [ ] Implement direct IR peer messages carrying run ID, step ID, robot ID, and completion state; fit every message within the receiver's configured buffer.
- [ ] Repeat broadcasts and deduplicate received messages; wait at synchronization barriers for all required peers.
- [ ] Add a recovery barrier after every cap push. Resume automatically after verified normal recovery and replanning; after timeout, stay held until operator verification and IR resume.
- [ ] Verify that plans avoid unnecessary blocking and that dependent multi-robot actions synchronize correctly.

## 5. Petoi Recovery and Cap Replenishment

- [ ] Implement camera-guided recovery for caps that are off their line, both inside and outside the field.
- [ ] Return recovered caps to a valid field line and report the outcome for vision verification.
- [ ] Implement Petoi transfer of staged caps onto the field without exceeding four active field caps.
- [ ] Coordinate Petoi recovery/refill routes with Pocketbot waiting positions and active routes.
- [ ] If the Petoi route is blocked, wait and retry within the recovery window; keep Pocketbots held after timeout until the operator verifies safety and sends IR resume.
- [ ] Validate grasp/release, cap return placement, and safe operation around Pocketbots on real hardware.

## 6. Integration, Verification, and Demo

- [ ] Confirm the Ostfalia camera setup and actual resolution, frame rate, focus, mounting height, and field coverage.
- [ ] Verify field detection, marker identity, cap detection, planner output, EEPROM plan execution, IR synchronization, Petoi recovery, and replanning as separate integration steps.
- [ ] Test one, two, and three Pocketbots; test both field patterns and representative cap counts up to four active and eight total.
- [ ] Exercise lost detections, off-line/outside caps, blocked Petoi route, IR message loss/repetition, EEPROM overflow, and recovery timeout; ensure unresolved states are reported and robots remain safely held.
- [ ] Run and record complete end-to-end demonstrations, including task completion, recovery, and failure cases.
- [ ] Prepare presentation material describing the system, agreed interfaces, test evidence, limitations, and each member's contributions.

## Open Design Inputs

- Petoi cap staging location, refill trigger, and goal lifecycle across phases (DC-13).
- Actual assembled robot/cap clearances and 50 mm marker visibility.
- EEPROM plan format/loading path and usable capacity.
- IR message size, broadcast interval, barrier timeout, and operator resume procedure.
- Final shared coordinate frame, units, and serialized vision/planner interface.
- Confirmed Ostfalia camera and demo setup.
