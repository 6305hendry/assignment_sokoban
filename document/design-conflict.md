# Design Conflict Review

This document checks [design.md](design.md) against [requirement.md](requirement.md). It records conflicts and unresolved design decisions; it does not change the requirements.

## Conflicts and Gaps

| ID | Design area | Requirement | Design issue | Resolution needed |
|---|---|---|---|---|
| DC-01 | Pocketbot pause during Petoi recovery | GVS-0010/0011 and PTO-0002/0003 require detecting a cap outside the field and having Petoi return it to a line. PKB-0007/GVS-0014 disallow a GVS↔Pocketbot UDP link. | User decision: schedule recovery windows in the plan; Pocketbots pause on schedule while Petoi recovers. | Resolved at design level by scheduled recovery windows. Unexpected off-field caps between windows and recovery overruns still need a safe policy. | Reserve recovery windows at safe Pocketbot positions. Set a maximum recovery duration and define whether Pocketbots hold or abort if the Petoi does not finish in time. |
| DC-02 | Petoi coordination and collision avoidance | PTO-0002/0003/0005 require free-space Petoi recovery; PKB-0003 requires Pocketbots to stay on lines. | User decision: in recovery windows, Pocketbots stop at safe waiting positions and Petoi uses a reserved recovery route. | Resolved at design level with planned waiting positions and a reserved route. A blocked route or unexpected robot position still needs a fallback. | Add safe waiting positions and reserved Petoi route to each plan. Define what happens if the route is blocked or a robot is not at its expected position. |
| DC-03 | A3 field patterns and geometry | GVS-0007 supports the supplied A3 field patterns. | User decision: support exactly the supplied 3×4 and 3×5 patterns; remove minimum/maximum grid-size options. | Resolved at design level. Physical mapping and print-scale/clearance checks remain for these two patterns only. | Use the supplied images as fixed pattern templates, preserve their geometry, and validate physical scale for each. |
| DC-04 | Unique ArUco IDs | GVS-0006/GVS-0020 require ArUco markers on robots; PKB-0002 allows one to three Pocketbots and there is one Petoi. | User decision: `DICT_4X4_50`; Petoi ID 10; Pocketbot IDs 20–22. Marker size, mounting placement, and heading convention remain unspecified. | ID scheme and dictionary resolved. Physical marker dimensions and orientation still need hardware confirmation. | Keep the agreed IDs/dictionary; measure/confirm marker size, mounting location, and forward-heading direction for each robot. |
| DC-05 | Cap association | GVS-0008 permits up to eight caps; GVS-0009 assigns one goal per cap. | User decision: use virtual track IDs without markers on caps; re-associate when confidence is low; success is based on positions relative to goals. | Resolved at design level. Track identity may change after occlusion; goal completion remains occupancy-based. | Use virtual tracks for motion continuity only. Re-associate ambiguous detections and evaluate success by whether each goal cell is occupied by a cap. |
| DC-06 | Plan loading and memory | PKB-0007 requires plans stored in Pocketbot EEPROM. | User decision: encode compactly, check size before loading, and reject a plan that exceeds EEPROM capacity. | Resolved at design level. Actual capacity and representation still need firmware validation. | Implement compact encoding and a preflight capacity check; report a clear error and do not execute a partial plan when capacity is exceeded. |
| DC-07 | Inter-Pocketbot synchronization | PKB-0008/0009/0012 require peer communication and step synchronization. | User decision: use IR broadcast containing run ID, step ID, robot ID, and `done`; dependent steps wait for required peer completions. | Core protocol resolved. Timeout duration, retries, duplicate/out-of-order handling, and deadlock recovery still need implementation validation. | Implement the selected message fields and barrier. On timeout, stop safely and do not advance; determine timeout/retry values through IR hardware tests. |
| DC-08 | Cap detection | GVS-0008/GVS-0020 require colour-independent cap detection. | User decision: use a shape/geometry-based detector as baseline and validate/tune it on real images. | Baseline method resolved. Lighting assumptions, size tolerance, overlap handling, and confidence thresholds remain to be validated. | Start with a shape/geometry detector and test it on both generated images and real camera captures; set thresholds from results. |
| DC-09 | Replanning on off-line cap | GVS-0012 requires detecting an off-line cap and replanning; PTO-0002/0003 require Petoi cap correction/recovery. | User decision: Petoi corrects a cap that is off its line, whether inside or outside the field; after correction, vision updates state and planner replans. | Resolved at behaviour level. The geometric threshold for “off line” and exact line re-entry placement remain to be calibrated. | Trigger Petoi correction for an off-line cap; replan after vision verifies the cap is back on a line. |
| DC-10 | Field localization without field markers | GVS-0006 says the field has no fiducial markers, while the existing repo calibration uses corner ArUco markers. | User decision: automatically detect A3 boundary/grid lines and provide manual calibration as fallback. | Resolved at design level. Camera-movement invalidation is included; detector thresholds need validation on the actual camera. | Detect the unmarked sheet/grid automatically, use manual calibration when needed, and invalidate calibration if field geometry changes. |
| DC-11 | Test images vs real-world validation | GVS-0013 requires an image-generation function. | User decision DC-08: validate and tune the shape/geometry detector with both generated images and real camera captures. | Resolved by DC-08. Generated images remain useful for repeatable tests but are not the only validation data. | Keep both synthetic and real capture cases in the verification set. |
| DC-12 | Team ownership | GVS-0003/PKB-0001/0011 state both teams are equally responsible for every component. | User decision: both teams jointly design and review every component; split work into cycles without permanent owners. | Resolved by user decision. Individual contribution recording remains required by the existing requirement. | Use short work cycles, joint component reviews, and shared documentation updates; record individual contributions for presentation material. |

## Ready-to-Implement Design Decisions

- Field: exactly two A3 templates, 3×4 and 3×5. Detect the sheet/template automatically with manual calibration fallback.
- Agents: one Petoi and a configurable one to three Pocketbots.
- Robot markers: ArUco `DICT_4X4_50`, Petoi ID 10, Pocketbots IDs 20–22.
- Object: bottle caps, detected without relying on colour; up to eight active caps.
- Cap tracking: virtual IDs only, no physical cap markers; re-associate ambiguous tracks and use goal occupancy for success.
- Cap detection: shape/geometry-based baseline, validated on generated and real images without colour dependence.
- Cap recovery: Petoi corrects any cap off its line; planner replans after vision confirms the cap is back on line.
- Pocketbots: remain on black lines, push caps forward only, use direct peer communication for required synchronization, and execute EEPROM plans.
- Synchronization: direct IR broadcast with run ID, step ID, robot ID, and completion state; wait for required peers at barriers.
- Petoi: move freely to reposition any cap off its line, whether inside or outside the field; verify line placement before planner replanning.
- Vision-to-Pocketbot UDP: not used for this task.
- Petoi recovery coordination: scheduled recovery windows; Pocketbots pause at safe planned positions while Petoi returns a cap to a line.
- Recovery collision avoidance: Pocketbots wait at safe positions outside a reserved Petoi recovery route.
- Goals: supplied to the planner, one per cap, selected from the last row left to right.
- Team workflow: both teams jointly design/review all components; split tasks by cycle without permanent owners.

## Open Decisions Blocking a Complete Design

1. Define how to handle a cap that goes off-line between scheduled recovery windows, a blocked recovery route, or a recovery overrun.
2. Measure robot/cap dimensions and validate physical scale/clearance for the 3×4 and 3×5 templates.
3. Confirm marker print size, mounting, and heading orientation for Petoi and up to three Pocketbots.
4. Set IR barrier timeout/retry values and define duplicate/out-of-order message handling.
5. Tune cap detection/tracking confidence and calibrate the tolerance for a cap to count as on its line.

