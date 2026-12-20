# Requirement Conflict Review

This review checks the current requirements for internal contradictions and consistency with [design.md](design.md). Historical differences with the original assignment and Discord were reviewed earlier; this file now tracks the current requirement/design review.

## Resolved Inconsistencies

| ID | Conflict found | Resolution recorded |
|---|---|---|
| RC-01 | Petoi recovery was described in some rows as applying only to caps outside the field, while other rows require correction of caps that are off-line inside the field too. | PTO-0002–0005 and GVS-0010–0012 now state that Petoi corrects any cap off its line, inside or outside the field. |
| RC-02 | GVS-0012 and an earlier planner description implied immediate replanning from an off-line cap, while the agreed behaviour is Petoi correction first. | The planner replans after vision verifies that Petoi returned the cap to a line. |
| RC-03 | Earlier design text allowed arbitrary grid sizes and computed generic cell sizes, conflicting with the two supplied patterns. | GVS-0007 and design now support only the supplied 3×4 and 3×5 A3 templates and preserve their pattern geometry. |
| RC-04 | Design described outside-field-only recovery and did not always match the off-line recovery requirement. | Task flow and safety wording now trigger Petoi correction for any cap off its line. |

## Review Decisions

| ID | Requirement/design tension | A | B | C | Status |
|---|---|---|---|---|---|
| RC-05 | Pocketbot plans run from EEPROM and cannot receive UDP from the GVS, but Petoi recovery is triggered by vision when a cap goes off-line. | Pocketbots pause at a barrier after every cap push; Vision checks alignment and Petoi corrects the cap if needed. If the recovery window expires, an operator verifies the state and sends IR resume. | A cap displacement is handled at the next scheduled window only. | Add a direct IR recovery-request/ready message among Pocketbots. | Resolved: user chose a barrier after every push and operator IR resume after timeout. GVS-0012, PKB-0009, and design.md record the behaviour. |
| RC-06 | Petoi recovery may be blocked by a robot or object on its reserved route. | Wait for the route to clear and retry within the recovery window. If the route remains blocked at timeout, hold Pocketbots for operator IR resume. | Immediately abort recovery. | Ignore the blocked route and use it. | Resolved: user selected wait and retry. Design-conflict DC-02 records the timeout fallback. |
| RC-07 | Pattern geometry could be changed by printer scaling, making the vision map differ from the physical field. | Print the selected A3 template at 100%/Actual Size; map pixels to 297 × 420 mm. | Fit to Page and calibrate the resulting scaled pattern. | Measure the printed pattern dimensions after each print. | Resolved: user selected A. GVS-0017 and design.md record actual-size printing and mapping. |
| RC-08 | Robot pose/heading detection depends on marker size and orientation. | Use 50 mm flat-mounted ArUco markers, IDs 10 and 20–22, oriented toward each robot's front. | Use smaller 40 mm markers. | Measure each robot mount before choosing marker size. | Resolved: user selected A. GVS-0020 and design.md record marker size and placement. |
| RC-09 | IR sync messages can be lost or repeated, which may cause a Pocketbot to wait forever or process one step twice. | Repeat broadcasts, deduplicate by run/step/robot, and hold at the barrier after timeout. | Send once and hold immediately if incomplete. | Resolve recovery behaviour after hold. | Resolved: user selected A. Design-conflict DC-07 records the protocol; retry/timeout values remain for hardware validation. |
| RC-10 | Recovery waiting positions must not violate the rule that Pocketbots remain on black lines. | Place safe waiting positions on black lines and outside the reserved Petoi route. | Allow Pocketbots to park off-line during recovery. | Hold Pocketbots in place without specifying a position. | Resolved from PKB-0003: design.md and design-conflict.md require on-line waiting positions. |
| RC-11 | Virtual cap IDs can be re-associated, but success was worded as if each cap had a permanent assigned goal. | Treat caps as interchangeable and test whether every required goal cell is occupied. | Preserve permanent cap-to-goal assignment through tracking. | Re-associate IDs but retain a fixed cap-to-goal map. | Resolved from DC-05: GVS-0010 and design.md use goal occupancy for success. |
| RC-12 | GVS-0008 permits up to eight caps, while GVS-0009 requires one distinct goal per cap in the last row. The 3×4 and 3×5 fields provide only four and five last-row cells. | Support up to eight caps total but no more than four on the field at once; Petoi adds caps in phases and Pocketbot replans after field-state updates. | Limit the total task to four caps. | Change the goal row/layout to accommodate all eight simultaneously. | Resolved by user: up to eight total, maximum four on-field, Petoi replenishes, and Pocketbot replans. Staging/refill trigger and cross-phase goal handling remain design details (DC-13). |

## Review Notes

- Pocketbot execution remains EEPROM-based with no GVS-to-Pocketbot UDP link; coordination uses IR barriers and operator IR resume on timeout.
- Remaining hardware validation items are tracked in [design-conflict.md](design-conflict.md).
- RC-12/DC-13 is resolved by limiting concurrent field caps to four and replenishing in phases; operational staging and goal-phase details remain open in design-conflict.md.
