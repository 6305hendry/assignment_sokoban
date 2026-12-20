# Requirement Conflict Review

This review compares [requirement.md](requirement.md) with the repository's [Assignment 3 task description](../Pocketbot_Path_Planner/Assignment_3_Task_Description.md) and the latest Discord clarification pasted by the user. The Discord replies appear to clarify the intended hackathon setup, but the task description has not been updated to match them. The conflicts below should be resolved in the authoritative assignment materials before implementation and evaluation.

## A. Confirmed Conflicts

| # | Topic | Assignment 3 task description | Discord clarification / current requirement | Conflict and impact | Suggested resolution |
|---|---|---|---|---|---|
| C-01 | Manipulated objects | Assignment task calls the movable object a cylinder and describes carrying it to a target cylinder. | Discord clarifies bottle caps and Pocketbots pushing them to goals. User decision A1: the “cylinder” refers to the bottle cap; Pocketbots push it toward goals, and Petoi retrieves a cap if it leaves the field and returns it to a line. | Terminology and handling method differ in the source documents. The agreed task is one bottle-cap Sokoban task with Petoi as recovery support, not a separate cylinder-stacking demo. | Resolved by user clarification A1. Requirements PTO-0002/0003/0004 and GVS-0001/0010/0011 capture the clarified roles. |
| C-02 | Field and movement model | Assignment task describes Petoi moving freely in the workspace. | Discord says Pocketbots must remain on black lines; user decision A2 says Petoi moves freely to recover caps outside the field. | Different motion constraints apply to the robots, so a single shared motion model would be incorrect. | Resolved by user decision A2: line/grid-constrained Pocketbot navigation and free-space Petoi recovery. Requirements PKB-0003/0013 and PTO-0005 record the split. |
| C-03 | Goals and completion | Original task description refers to placing the movable object at its target. | Discord defines last-row goal cells, one per cap; user decision B2 confirms the planner receives cap count and goal positions, with one goal per cap. | Original wording does not describe the clarified grid goal model. | Resolved by user decision B2. Use one goal per cap, supplied to the planner, and report success when all caps reach their assigned goals. |
| C-04 | Vision markers and field | Existing repo vision uses ArUco markers on arena corners, Petoi, Pocketbot, and cylinders. | User decision A3: the A3 field has no fiducial markers; ArUco markers are attached to robots; bottle-cap detection does not depend on colour. | The old field/cylinder marker layout cannot be used unchanged. Robot marker detection remains compatible with the clarified setup. | Resolved by user decision A3. Update vision to detect the unmarked field/caps and use ArUco only on robots. Requirement GVS-0006 and GVS-0020 record this. |
| C-05 | Team ownership | Task description assigns Pocketbot programming to the Taiwanese team and describes Ostfalia's Petoi/shared vision work. | User decision A4: do not divide owners; both teams are equally responsible for every component. | Exclusive ownership language conflicts with the agreed equal responsibility. | Resolved by user decision A4. Requirement headings group by subsystem only and do not indicate exclusive ownership. |
| C-06 | Vision-to-Pocketbot communication | `ostfalia_sokoban_global_vison/INTERFACE.md` specifies optional UDP world-state broadcast and Pocketbot status messages. | User decision A5: no UDP link between Vision and Pocketbot for this task. Pocketbots execute EEPROM plans and synchronize directly with one another. | The old optional UDP interface does not match the latest agreed task communication architecture. | Resolved by user decision A5. Treat the old UDP interface as superseded for this task; retain EEPROM execution and direct inter-Pocketbot synchronization. Requirements PKB-0007 and GVS-0014 record this. |
| C-07 | Object count and robots | Describes one Pocketbot, a movable cylinder, and a target cylinder. | Discord specifies one Petoi, three Pocketbots, and up to eight bottle caps. User decision A6: configure one to three Pocketbots. | Repo robot count is outdated. | Resolved by user decision A6: support a configurable deployment of one to three Pocketbots. Requirement PKB-0002 records the range. |
| C-08 | Arena dimensions | Repository README/config describes a 1500 × 1000 mm arena. | User decision A7: use an A3 sheet with configurable dimensions: 2–6 rows and 2–6 columns; 3 × 5 is the assignment default. | Old arena size cannot describe the new task. Exact cell dimensions and margins on A3 still need to be set/measured. | Resolved for field format and configurable grid range by A7. Remove the old 1500 × 1000 mm arena assumption; record cell geometry when the field layout is finalized. |

## B. Ambiguities Reviewed

| # | Topic | What is known | What remains unclear | Suggested resolution |
|---|---|---|---|---|
| B-01 | Petoi role | Discord allows Petoi to pick up any cap and prefers it outside the field. | Petoi retrieves a cap only when it has left the field, then returns it to a line. | Resolved by user decision B1. |
| B-02 | Goal count | Up to eight caps; goals are in the last row, left to right, one per cap. | Planner receives cap count and goal positions; each run has one goal per cap. | Resolved by user decision B2. |
| B-03 | Round-cap displacement | Side pushers help keep cap pushes straight. | Vision detects a cap displaced from its grid line and planner replans from the updated position. | Resolved by user decision B3. |
| B-04 | CV test images | Existing references mention `field_000.png` through `field_009.png`, but files are absent. | Team will create a function to generate test images of the A3 field. | Resolved by user decision B4. |
| B-05 | Demo setup / remaining geometry | Repo provides the camera baseline and A3 field format is confirmed. | Exact cell size/margins and unique ArUco IDs for up to three Pocketbots are not yet specified. | Camera and field type resolved; configure these remaining integration details. |

## C. Items That Are Not Conflicts

- The Petoi being allowed to pick any cap is consistent with the team deciding how best to use it; it does not prescribe which cap it must pick.
- Pre-planned Pocketbot paths and direct inter-Pocketbot synchronization are compatible. Synchronization is still useful when one robot must finish a step before another begins.
- The Discord clarification that bottle-cap colour does not matter resolves the earlier colour question; it does not conflict with another requirement in the supplied task description.

## Review Decisions

| Item | Decision | Status |
|---|---|---|
| B1 — Petoi role | Petoi retrieves a bottle cap only when it leaves the field, returns it to a line, and may operate outside the field. | Resolved |
| B2 — Goal count | Planner receives the cap count and goal positions; there is one goal per cap in each run. | Resolved |
| B3 — Cap displaced from grid line | Vision detects the displacement and the planner replans using the updated position. | Resolved |
| B4 — CV test images | Generate test images of the A3 playing field with a team-built function. | Resolved |
| B5 — Ostfalia demo setup | Use the repo camera baseline: 1920 × 1080 USB webcam, 30 fps, fixed focus, overhead at 1.5–2.5 m. Use the A3 field and configure grid geometry/unique robot marker IDs. | Camera and field type resolved; grid geometry and IDs remain to be configured |
| A1 — Object/task context | The movable “cylinder” is the bottle cap. Pocketbots push it to goals; Petoi retrieves caps that leave the field and returns them to a line. | Resolved |
| A2 — Robot movement model | Pocketbots follow the grid lines; Petoi can move freely to recover a cap outside the field. | Resolved |
| A3 — Marker and cap detection | A3 field has no fiducial markers; robots have ArUco markers; cap detection is independent of colour. | Resolved |
| A4 — Team responsibility | Both teams are equally responsible for every component; no exclusive component owner. | Resolved |
| A5 — Vision/Pocketbot communication | No UDP link between Vision and Pocketbot; Pocketbots execute EEPROM plans and synchronize directly with each other. | Resolved |
| A6 — Pocketbot count | Support a configurable deployment of one to three Pocketbots. | Resolved |
| A7 — Field/grid size | Use an A3 sheet; grid dimensions configurable to 2–6 rows and 2–6 columns, with 3 × 5 as the assignment default. | Resolved; exact cell dimensions remain to be configured |

## Overall Assessment

The review identified **eight source conflicts**. User decisions A1–A7 and B1–B5 have resolved the intended task behaviour. Remaining integration details are exact cell dimensions/margins and unique ArUco IDs for up to three Pocketbots. The task description and stale interface documents still need to be reconciled with the reviewed requirements before implementation.
