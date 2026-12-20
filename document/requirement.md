# Assignment 3 Requirements

Requirements below reflect the latest assignment clarifications. `PKB` identifies Pocketbot requirements, `PTO` identifies Petoi requirements, and `GVS` identifies Global Vision System requirements. The team headings group requirements by subsystem; they do not assign exclusive ownership. Both teams are equally responsible for every component. Requirements added or updated from the Discord conversation are marked `Req update from discord chat` in the Remark column. `Need to work both them` identifies requirements that need work from both teams.

## Ostfalia Team

| ID | System | Requirement | Remark |
|---|---|---|---|
| PTO-0001 | Petoi | The team shall decide how to use the Petoi as part of the overall Sokoban solution and coordinate that role with the other teams. | Need to work both them |
| PTO-0002 | Petoi | When a bottle cap is pushed outside the playing field, the Petoi shall retrieve it and return it to a playing-field line so the Pocketbot task can continue. | Need to work both them |
| PTO-0003 | Petoi | Use camera observations to detect a cap outside the field, approach and retrieve it, return it to a line, and report the recovery outcome. | Need to work both them |
| PTO-0004 | Petoi | The Petoi may operate outside the playing field to recover a bottle cap that has left the field. | Req update from discord chat |
| PTO-0005 | Petoi | The Petoi may move freely in the workspace to reach and recover a bottle cap outside the Pocketbot playing field. | Need to work both them |
| GVS-0001 | Global Vision System | The Global Vision System shall detect and localize the playing field, bottle caps, Petoi, and Pocketbots, and provide the shared observed state needed for Pocketbot planning and Petoi recovery. | Need to work both them |
| GVS-0002 | Global Vision System | The team shall define and communicate the vision output coordinate system, units, and data format to the other teams. Field/grid coordinates and physical field coordinates are possible representations; the agreed representation shall be documented. | Need to work both them |
| GVS-0003 | Global Vision System | Both teams shall contribute equally to every project component and identify each member's contributions in presentation material. | Need to work both them |
| GVS-0004 | Global Vision System | The team shall create its own version of the required programs and setup; provided sample programs and setups are references, not deliverables to use unchanged. | Need to work both them |
| GVS-0005 | Global Vision System | The demo shall use the setup at Ostfalia. The team shall contact the Ostfalia team for camera and setup details. | Need to work both them |
| GVS-0006 | Global Vision System | The NTNU fifth-floor lab shall provide an A3 Pocketbot playing field for development. The playing field has no fiducial markers; ArUco markers are attached to robots. The lab setup does not include a Petoi robot. | Need to work both them |

## NTNU Team

| ID | System | Requirement | Remark |
|---|---|---|---|
| PKB-0001 | Pocketbot | Both teams shall contribute equally to every project component; contributions shall be identified in presentation material. | Need to work both them |
| PKB-0002 | Pocketbot | The solution shall support a configurable deployment of one to three Pocketbots operating on the playing field. | Need to work both them |
| PKB-0003 | Pocketbot | Each Pocketbot shall remain on a black line at all times. | Req update from discord chat |
| PKB-0013 | Pocketbot | Pocketbot navigation shall follow the playing-field line/grid constraints. | Req update from discord chat |
| PKB-0004 | Pocketbot | A Pocketbot shall push a bottle cap only forward in its direction of travel; it shall not push a cap sideways to the left or right. | Req update from discord chat |
| PKB-0005 | Pocketbot | Pocketbots shall use side pushers to help push bottle caps straight. The front/side configuration may be changed to support pushing caps. | Req update from discord chat |
| PKB-0006 | Pocketbot | Pocketbot behaviour shall support the team-planned Sokoban solution, including precise cap placement or pushing where possible. | Need to work both them |
| PKB-0007 | Pocketbot | Pocketbot plans shall be programmed into EEPROM and executable without any UDP link to or from the Global Vision System. Pocketbots shall coordinate dependent steps through direct inter-Pocketbot communication. | Need to work both them |
| PKB-0008 | Pocketbot | Pocketbots may communicate with one another to coordinate execution of a pre-planned solution. | Req update from discord chat |
| PKB-0009 | Pocketbot | Inter-Pocketbot synchronization shall prevent a robot from advancing a plan step before another robot has completed a required step (for example, exchanging step-completion messages such as “Robot 1: I finished step 6”). | Req update from discord chat |
| PKB-0010 | Pocketbot | Pocketbot paths and actions should be planned to avoid collisions and unnecessary blocking; the team may plan paths without communication where feasible, while retaining synchronization for steps that depend on another robot moving first. | Req update from discord chat |
| PKB-0011 | Pocketbot | Both teams shall participate in all project parts and identify individual contributions in presentation material. | Need to work both them |

## Shared Game and Field Requirements

| ID | System | Requirement | Remark |
|---|---|---|---|
| GVS-0007 | Global Vision System | The playing field shall be drawn on an A3 sheet. Grid dimensions shall be configurable from 2 to 6 rows and 2 to 6 columns; the assignment's stated default is 3 × 5. | Need to work both them |
| GVS-0008 | Global Vision System | The task shall support up to eight bottle caps. Bottle-cap colour shall not affect task handling. | Need to work both them |
| GVS-0009 | Global Vision System | The planner shall receive the number of bottle caps and goal positions as inputs. For each run, the number of goal positions shall equal the number of bottle caps; goals shall be selected from the last row in left-to-right order. | Need to work both them |
| GVS-0010 | Global Vision System | Success shall be reported when all bottle caps are at their assigned goal locations; a cap outside the field shall be detected and made available for Petoi recovery. | Need to work both them |
| GVS-0011 | Global Vision System | Pocketbots shall push bottle caps toward goals. The Petoi shall retrieve caps that have left the playing field and return them to a field line. | Need to work both them |
| GVS-0012 | Global Vision System | The system shall detect when a round bottle cap has been pushed out of its grid line and replan using the updated observed cap position. Pocketbot side pushers should help keep pushes straight. | Need to work both them |
| GVS-0013 | Global Vision System | The team shall develop and test its own programs and setup, including a function to generate Computer Vision test images of the A3 playing field. | Need to work both them |
| GVS-0020 | Global Vision System | Detect Pocketbots using ArUco markers attached to the robots. Detect bottle caps without relying on cap colour. | Need to work both them |

## Communication and Coordination

| ID | System | Requirement | Remark |
|---|---|---|---|
| GVS-0014 | Global Vision System | The Global Vision System shall not communicate with Pocketbots over UDP for this task. Pocketbots shall execute EEPROM-resident plans and coordinate directly with one another. | Need to work both them |
| PKB-0012 | Pocketbot | Pocketbots may communicate directly with one another to synchronize dependent plan steps. | Req update from discord chat |
| GVS-0015 | Global Vision System | The team shall agree with the other teams on the vision output, including coordinate representation and data format, before integration. | Need to work both them |

## Demonstration and Schedule Information

| ID | System | Requirement | Remark |
|---|---|---|---|
| GVS-0016 | Global Vision System | The NTNU CV written exam is scheduled for 09:00, and the demo starts at 14:00 on December 21. A student unable to attend should arrange for group members to cover their part. | Need to work both them |

## Clarifications Pending

| ID | System | Requirement / Open item | Remark |
|---|---|---|---|
| GVS-0017 | Global Vision System | Confirm the exact physical cell dimension. The question mentioned approximately 5.5 cm, but the reply only confirmed a 3 × 5 field on A3 paper. | Need to work both them |
| GVS-0018 | Global Vision System | Confirm the exact demo camera model, resolution, mounting height, and angle with the Ostfalia team; the Discord reply directs the team to contact Ostfalia. | Need to work both them |
| GVS-0019 | Global Vision System | Confirm whether the missing sample images `field_000.png` through `field_009.png` are available from another source. | Need to work both them |

