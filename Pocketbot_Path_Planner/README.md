# Pocketbot cap-pushing path planner

Centralized A* planner and simulator for Assignment 3 (Vision-Based Sokoban with Petoi and Pocketbot). The algorithm is described in `report/Pocketbot_Path_Planning_Algorithm.pdf`.

Online simulator (anyone with the link can open it, no sign-in needed): https://claude.ai/artifact/EiNgLr9x8yinJh7u8ZDvwo

## What it does

- Two Pocketbots act at the same time. Each step, every car does one action: 0 stay, 1 forward (pushes a cap in front), 2 turn 90° clockwise, 3 turn 90° counter-clockwise.
- The plan has the fewest steps, then the fewest actions (proven optimal by A*).
- If the cars cannot finish, the Petoi lifts the fewest caps off the field before the start and puts them on the empty goals at the end.
- Output is a program string, 3 digits per step (Petoi, car 1, car 2), for example `111,132,200,110`. `200` = Petoi acts, both cars stay.

## Python version (for running the robots)

`python/pocketbot_planner.py` is the same planner in Python (standard library only). For the same layout it gives exactly the same program string as the simulator. See `python/README.md`.

```
python python/pocketbot_planner.py --caps 6,8,9,10,14,15 --robots 12:N,17:N
```

## Quick start (simulator)

Open `pocketbot-pushing.standalone.html` in Chrome or Edge. No installation is needed. The interface is in Traditional Chinese:

- Pick a scene from the menu, or choose 自訂局面 (custom layout) to place goals, caps and cars by clicking. With the car tool, clicking a placed car turns it clockwise.
- Press 規劃 to plan, play the plan step by step, and copy the program string. Place the cars exactly at the listed start poses (position and heading).

## Files

| File | Purpose |
| --- | --- |
| `planner.js` | The planner: simultaneous-move A*, heuristic, deadlock checks, solvability check, Petoi lift choice, program string (`sequence`, `replaySequence`). No dependencies; loading it defines `globalThis.PocketPlanner`. |
| `pocketbot-pushing.template.html` | Simulator interface source. `planner.js` is inserted at `/*__PLANNER__*/`. |
| `pocketbot-pushing.html` | Built simulator (template + planner), produced by `build.py`. |
| `pocketbot-pushing.standalone.html` | Full page for sharing, produced by `build_standalone.py`. |
| `build.py`, `build_standalone.py` | Rebuild the two pages above after changing `planner.js` or the template. |
| `check.html`, `verify.py` | Planner checks (357), including an independent reference search. `verify.py` runs `check.html` in headless Chrome or Edge (about 1 minute). |
| `ui-check.js`, `browser_preview.py`, `pocketbot-pushing.preview.html` | Interface checks (33): `browser_preview.py` opens the preview page in headless Chrome and runs `ui-check.js`. The preview page embeds a copy of the built simulator and must be refreshed after a rebuild. |
| `python/pocketbot_planner.py`, `python/README.md` | Python port of `planner.js` with a command line (plan a layout, print the program string, check a string). |
| `report/` | English algorithm report (PDF and its HTML source). |

## Rebuild and check

Requires Python 3 and Google Chrome (or Microsoft Edge) at the default install path on Windows.

```
python build.py
python build_standalone.py
python verify.py
```

## Map convention

The map has 4 × 5 intersections, numbered n = y·4 + x. The origin is the top-left intersection; x grows to the right and y grows downwards (north is up). Headings: 0 north, 1 east, 2 south, 3 west. The default goals are (0,0), (1,0), (2,0), (3,0), (0,1) and (1,1).

## Status

- Everything runs in simulation only; the program string is not yet loaded onto the Pocketbots.
- The two cars must line up at the end of every step on the real robots (forward moves and turns take different times). With the planned setup (the laptop sends commands through a third Pocketbot acting as IR beacon), the laptop can send one token at a time and wait until the camera shows that both cars have finished.
- The Petoi steps are our preliminary proposal. They will be adjusted to the German team's Petoi planning.
