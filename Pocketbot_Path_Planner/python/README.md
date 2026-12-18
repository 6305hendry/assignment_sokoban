# Pocketbot planner — Python version

`pocketbot\\\_planner.py` is a Python port of the simulator's planner (`planner.js`). It uses the same model, the same search and the same tie-breaking, so for the same layout it prints exactly the same program string as the simulator.

* Python 3.8 or newer, standard library only (no `pip install` needed).
* One file: copy it next to your own code and `import` it.

## Map and headings

```
        x=0  x=1  x=2  x=3
  y=0    0    1    2    3      goals: nodes 0-5
  y=1    4    5    6    7             (the top row and (0,1), (1,1))
  y=2    8    9   10   11
  y=3   12   13   14   15
  y=4   16   17   18   19
```

* Node `n = y \\\* 4 + x`, (0,0) is the top-left corner and y grows downwards. Use `node(x, y)` to convert.
* Headings: `0 = N` (up, towards y = 0), `1 = E`, `2 = S`, `3 = W`.

## Program string

One 3-digit token per time step, separated by commas, for example `112,101,200`.

|digit|meaning|values|
|-|-|-|
|1st|Petoi|`1` Petoi not acting, `2` Petoi acting (both cars stay, so the token is always `200`)|
|2nd|car 1|`0` stay, `1` forward one node, `2` turn 90° clockwise, `3` turn 90° counter-clockwise|
|3rd|car 2|same as car 1|

* Both cars do their digit at the same time. Before the next token is sent, both must have finished the step.
* Car 1 and car 2 are numbered in the order you give them.
* Petoi tokens only appear at the start (lift caps off the field) and at the end (place caps on the goals that are still empty). This Petoi part is a preliminary proposal and can be changed to fit the Petoi team's design.

## Command line

```bash
# a simulator scene: demo, ongoal, edge, bottom, frozen, corner, random, arbitrary (--seed N)
python pocketbot\\\_planner.py --scene demo

# your own layout: caps as nodes or as (x,y) pairs; cars as node:heading
python pocketbot\\\_planner.py --caps 6,8,9,10,14,15 --robots 12:N,17:N
python pocketbot\\\_planner.py --caps "(2,1);(0,2);(1,2);(2,2);(2,3);(3,3)" --robots 12:N,17:N

# machine-readable output
python pocketbot\\\_planner.py --caps 6,8,9,10,14,15 --robots 12:N,17:N --json

# check that a program string is legal (with --lift for the caps the Petoi lifts at the start)
python pocketbot\\\_planner.py --scene demo --check "112,101,101"
python pocketbot\\\_planner.py --scene corner --lift 16,17,18,19 --check "200,200,200,200,102,..."
```

The default output shows every step with the car poses after it, and then the line `SEQUENCE: ...`.

## From Python (for example after the camera has detected the layout)

```python
from pocketbot\\\_planner import plan, node, N, E, S, W

result = plan(caps=\\\[node(2, 1), node(0, 2), node(1, 2), node(2, 2), node(2, 3), node(3, 3)],
              robots=\\\[(node(0, 3), N), (node(1, 4), N)])   # car 1, car 2

if result\\\["status"] == "solved":
    print(result\\\["sequence"])        # "112,101,101,..."
    for token, after in zip(result\\\["tokens"], result\\\["states"]\\\[1:]):
        # send `token` to the cars (e.g. through the IR beacon), wait until both have finished,
        # optionally compare the camera poses with after\\\["robots"] = \\\[(node, heading), ...]
        ...
else:
    print(result\\\["reason"])
```

Main result fields:

|field|content|
|-|-|
|`status`|`"solved"` or `"failed"` (with `reason`)|
|`sequence` / `tokens`|the program string / the same as a list of tokens|
|`states`|layout before the first step and after every step: `{"caps": \\\[...], "robots": \\\[(node, heading), ...]}`|
|`lift`, `placed`|caps the Petoi lifts at the start / goals it fills at the end|
|`car\\\_steps`, `actions`|number of car steps and of non-zero car digits|
|`optimal`|`True` = proven shortest; `False` = the time limit was hit and the best plan found is returned|

If the cars drift during a run, the plan can be recomputed from the layout the camera sees: call `plan(...)` again with the current caps and car poses. Caps and cars may already stand on goals.

## Speed

The Python version gives the same results as the simulator but runs about 5-6 times slower. In our tests (6 scenes and 45 random layouts) the median was about 2 s, the demo layout took about 8 s and the slowest layout (the `frozen` scene) about 22 s. The default time limit is 120 s (`--seconds` or `plan(..., seconds=...)`). If it is reached, the best plan found so far is returned with `optimal = False`.

