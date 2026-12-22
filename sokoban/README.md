# Pocketbot + Petoi Sokoban system

This folder joins the existing Pocketbot planner, Ostfalia global-vision (GVS)
modules, cylinder detector, and the Pocketbot firmware interface. It supports
**1–15 Pocketbots**; set `pocketbot.count` and provide one matching marker ID
and EEPROM robot ID per Pocketbot for live operation. A puzzle file can instead
define the solver's count through its `robots` array (optionally confirmed by
`pocketbot_count`). The planner's map is **4 columns × 5 rows**, nodes are numbered `row * 4 + column`, and default
goals are nodes `0,1,2,3,4,5`. Headings are `N=0, E=1, S=2, W=3`.

The GVS and board-grid calibrations are separate files created together with the
same date-time prefix. They are saved in `calibration/` and are not overwritten.
GVS uses corner marker IDs `0..3`, Petoi marker `10`, and Pocketbot markers `20`
and `21` by default. Change these in [config.yaml](./config.yaml) if the printed
marker IDs differ. Set the field bounds there and in `gvs/config.yaml` to measured
dimensions.

## 1. Install

From the workspace root in PowerShell:

```powershell
py -m venv sokoban\.venv
sokoban\.venv\Scripts\python.exe -m pip install -r sokoban\requirements.txt
```

The dependencies are OpenCV-contrib (including ArUco), NumPy, PyYAML and
pyserial. For Petoi Bluetooth, pair the robot and set its resulting COM port in
`sokoban/gvs/config.yaml` under `serial.port`; Pocketbot IR-forwarder serial uses
the independent port in `sokoban/config.yaml`.

## 2. Live calibration and save

Remove all caps from the board for grid calibration. Make the four arena corner
markers visible, then run:

```powershell
sokoban\.venv\Scripts\python.exe sokoban\run.py calibrate --color blue
```

The UI gathers the four GVS corner markers and calibrates the grid using the
existing cylinder detector. After the grid and corners are ready, click a
colored bottle cap in the live camera window to sample its HSV color. Clicking
white/gray/black is rejected with a warning; click the cap surface instead.
Press **Enter** to skip sampling and use the selected built-in profile. The
profiles are `blue`, `red`, and `green`; set `--color red` or `--color green` as
needed. Default OpenCV HSV lower/upper values are blue `[90,60,60]` to
`[130,255,255]`, green `[35,60,50]` to `[85,255,255]`, and red
`[0,100,80]` to `[10,255,255]` plus `[170,100,80]` to `[180,255,255]`
(red wraps at the HSV hue boundary). These profiles can be edited in
`sokoban/config.yaml`. Calibration files are saved as
`calibration/YYYYMMDD_HHMMSS_microseconds_gvs.json` and
`calibration/YYYYMMDD_HHMMSS_microseconds_board.json`.

The board calibration must find exactly 4 columns × 5 rows of grid crossings
for this planner. If the calibration reports another size, check that the full
playing field is visible and update the configured grid only if the physical
field really differs.

## 3. Load calibration / inspect live vision

Use the prefix printed by calibration (without `_gvs.json` / `_board.json`):

```powershell
sokoban\.venv\Scripts\python.exe sokoban\run.py view --calibration sokoban\calibration\20261219_110000_123456
```

If `--calibration` is omitted, the most recently saved pair is loaded. Press
**Q** or **Esc** to close. To use one of the built-in color profiles instead of
the sampled color, pass `--color blue`, `--color red`, or `--color green`.

## 4. Solve from typed positions

Node numbers and headings are entered using the planner's existing conventions:

```powershell
sokoban\.venv\Scripts\python.exe sokoban\run.py solve --interactive --output sokoban\solution.json
```

Or provide them directly:

```powershell
sokoban\.venv\Scripts\python.exe sokoban\run.py solve --caps 6,8,9,10,14,15 --robots 12:N,17:N --output sokoban\solution.json
```

The `--interactive` prompts accept cap nodes, robot poses such as `12:N,17:E`,
and optional goal nodes. Solver outputs include move tokens, every planner
step, and `states` (initial state plus one after each token). The
`command_sequence` is open-loop: each entry contains one firmware command per
Pocketbot (`0=stay`, `1=forward`, `2=CW`, `3=CCW`, `4=push`, `5=retreat`).
After every push command, a retreat command is included automatically; the
planned pusher ends at the cap's original node, matching the firmware's
retreat-to-B behavior. No camera
feedback is needed to generate this sequence.

## 5. Solve from a puzzle file

Create a UTF-8 JSON file, for example `puzzle.json`:

```json
{
  "caps": [6, 8, 9, 10, 14, 15],
  "robots": [[12, "N"], [17, "N"]],
  "goals": [0, 1, 2, 3, 4, 5]
}
```

Then solve and save the complete execution plan. Without `--output`, the result
is saved under `sokoban/puzzle_files/result/`:

```powershell
sokoban\.venv\Scripts\python.exe sokoban\run.py solve --input puzzle.json --output sokoban\solution.json
```

To solve directly from live camera observations, use
`solve --from-vision --calibration <prefix> --output sokoban\solution.json`.
The camera must see all configured Pocketbots, the Petoi, and all caps on grid nodes.

## 5.5 Setting up Microchip Studio and uploading firmware

1. Download Microchip Studio 

    Link #1
https://www.microchip.com/en-us/tools-resources/microcontroller-microprocessor-tools/integrated-development-environments/microchip-studio

2. On Microchip Studio, open 'pocket-bot-firmware.atsln inside firmware folder.

    Link #2
https://www.midnightmake.com/pages/working-with-source-code

3. Set Build configuration to Release (refer to link #2), then select Build -> Build Solution. Output should write 'Build succeeded' for successful build

4. Download and install AVRDUDE windows-mingw-x64 version, place it in permanent folder, and add the folder containing avrdude.exe to PATH. Verify installation by opening new cmd or powershell and type avrdude -v. If version number printed, installation successful. (Link 3, Link 4)

    Link #3
https://github.com/mariusgreuel/avrdude

5. !IMPORTANT Power up Pocketbot when connecting with computer, otherwise it can damage the robot

    Link #4 
https://www.midnightmake.com/pages/using-the-mmp

6. For Windows, run the provided program-win.bat script from the command line. For Linux, run the provided program-linux script from the terminal. (Link 4)

7. Successful writing will print 'avrdude: ___ bytes of flash verified'

## 6. Run the executor

First run a dry-run, which is the default and does not open serial ports:

```powershell
sokoban\.venv\Scripts\python.exe sokoban\run.py execute --plan sokoban\solution.json
```

For a live camera-derived plan and dry-run:

```powershell
sokoban\.venv\Scripts\python.exe sokoban\run.py run --calibration <prefix>
```

Before any hardware execution:

1. Flash `irforwarding.c` on the relay Pocketbot and `sokoban1.c` on both field
   Pocketbots.
2. Set `pocketbot.count`, `markers.pocketbots`, and `pocketbot.robot_ids` in
   `sokoban/config.yaml` to the same number of Pocketbots. The robot IDs are the
   **EEPROM IDs** used by the firmware, not the ArUco marker IDs. Their order
   must match the order of the Pocketbot marker IDs and puzzle robot poses.
3. Set the relay Pocketbot's serial port and Petoi Bluetooth COM port in the
   respective YAML configs. Confirm the Pocketbot baud is 19200 and Petoi
   OpenCat tokens and pick/place durations are correct.
4. Verify the camera calibration, marker IDs, 4×5 grid, cap-color detections,
   board bounds, and the Petoi's configured west-side outside staging position.
5. Keep the hardware clear and use the explicit arm flag:

```powershell
sokoban\.venv\Scripts\python.exe sokoban\run.py execute --plan sokoban\solution.json --live --calibration <prefix>
```

Or solve from live vision and execute with `run --live --calibration <prefix>`.
`--live` is intentionally required before opening hardware links. The executor
checks the observed initial state against the plan, verifies each completed
Pocketbot move/cap push through vision, sends a stop packet on an execution
failure, accepts **Q**, **S**, or **Esc** in its live camera window as an
emergency stop, and refuses live plans requiring the Petoi to lift more than
one cap before any placement (the Petoi can hold only one cap at a time).

### Packet mapping

The generated `command_packets` are complete serial byte arrays for
`irforwarding.c`: three `0xAA` header bytes, payload
`0x02, (robot_id, packed_step_command)` repeated for each Pocketbot, then three
`0x55` footer bytes. The step ID is the high nibble and firmware command is
the low nibble, matching `sokoban1.c`. One packet is emitted for each
`command_sequence` entry; pushes are followed by a separate `RETREAT` packet.
Packet output requires EEPROM IDs in the config or puzzle file. With IDs not
configured, the saved result still contains the logical command sequence and
states, and reports `command_packet_status` as `not_encoded`.

The IR receiver's `IR_BUFFER_LEN` is 32 bytes, so this packet format supports
at most 15 Pocketbots. The generated list is open-loop and does not add
camera-based verification or timing delays; verify command timing and push
duration on the actual hardware before playback.

## Scope and hardware validation

The copied planner code is reused unchanged. The executor's live movement has
not been validated on the physical Petoi/Pocketbots. In particular, test Petoi
gaits, the configured grasp/release skills, camera coverage outside the board,
actual robot IDs, timing, and collision clearances at low speed before attempting
a complete puzzle. The Petoi follows the GVS A* path to a cap/goal stand-off,
backs out to the configured outside edge after handling it, and can preposition
along that outside edge before the final Pocketbot move. A live solution with
multiple simultaneous Petoi lifts is rejected because there is no cap-storage
mechanism in the described setup.
