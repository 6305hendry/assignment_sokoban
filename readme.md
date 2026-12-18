# Assignment 3: Petoi Pocketbot Sokoban, cdPer 2026 12 18

Several works so far. Have not been integrated yet

### cylinder_detection
Cylinder detection script

### ostfalia_sokoban_global_vision
Global Vision System, supports real setup and simulation

### pocketbot files 
Firmware for pocketbots. 
Two scripts for application:
1. irforwarding.c for transmitter
2. sokoban1.c for Pocketbot at playing field

### Pocketbot_Path_Planner
Solver of given sokoban puzzle. 
Input is puzzle component position, output is move sequence

### _executor.py
Example file with pipeline logic. Not integrated yet

Input:
- Sequence from Pocketbot_Path_Planner
- Puzzle state from Pocketbot_Path_Planner (not yet, new idea)
- Camera Reading from Global Vision System

Output:
- Command signal to IR Forwarding Pocketbot
