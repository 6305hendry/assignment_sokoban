# Assignment 3: Petoi Pocketbot Sokoban, Per 2026 12 23

## Firmware

- lnfw2 -> more detailed sensor reading criterion, can't follow line
- lnfw22 -> more compact, also not follow correctly
- lnf3 -> still not ready

In sokoban\pocketbot files\firmware\release\pocket-bot-firmware.hex, program #:
1. line debugging 2: LED on if black, off if white
2. lnfw2.c
3. lnfw22.c
4. original line following
5. lnfw3.c

## Simulator

Load from 1223_0_pocketbot_sim_config.json

move sequence id,name :
0. stay: stay 1s
1. fwd: forward to next front node
2. ccw: ccw 90deg 
3. cw: cw 90deg 
4. rvs: reverse to prev node behind
5. ps1: from current node until entering node
6. ps2: continue pushing
7. ps3: end pushing 
