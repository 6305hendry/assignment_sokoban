# Pocketbot Firmware 2026 12 22

## Firmware Updates:

Line debugging (program 1):

https://github.com/6305hendry/assignment_sokoban/blob/intg/sokoban/pocketbot%20files/firmware/src/programs/lndbg2.c

Line following: (program 2):

https://github.com/6305hendry/assignment_sokoban/blob/intg/sokoban/pocketbot%20files/firmware/src/programs/lnfw2.c

## Uploading Pocketbot Firmware using Microchip Studio

! IMPORTANT: Power up Pocket Bot when connecting it with MidnightMake Programmer to PC

Microchip Stuido -> Tools -> Device Programming. Choose:

 - Tool: AVRISP mkII
 - Device: ATmega328P
 - Interface: ISP

Click Apply, Interface will unlock

Device signature, click read

Message 'Reading device ID...OK'

Memories -> select pocket-bot-firmware.hex

Click program

Message:
 - Erasing device...OK
 - Programmin Flash...OK
 - Verifying Flash...OK

Firmware is flashed

## Running a Program 

Turn on Pocketbot, wait until blue LED lights up.
There are 5 LEDs, from left to right, 1,2,3,4,5, indicating which program will be run if selected.
Clicking pushbutton will move the selection.

Select the program you want to run. For example, if you want to run program 4, click pushbutton until 4th LED is lit.
Then longpress the pushbutton, the LED will turn green.
Long press again, the program will run

## New Programs

### Line Debugging v2: lndbg2.c

Leftmost, center, rightmost LED will be the indicator for light sensor below. If white (paper), the LED will be off. If black (paths), the LED will turn on
Observation: working, useful to test states

### Line Following v2: lnfw2.c

Modified original linefollowing.c, but with user-defined sequence. The sequence can be edited at lnfw2.c, line 45
0 is stay for 1s, 1 is move forward, 2 is rotate ccw, 3 is rotate cw, 4 is reverse.
The running order is, with current sequence:
Calibration
Step forward, stay 1s, step forward, stay 1s, rotate cw, rotate ccw, reverse
Observation: 

- Calibration is messy. I need to put timer after it to pick it up and reposition it
- For forward and stop is good
- For rotation, it's not rotating enough
- Reversing is good, but not enough

## Plan for 2026 12 23

Fixing the line following control, so it can follow the sequence better
