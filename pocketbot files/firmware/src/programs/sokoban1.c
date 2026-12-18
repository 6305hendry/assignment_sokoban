/*
 * sokoban1.c
 *
 * Created: 2026-12-17 15:17:05
 *  Author: Hendry
 */ 


#include "drivers/linesensor.h"
#include "drivers/motor.h"
#include "drivers/led.h"
#include "drivers/button.h"
#include "drivers/serial.h"

#include "util/store.h"
#include "util/util.h"

#include <avr/eeprom.h>
#include <util/delay.h>
#include <stdlib.h>

#include <stdint.h>

#include "irmini/irmini.h"
#include "drivers/clock.h"




// - - - defines - - - //

// IR buffer and command ID
#define IR_BUFFER_LEN 32
#define IR_COMMAND_COMPOUND_MOVE 0x02

// sensor and PD controller constants (from linefollowing.c)
#define MIN_LINE_THRESHOLD 45
#define NUM_CALIBRATION_STEPS 5
#define P_GAIN 0.8f
#define D_GAIN 1.1f

// movement speeds and tuning timers (adjust timers slightly for your floor/battery)
#define FORWARD_MAX_SPEED 65
#define TURN_SPEED 35
#define NODE_CENTER_MS 100      // time to creep forward so wheel axle sits on '+'
#define TURN_BLIND_MS 160       // time to spin off the current line before looking for next
#define TURN_TIMEOUT_MS 480     // max 90-deg turn time if turning toward an empty grid edge

// - - - types - - - //

typedef enum {
	CMD_STAY = 0,
	CMD_FORWARD,
	CMD_CW,
	CMD_CCW
} MoveCommand;

typedef enum {
	SUBSTATE_IDLE = 0,
	SUBSTATE_FWD_LEAVE_NODE,
	SUBSTATE_FWD_FOLLOW_EDGE,
	SUBSTATE_FWD_CENTER_NODE,
	SUBSTATE_TURN_BLIND,
	SUBSTATE_TURN_SEARCH
} MoveSubState;

// - - - prototypes - - - //

static void calibrate(void);
static void runCalibrationCycle(uint8_t steps, uint16_t *minReadings, uint16_t *maxReadings);
static void readCalibratedSensors(uint16_t *sensors);
static void followLineStep(int32_t *lastError, uint32_t *lastLinePos);

// - - - globals - - - //

uint16_t sensors[NUM_LINE_SENSORS];
uint16_t maxReadings[NUM_LINE_SENSORS];
uint16_t minReadings[NUM_LINE_SENSORS];

// - - - implementations - - - //

void runSokobanSolving()
{
	// IR and state control
	uint8_t buffer[IR_BUFFER_LEN];
	uint8_t len;
	uint8_t id;
	uint8_t i;
	uint8_t done = 0;

	// command latching and sub-state tracking
	MoveCommand currentCmd = CMD_STAY;
	MoveSubState subState = SUBSTATE_IDLE;
	uint8_t lastStepId = 0xFF;      // tracks step counter so each move runs once
	uint8_t incomingStepId;
	MoveCommand incomingCmd;
	uint32_t stateTimer = 0;

	// line-following PD state
	int32_t lastError = 0;
	uint32_t lastLinePos = 100;

	// initialize IR, motors, and load robot ID
	irmInit(buffer, IR_BUFFER_LEN);
	motorLeft(0);
	motorRight(0);
	motorUseHardBrake(1);
	id = eeprom_read_byte((const uint8_t*)STORE_ID_ADDR);

	// calibrate sensors once at startup so we don't disturb bottle caps later
	_delay_ms(1000);
	calibrate();
	eeprom_read_block(minReadings, (const void*)STORE_MIN_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
	eeprom_read_block(maxReadings, (const void*)STORE_MAX_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);

	// main non-blocking control loop
	while(!done)
	{
		// 1. check for incoming IR packets matching this robot's ID
		if(irmHasRX())
		{
			if(buffer[0] == IR_COMMAND_COMPOUND_MOVE)
			{
				len = irmGetRXLength();
				for(i = 1; i < len; i += 2)
				{
					if(buffer[i] == id)
					{
						// upper 4 bits = step ID (0..15), lower 4 bits = MoveCommand (0..3)
						incomingStepId = (buffer[i + 1] >> 4);
						incomingCmd = (MoveCommand)(buffer[i + 1] & 0x0F);

						// immediate stop override if PC commands STAY
						if(incomingCmd == CMD_STAY)
						{
							currentCmd = CMD_STAY;
							subState = SUBSTATE_IDLE;
							lastStepId = incomingStepId;
						}
						// latch new move command only when step ID increments
						else if(incomingStepId != lastStepId)
						{
							lastStepId = incomingStepId;
							currentCmd = incomingCmd;

							if(currentCmd == CMD_FORWARD)
							{
								subState = SUBSTATE_FWD_LEAVE_NODE;
								lastError = 0;
								lastLinePos = 100;
							}
							else if(currentCmd == CMD_CW || currentCmd == CMD_CCW)
							{
								subState = SUBSTATE_TURN_BLIND;
								stateTimer = clockMillis();
							}
						}
					}
				}
			}
			irmClearRX();
		}

		// 2. read normalized sensor values (0 = white, 100 = black)
		readCalibratedSensors(sensors);

		// 3. execute one non-blocking step of the active state machine
		switch(currentCmd)
		{
			case CMD_STAY:
			// hold position with hard brake
			motorLeft(0);
			motorRight(0);
			break;

			case CMD_FORWARD:
			if(subState == SUBSTATE_FWD_LEAVE_NODE)
			{
				// drive straight off the starting '+' crossbar until outer sensors see white
				motorLeft(FORWARD_MAX_SPEED);
				motorRight(FORWARD_MAX_SPEED);
				if(sensors[0] < MIN_LINE_THRESHOLD && sensors[2] < MIN_LINE_THRESHOLD)
				{
					subState = SUBSTATE_FWD_FOLLOW_EDGE;
				}
			}
			else if(subState == SUBSTATE_FWD_FOLLOW_EDGE)
			{
				// follow black line segments (automatically coasts straight across middle white gaps)
				followLineStep(&lastError, &lastLinePos);

				// detect next '+' node when both outer sensors hit black crossbar simultaneously
				if(sensors[0] > MIN_LINE_THRESHOLD && sensors[2] > MIN_LINE_THRESHOLD)
				{
					subState = SUBSTATE_FWD_CENTER_NODE;
					stateTimer = clockMillis();
				}
			}
			else if(subState == SUBSTATE_FWD_CENTER_NODE)
			{
				// creep forward briefly so the wheel axle centers on the '+' intersection
				motorLeft(FORWARD_MAX_SPEED);
				motorRight(FORWARD_MAX_SPEED);
				if(clockMillis() - stateTimer >= NODE_CENTER_MS)
				{
					motorLeft(0);
					motorRight(0);
					currentCmd = CMD_STAY;
					subState = SUBSTATE_IDLE;
				}
			}
			break;

			case CMD_CW:
			case CMD_CCW:
			// spin in place based on turn direction
			if(currentCmd == CMD_CW)
			{
				motorLeft(TURN_SPEED);
				motorRight(-TURN_SPEED);
			}
			else
			{
				motorLeft(-TURN_SPEED);
				motorRight(TURN_SPEED);
			}

			if(subState == SUBSTATE_TURN_BLIND)
			{
				// phase 1: spin past the current line so center sensor doesn't false-trigger
				if(clockMillis() - stateTimer >= TURN_BLIND_MS)
				{
					subState = SUBSTATE_TURN_SEARCH;
				}
			}
			else if(subState == SUBSTATE_TURN_SEARCH)
			{
				// phase 2: stop when center sensor catches the 90-deg line OR max 90-deg timeout hits
				if(sensors[1] > MIN_LINE_THRESHOLD || (clockMillis() - stateTimer >= TURN_TIMEOUT_MS))
				{
					motorLeft(0);
					motorRight(0);
					currentCmd = CMD_STAY;
					subState = SUBSTATE_IDLE;
				}
			}
			break;
		}

		// 4. exit on button press or low battery
		if(buttonDown())
		{
			_delay_ms(50);
			while(buttonDown());
			done = 1;
		}
		utilHandleLowPower();
	}

	motorLeft(0);
	motorRight(0);
	irmShutdown();
}

// runs one PD line-following calculation and updates motor speeds
static void followLineStep(int32_t *lastError, uint32_t *lastLinePos)
{
	uint64_t lineAvg = 0;
	uint32_t lineSum = 0;
	uint32_t linePos = 0;
	uint8_t lineOn = 0;
	uint8_t i;

	// compute weighted line position across the 3 sensors
	for(i = 0; i < NUM_LINE_SENSORS; ++i)
	{
		lineAvg += (uint64_t)(sensors[i]) * (i * 100);
		lineSum += sensors[i];
		if(sensors[i] > MIN_LINE_THRESHOLD)
		{
			lineOn = 1;
		}
	}

	// hold last known position if crossing a blank gap between dashed line segments
	if(lineSum > 0 && lineOn)
	{
		linePos = lineAvg / lineSum;
		*lastLinePos = linePos;
	}
	else
	{
		linePos = *lastLinePos;
	}

	// calculate PD steering correction around center (100)
	int32_t error = (int32_t)linePos - 100;
	int32_t derivative = error - *lastError;
	*lastError = error;

	int32_t motorPowerDiff = (int32_t)(((float)error * P_GAIN) + ((float)derivative * D_GAIN));
	int32_t baseSpeed = FORWARD_MAX_SPEED - abs(motorPowerDiff);

	int32_t left = clamp(baseSpeed + motorPowerDiff, -FORWARD_MAX_SPEED, FORWARD_MAX_SPEED);
	int32_t right = clamp(baseSpeed - motorPowerDiff, -FORWARD_MAX_SPEED, FORWARD_MAX_SPEED);

	motorLeft(left);
	motorRight(right);
}

// sweeps left and right at startup to record white/black sensor limits in EEPROM
static void calibrate(void)
{
	uint8_t i;
	for(i = 0; i < NUM_LINE_SENSORS; ++i)
	{
		maxReadings[i] = 0;
		minReadings[i] = UINT16_MAX;
	}

	motorLeft(20);
	motorRight(-20);
	runCalibrationCycle(NUM_CALIBRATION_STEPS, minReadings, maxReadings);

	motorLeft(0);
	motorRight(0);
	_delay_ms(50);
	motorLeft(-20);
	motorRight(20);
	runCalibrationCycle(NUM_CALIBRATION_STEPS * 2, minReadings, maxReadings);

	motorLeft(0);
	motorRight(0);
	_delay_ms(50);
	motorLeft(20);
	motorRight(-20);
	runCalibrationCycle(NUM_CALIBRATION_STEPS, minReadings, maxReadings);

	motorLeft(0);
	motorRight(0);
	eeprom_write_block(minReadings, (void*)STORE_MIN_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
	eeprom_write_block(maxReadings, (void*)STORE_MAX_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
}

// samples raw sensors repeatedly during calibration sweeps
static void runCalibrationCycle(uint8_t steps, uint16_t *minReadings, uint16_t *maxReadings)
{
	uint16_t rawSensors[NUM_LINE_SENSORS];
	uint8_t i, j, k;

	for(i = 0; i < NUM_LEDS; ++i)
	{
		for(j = 0; j < NUM_LEDS; ++j)
		{
			ledSet(j, j >= i ? 10 : 0, j >= i ? 10 : 0, 0);
		}
		ledRefresh();

		for(j = 0; j < steps; ++j)
		{
			lineSensorRead(rawSensors);
			for(k = 0; k < NUM_LINE_SENSORS; ++k)
			{
				maxReadings[k] = max(rawSensors[k], maxReadings[k]);
				minReadings[k] = min(rawSensors[k], minReadings[k]);
			}
		}
	}
	ledClear();
	ledRefresh();
}

// normalizes raw readings to 0 (white) - 100 (black)
static void readCalibratedSensors(uint16_t *sensors)
{
	uint8_t i;
	lineSensorRead(sensors);

	for(i = 0; i < NUM_LINE_SENSORS; ++i)
	{
		sensors[i] = clamp(sensors[i], minReadings[i], maxReadings[i]);
		sensors[i] = ((sensors[i] - minReadings[i]) * 100) / (maxReadings[i] - minReadings[i] + 1);
	}
}

