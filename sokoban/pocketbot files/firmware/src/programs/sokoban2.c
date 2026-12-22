/*
 * sokoban1.c
 *
 * Created: 2026-12-17 15:17:05
 *  Author: Hendry
 *  Note: Assisted using Google Gemini. Merger and adaptation of visionclient.c and linefollowing.c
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
#include <avr/io.h>

#include "irmini/irmini.h"
#include "drivers/clock.h"
#include "sokoban1.h"



// - - - defines - - - //

#define IR_BUFFER_LEN 32
#define IR_COMMAND_COMPOUND_MOVE 0x02

#define MIN_LINE_THRESHOLD 45
#define NUM_CALIBRATION_STEPS 5
#define P_GAIN 0.8f
#define D_GAIN 1.1f

// speeds and tuning timers
#define FORWARD_MAX_SPEED 65
#define PUSH_MAX_SPEED 55
#define RETREAT_SPEED 45
#define TURN_SPEED 35
#define NODE_CENTER_MS 100       // time to creep forward so axle sits on '+'
#define TURN_BLIND_MS 160        // time to clear current line before searching
#define TURN_TIMEOUT_MS 480      // max 90-deg turn time if facing open edge
#define PUSH_SAFETY_TIMEOUT 2500 // failsafe stop if camera IR packet drops

// - - - types - - - //

typedef enum {
	CMD_STAY = 0,
	CMD_FORWARD,
	CMD_CW,
	CMD_CCW,
	CMD_FWD_PUSH,
	CMD_RETREAT
} MoveCommand;

typedef enum {
	SUBSTATE_IDLE = 0,
	SUBSTATE_FWD_LEAVE_NODE,
	SUBSTATE_FWD_FOLLOW_EDGE,
	SUBSTATE_FWD_CENTER_NODE,
	SUBSTATE_TURN_BLIND,
	SUBSTATE_TURN_SEARCH,
	SUBSTATE_PUSH_LEAVE_NODE,
	SUBSTATE_PUSH_APPROACH_B,
	SUBSTATE_PUSH_DELIVER_C,
	SUBSTATE_RETREAT_BACK_TO_B,
	SUBSTATE_RETREAT_CENTER_B
} MoveSubState;

// - - - prototypes - - - //

static void calibrate(void);
static void runCalibrationCycle(uint8_t steps, uint16_t *minReadings, uint16_t *maxReadings);
static void readCalibratedSensors(uint16_t *sensors);
static void followLineStep(int32_t *lastError, uint32_t *lastLinePos, int32_t maxSpeed);

// - - - globals - - - //

uint16_t sensors[NUM_LINE_SENSORS];
uint16_t maxReadings[NUM_LINE_SENSORS];
uint16_t minReadings[NUM_LINE_SENSORS];

// - - - implementations - - - //

void runSokobanSolving2(void)
{
	//uint8_t buffer[IR_BUFFER_LEN];
	uint8_t len, id, i;
	uint8_t done = 0;

	MoveCommand currentCmd = CMD_STAY;
	MoveSubState subState = SUBSTATE_IDLE;
	uint8_t lastStepId = 0xFF;
	uint8_t incomingStepId;
	MoveCommand incomingCmd;
	uint32_t stateTimer = 0;

	int32_t lastError = 0;
	uint32_t lastLinePos = 100;

	uint8_t n_com = 5;

	// initialize hardware and load robot ID
	
	len=2;
	
	motorLeft(0);
	motorRight(0);
	motorUseHardBrake(1);
	id = eeprom_read_byte((const uint8_t*)STORE_ID_ADDR);
	uint8_t buffer[][3]={{IR_COMMAND_COMPOUND_MOVE,id,CMD_FORWARD},{IR_COMMAND_COMPOUND_MOVE,id,CMD_CCW},{IR_COMMAND_COMPOUND_MOVE,id,CMD_CW},{IR_COMMAND_COMPOUND_MOVE,id,CMD_FWD_PUSH},{IR_COMMAND_COMPOUND_MOVE,id,CMD_RETREAT}};

	// calibrate reflectance sensors once on startup
	_delay_ms(1000);
	calibrate();
	eeprom_read_block(minReadings, (const void*)STORE_MIN_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
	eeprom_read_block(maxReadings, (const void*)STORE_MAX_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);

	while(!done)
	{
		for (int ii=0; i<n_com; i++){
		// check for incoming IR packets matching this robot's ID
			if(buffer[ii][0] == IR_COMMAND_COMPOUND_MOVE)
			{
				//len = 7;
				for(i = 1; i < len; i += 2)
				{
					if(buffer[ii][i] == id)
					{
						incomingStepId = (buffer[ii][i + 1] >> 4);
						incomingCmd = (MoveCommand)(buffer[ii][i + 1] & 0x0F);

						// immediate stop override
						if(incomingCmd == CMD_STAY)
						{
							currentCmd = CMD_STAY;
							subState = SUBSTATE_IDLE;
							lastStepId = incomingStepId;
						}
						// accept new move when step ID increments
						else if(incomingStepId != lastStepId)
						{
							lastStepId = incomingStepId;
							currentCmd = incomingCmd;
							lastError = 0;
							lastLinePos = 100;

							if(currentCmd == CMD_FORWARD)
							{
								subState = SUBSTATE_FWD_LEAVE_NODE;
							}
							else if(currentCmd == CMD_CW || currentCmd == CMD_CCW)
							{
								subState = SUBSTATE_TURN_BLIND;
								stateTimer = clockMillis();
							}
							else if(currentCmd == CMD_FWD_PUSH)
							{
								subState = SUBSTATE_PUSH_LEAVE_NODE;
							}
							else if(currentCmd == CMD_RETREAT)
							{
								subState = SUBSTATE_RETREAT_BACK_TO_B;
							}
						}
					}
				}
			}
		}

		// read normalized sensors (0 = white, 100 = black)
		readCalibratedSensors(sensors);

		// execute active command state machine
		switch(currentCmd)
		{
			case CMD_STAY:
			motorLeft(0);
			motorRight(0);
			break;

			case CMD_FORWARD:
			if(subState == SUBSTATE_FWD_LEAVE_NODE)
			{
				// drive straight until outer sensors clear starting '+'
				motorLeft(FORWARD_MAX_SPEED);
				motorRight(FORWARD_MAX_SPEED);
				if(sensors[0] < MIN_LINE_THRESHOLD && sensors[2] < MIN_LINE_THRESHOLD)
				{
					subState = SUBSTATE_FWD_FOLLOW_EDGE;
				}
			}
			else if(subState == SUBSTATE_FWD_FOLLOW_EDGE)
			{
				// follow black line until outer sensors hit next '+'
				followLineStep(&lastError, &lastLinePos, FORWARD_MAX_SPEED);
				if(sensors[0] > MIN_LINE_THRESHOLD && sensors[2] > MIN_LINE_THRESHOLD)
				{
					subState = SUBSTATE_FWD_CENTER_NODE;
					stateTimer = clockMillis();
				}
			}
			else if(subState == SUBSTATE_FWD_CENTER_NODE)
			{
				// creep forward so wheel axle aligns with '+'
				motorLeft(FORWARD_MAX_SPEED);
				motorRight(FORWARD_MAX_SPEED);
				if(clockMillis() - stateTimer >= NODE_CENTER_MS)
				{
					currentCmd = CMD_STAY;
					subState = SUBSTATE_IDLE;
				}
			}
			break;

			case CMD_CW:
			case CMD_CCW:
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
				// spin off current line before checking center sensor
				if(clockMillis() - stateTimer >= TURN_BLIND_MS)
				{
					subState = SUBSTATE_TURN_SEARCH;
				}
			}
			else if(subState == SUBSTATE_TURN_SEARCH)
			{
				// stop when center sensor catches next line or 90-deg timeout hits
				if(sensors[1] > MIN_LINE_THRESHOLD || (clockMillis() - stateTimer >= TURN_TIMEOUT_MS))
				{
					currentCmd = CMD_STAY;
					subState = SUBSTATE_IDLE;
				}
			}
			break;

			case CMD_FWD_PUSH:
			if(subState == SUBSTATE_PUSH_LEAVE_NODE)
			{
				// leave Node A crossbar
				motorLeft(PUSH_MAX_SPEED);
				motorRight(PUSH_MAX_SPEED);
				if(sensors[0] < MIN_LINE_THRESHOLD && sensors[2] < MIN_LINE_THRESHOLD)
				{
					subState = SUBSTATE_PUSH_APPROACH_B;
				}
			}
			else if(subState == SUBSTATE_PUSH_APPROACH_B)
			{
				// approach Node B (where bottle cap sits)
				followLineStep(&lastError, &lastLinePos, PUSH_MAX_SPEED);
				if(sensors[0] > MIN_LINE_THRESHOLD && sensors[2] > MIN_LINE_THRESHOLD)
				{
					subState = SUBSTATE_PUSH_DELIVER_C;
					stateTimer = clockMillis();
				}
			}
			else if(subState == SUBSTATE_PUSH_DELIVER_C)
			{
				// keep pushing straight along line past Node B until PC sends CMD_RETREAT
				followLineStep(&lastError, &lastLinePos, PUSH_MAX_SPEED);
				if(clockMillis() - stateTimer >= PUSH_SAFETY_TIMEOUT)
				{
					currentCmd = CMD_STAY;
					subState = SUBSTATE_IDLE;
				}
			}
			break;

			case CMD_RETREAT:
			if(subState == SUBSTATE_RETREAT_BACK_TO_B)
			{
				// reverse straight until front sensors hit Node B's '+' crossbar
				motorLeft(-RETREAT_SPEED);
				motorRight(-RETREAT_SPEED);
				if(sensors[0] > MIN_LINE_THRESHOLD && sensors[2] > MIN_LINE_THRESHOLD)
				{
					subState = SUBSTATE_RETREAT_CENTER_B;
					stateTimer = clockMillis();
				}
			}
			else if(subState == SUBSTATE_RETREAT_CENTER_B)
			{
				// nudge forward so wheel axle sits cleanly on Node B's '+'
				motorLeft(FORWARD_MAX_SPEED);
				motorRight(FORWARD_MAX_SPEED);
				if(clockMillis() - stateTimer >= NODE_CENTER_MS)
				{
					currentCmd = CMD_STAY;
					subState = SUBSTATE_IDLE;
				}
			}
			break;
		}

		// exit on button press or low battery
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
static void followLineStep(int32_t *lastError, uint32_t *lastLinePos, int32_t maxSpeed)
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

