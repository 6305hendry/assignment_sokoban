//2026 12 22

#include "programs/lnfw2.h"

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

// - - - defines - - - //

#define MAX_SPEED 25          // lowered from 100 so the robot doesn't overshoot white gaps
#define TURN_SPEED 10         // steady speed for 90-degree turns
#define MIN_LINE_THRESHOLD 45
#define LED_FULL_BRIGHTNESS 100
#define CALIBRATION_SPEED 20
#define CALIBRATION_STEP_DELAY_MS 8   // tunes the 90-degree sweep angle (5 LEDs * 5 steps * 12ms = 300ms)


#define NUM_CALIBRATION_STEPS 5

#define P_GAIN 0.6f
#define D_GAIN 0.9f

// Tune these delays (in ms) based on your robot's physical wheel-to-sensor distance
#define NODE_CENTER_NUDGE_MS 180
#define BLIND_TURN_MS 220     // time to spin off the current line before looking for the next

// Action definitions
#define CMD_STAY 0
#define CMD_FWD  1
#define CMD_CCW  2
#define CMD_CW   3
#define CMD_REV  4

// - - - EDIT YOUR SEQUENCE HERE - - - //
const uint8_t sequence[] = {1, 0, 1, 0, 2, 3, 4, 0};
const uint8_t seqLength = sizeof(sequence) / sizeof(sequence[0]);

// - - - prototypes - - - //

static void calibrate();
static void readCalibratedSensors(uint16_t *sensors);
static void runCalibrationCycle(uint8_t steps, uint16_t *minReadings, uint16_t *maxReadings);
static void showSensorLEDs();

static uint8_t isWhiteGap();
static void followPD(int8_t dirSign, int32_t *lastError, uint32_t *lastLinePos);
static void moveToNextNode(int8_t dirSign);
static void turn90(int8_t turnDir); // -1 for CCW, 1 for CW
static void stopMotors();

// - - - globals - - - //

uint16_t sensors[NUM_LINE_SENSORS];
uint16_t maxReadings[NUM_LINE_SENSORS];
uint16_t minReadings[NUM_LINE_SENSORS];

// - - - implementations - - - //

void runLNFW()
{
	uint8_t step = 0;

	ledClear();
	ledRefresh();

	stopMotors();
	motorUseHardBrake(1);

	serialInit();
	serialSetBaudRate(9600);

	// Pause 1s, then auto-calibrate (place robot over a black line segment before starting)
	_delay_ms(1000);
	calibrate();
	_delay_ms(2000);
	eeprom_read_block(minReadings, (const void*)STORE_MIN_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
	eeprom_read_block(maxReadings, (const void*)STORE_MAX_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);

	// Brief pause after calibration so you can place the robot on the starting node if needed
	_delay_ms(1000);

	// Execute sequence
	for(step = 0; step < seqLength; ++step)
	{
		if(buttonDown()) break;

		switch(sequence[step])
		{
			case CMD_STAY:
			stopMotors();
			readCalibratedSensors(sensors);
			showSensorLEDs();
			_delay_ms(1000);
			break;

			case CMD_FWD:
			moveToNextNode(1);
			break;

			case CMD_CCW:
			turn90(-1);
			break;

			case CMD_CW:
			turn90(1);
			break;

			case CMD_REV:
			moveToNextNode(-1);
			break;

			default:
			stopMotors();
			break;
		}

		// Short pause between commands for stability
		stopMotors();
		_delay_ms(150);
		utilHandleLowPower();
	}

	stopMotors();
	ledClear();
	ledRefresh();
}

// Updates LEDs 0, 2, and 4 to 100% brightness if sensor >= threshold, else off
static void showSensorLEDs()
{
	ledClear();
	ledSet(0, 0, (sensors[0] >= MIN_LINE_THRESHOLD) ? LED_FULL_BRIGHTNESS : 0, 0);
	ledSet(2, 0, (sensors[1] >= MIN_LINE_THRESHOLD) ? LED_FULL_BRIGHTNESS : 0, 0);
	ledSet(4, 0, (sensors[2] >= MIN_LINE_THRESHOLD) ? LED_FULL_BRIGHTNESS : 0, 0);
	ledRefresh();
}

// Returns 1 if all 3 sensors see white (the gap surrounding a node)
static uint8_t isWhiteGap()
{
	readCalibratedSensors(sensors);
	showSensorLEDs();
	return (sensors[0] < MIN_LINE_THRESHOLD &&
	sensors[1] < MIN_LINE_THRESHOLD &&
	sensors[2] < MIN_LINE_THRESHOLD);
}

// Drives forward (dirSign = 1) or backward (dirSign = -1) across 2 white gaps to reach the next node
static void moveToNextNode(int8_t dirSign)
{
	int32_t lastError = 0;
	uint32_t lastLinePos = 100;

	// State 0: Leaving starting node -> wait until we enter the 1st white gap
	while(!isWhiteGap())
	{
		if(buttonDown()) return;
		followPD(dirSign, &lastError, &lastLinePos);
	}

	// State 1: Crossing 1st white gap -> wait until we hit the black edge segment
	while(isWhiteGap())
	{
		if(buttonDown()) return;
		motorLeft(dirSign * MAX_SPEED);
		motorRight(dirSign * MAX_SPEED);
	}

	// State 2: Following black edge segment -> wait until we hit the 2nd white gap (target node)
	while(!isWhiteGap())
	{
		if(buttonDown()) return;
		followPD(dirSign, &lastError, &lastLinePos);
	}

	// State 3: Nudge slightly past the gap so the robot centers on the node
	motorLeft(dirSign * MAX_SPEED);
	motorRight(dirSign * MAX_SPEED);
	_delay_ms(NODE_CENTER_NUDGE_MS);
	stopMotors();

	readCalibratedSensors(sensors);
	showSensorLEDs();
}

// Rotates 90 degrees: turnDir = -1 (CCW), turnDir = 1 (CW)
static void turn90(int8_t turnDir)
{
	// Spin off the current line arm so we don't immediately re-trigger on it
	motorLeft(turnDir * TURN_SPEED);
	motorRight(-turnDir * TURN_SPEED);
	_delay_ms(BLIND_TURN_MS);

	// Keep spinning until the center sensor locks onto the perpendicular line
	while(1)
	{
		if(buttonDown()) return;
		readCalibratedSensors(sensors);
		showSensorLEDs();

		if(sensors[1] >= MIN_LINE_THRESHOLD)
		{
			break;
		}

		motorLeft(turnDir * TURN_SPEED);
		motorRight(-turnDir * TURN_SPEED);
	}

	stopMotors();
}

// Single step of PD line following
static void followPD(int8_t dirSign, int32_t *lastError, uint32_t *lastLinePos)
{
	uint64_t lineAvg = 0;
	uint32_t lineSum = 0;
	uint32_t linePos = 0;
	uint8_t lineOn = 0;
	uint8_t i;

	int32_t error, derivative, motorPowerDiff, left, right, baseSpeed;

	readCalibratedSensors(sensors);
	showSensorLEDs();

	for(i = 0; i < NUM_LINE_SENSORS; ++i)
	{
		lineAvg += (uint64_t)(sensors[i]) * (i * 100);
		lineSum += sensors[i];
		if(sensors[i] >= MIN_LINE_THRESHOLD)
		{
			lineOn = 1;
		}
	}

	if(lineSum > 0 && lineOn)
	{
		linePos = lineAvg / lineSum;
		*lastLinePos = linePos;
	}
	else
	{
		linePos = *lastLinePos;
	}

	error = (int32_t)linePos - 100;
	derivative = error - *lastError;
	*lastError = error;

	// Flip steering correction if driving in reverse
	motorPowerDiff = dirSign * (int)(((float)error * P_GAIN) + ((float)derivative * D_GAIN));
	baseSpeed = MAX_SPEED - abs(motorPowerDiff);

	left = clamp((dirSign * baseSpeed) + motorPowerDiff, -MAX_SPEED, MAX_SPEED);
	right = clamp((dirSign * baseSpeed) - motorPowerDiff, -MAX_SPEED, MAX_SPEED);

	motorLeft(left);
	motorRight(right);
}

static void stopMotors()
{
	motorLeft(0);
	motorRight(0);
}

static void calibrate()
{
	uint8_t i;

	for(i = 0; i < NUM_LINE_SENSORS; ++i)
	{
		maxReadings[i] = 0;
		minReadings[i] = UINT16_MAX;
	}

	// 1. Rotate 90 deg CW
	motorLeft(CALIBRATION_SPEED);
	motorRight(-CALIBRATION_SPEED);
	runCalibrationCycle(NUM_CALIBRATION_STEPS, minReadings, maxReadings);

	// Stop and let inertia settle before reversing
	stopMotors();
	_delay_ms(150);

	// 2. Rotate 180 deg CCW (90 deg past center)
	motorLeft(-CALIBRATION_SPEED);
	motorRight(CALIBRATION_SPEED);
	runCalibrationCycle(NUM_CALIBRATION_STEPS * 2, minReadings, maxReadings);

	// Stop and let inertia settle before reversing
	stopMotors();
	_delay_ms(150);

	// 3. Rotate 90 deg CW back to starting heading
	motorLeft(CALIBRATION_SPEED);
	motorRight(-CALIBRATION_SPEED);
	runCalibrationCycle(NUM_CALIBRATION_STEPS, minReadings, maxReadings);

	stopMotors();

	eeprom_write_block(minReadings, (void*)STORE_MIN_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
	eeprom_write_block(maxReadings, (void*)STORE_MAX_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
}

static void runCalibrationCycle(uint8_t steps, uint16_t *minReadings, uint16_t *maxReadings)
{
	uint16_t sensors[NUM_LINE_SENSORS];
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
			lineSensorRead(sensors);
			for(k = 0; k < NUM_LINE_SENSORS; ++k)
			{
				maxReadings[k] = max(sensors[k], maxReadings[k]);
				minReadings[k] = min(sensors[k], minReadings[k]);
			}
			_delay_ms(CALIBRATION_STEP_DELAY_MS);
		}
	}
}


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
