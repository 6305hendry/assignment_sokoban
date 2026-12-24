/*
 * lnfw21.c
 *
 * Created: 2026-12-23 16:37:12
 *  Author: Hendry
 */ 

#include "programs/linefollowing.h"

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

// - - - TUNABLE PARAMETERS - - - //

// Speeds (PWM: 0 to 100)
#define FWD_MAX_SPEED      30    // max PWM on straight edges; lower if robot overshoots lower (...) gap
#define REV_MAX_SPEED      30    // max PWM in reverse; keep lower than FWD to prevent front-sensor whip
#define CROSS_TRAVERSE_SPD 20    // slow open-loop PWM when crossing node between lower (...) and upper (...)
#define TURN_SPEED         25    // PWM for in-place 90-deg spins; keep low to minimize rotational inertia slip

// PD Controller Gains
#define P_GAIN_FWD         0.80f // forward proportional steering; increase if slow to center, decrease if wobbling
#define D_GAIN_FWD         1.10f // forward derivative damping; increase to stop overshoot, decrease if motors twitch
#define P_GAIN_REV         0.35f // reverse proportional steering (~55% of FWD due to front-mounted sensor geometry)
#define D_GAIN_REV         0.50f // reverse derivative damping; keep gentle to avoid tail-whip oscillation

// Timings & Thresholds
#define TURN_90_TIME_MS    1000   // open-loop duration (ms) for exact 90-deg turn at TURN_SPEED (tune on field)
#define CMD_PAUSE_MS       150   // brief settle pause (ms) between consecutive moveset commands
#define PLACE_DEBUG_TIME_MS 3000 // duration (ms) of live sensor LED debug after calibration for robot placement
#define PLACE_DEBUG_STEP_MS 20   // loop interval (ms) during the 3-second placement debug window
#define MIN_LINE_THRESHOLD 45    // calibrated sensor cutoff (0-100): >= 45 is black line (o), < 45 is white (.)
#define GAP_DEBOUNCE_COUNT 3     // consecutive (...) readings required to confirm whitespace gap (prevents glare triggers)

// Calibration & LED Constants
#define NUM_CALIBRATION_STEPS     5     // sensor samples per LED step during calibration sweep
#define CALIBRATION_SPEED         20    // spin PWM during edge calibration
#define CALIBRATION_STEP_DELAY_MS 7     // delay (ms) per sample step; tunes calibration sweep angle (~90 deg)
#define LED_RUN_BRIGHTNESS        100   // LED intensity (0-255) when sensor detects line during run
#define LED_DEBUG_BRIGHTNESS      100   // LED intensity (0-255) during 3s linedebug placement window

// - - - MOVESET SEQUENCE IDs - - - //
#define CMD_STAY 0   // stay 1s at current anchor (...)
#define CMD_FWD  1   // upper (...) -> PD fwd (.o.) -> lower (...) -> slow traverse cross -> upper (...)
#define CMD_CCW  2   // open-loop CCW 90-deg rotation at cross
#define CMD_CW   3   // open-loop CW 90-deg rotation at cross
#define CMD_RVS  4   // upper (...) -> slow rev traverse cross -> lower (...) -> PD rev (.o.) -> upper (...)
#define CMD_PS1  5   // push start: upper (...) -> PD fwd (.o.) -> stop at lower (...) before cross
#define CMD_PS2  6   // push continue: lower (...) -> slow traverse cross -> upper (...) -> PD fwd (.o.) -> lower (...)
#define CMD_PS3  7   // push end: lower (...) -> PD rev (.o.) -> stop at upper (...) of previous node

// - - - EDIT YOUR SEQUENCE HERE - - - //
const uint8_t sequence_2[] = {1, 3, 1, 2, 4, 0};
const uint8_t seqLength_2 = sizeof(sequence_2) / sizeof(sequence_2[0]);

// - - - globals - - - //

uint16_t sensors[NUM_LINE_SENSORS];
uint16_t maxReadings[NUM_LINE_SENSORS];
uint16_t minReadings[NUM_LINE_SENSORS];

// - - - prototypes - - - //

static void calibrate();
static void readCalibratedSensors(uint16_t *sensors);
static void runCalibrationCycle(uint8_t steps, uint16_t *minReadings, uint16_t *maxReadings);
static void showSensorLEDs(uint8_t brightness);
static void runPlacementDebug(uint16_t durationMs);
static void stopMotors();

static uint8_t isWhiteGap();
static uint8_t isWhiteGapDebounced();
static uint8_t hasLineDetected();

static void driveStraight(int8_t dirSign, uint8_t speedLimit);
static void followPD(int8_t dirSign, uint8_t speedLimit, int32_t *lastError, uint32_t *lastLinePos);

static void traverseCross(int8_t dirSign);
static void followEdgeToGap(int8_t dirSign, uint8_t speedLimit);
static void turn90OpenLoop(int8_t turnDir); // +1 = CCW, -1 = CW

// - - - main entry point - - - //

void runLNFW21()
{
	uint8_t step = 0;

	ledClear();
	ledRefresh();

	stopMotors();
	motorUseHardBrake(1);

	serialInit();
	serialSetBaudRate(9600);

	// 1. Auto-calibrate on a straight black edge segment
	_delay_ms(1000);
	calibrate();

	eeprom_read_block(minReadings, (const void*)STORE_MIN_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
	eeprom_read_block(maxReadings, (const void*)STORE_MAX_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);

	// 2. Run 3 seconds of live linedebug LED feedback to position robot at start anchor (...)
	runPlacementDebug(PLACE_DEBUG_TIME_MS);

	// 3. Execute moveset sequence
	for(step = 0; step < seqLength_2; ++step)
	{
		if(buttonDown()) break;

		switch(sequence_2[step])
		{
			case CMD_STAY:
			stopMotors();
			readCalibratedSensors(sensors);
			showSensorLEDs(LED_RUN_BRIGHTNESS);
			_delay_ms(1000);
			break;

			case CMD_FWD:
			// upper (...) -> edge (.o.) -> lower (...) -> slow traverse cross -> upper (...)
			followEdgeToGap(1, FWD_MAX_SPEED);
			traverseCross(1);
			break;

			case CMD_CCW:
			turn90OpenLoop(1);
			break;

			case CMD_CW:
			turn90OpenLoop(-1);
			break;

			case CMD_RVS:
			// upper (...) -> slow rev traverse cross -> lower (...) -> rev edge (.o.) -> upper (...)
			traverseCross(-1);
			followEdgeToGap(-1, REV_MAX_SPEED);
			break;

			case CMD_PS1:
			// upper (...) -> edge (.o.) -> stop at lower (...) right before cross
			followEdgeToGap(1, FWD_MAX_SPEED);
			break;

			case CMD_PS2:
			// lower (...) -> slow traverse cross -> upper (...) -> edge (.o.) -> lower (...)
			traverseCross(1);
			followEdgeToGap(1, FWD_MAX_SPEED);
			break;

			case CMD_PS3:
			// lower (...) -> rev edge (.o.) -> stop at upper (...) of previous node
			followEdgeToGap(-1, REV_MAX_SPEED);
			break;

			default:
			stopMotors();
			break;
		}

		stopMotors();
		_delay_ms(CMD_PAUSE_MS);
		utilHandleLowPower();
	}

	stopMotors();
	ledClear();
	ledRefresh();
}

// - - - Placement Debug & Sensor Helpers - - - //

static void showSensorLEDs(uint8_t brightness)
{
	ledClear();
	ledSet(0, 0, (sensors[0] >= MIN_LINE_THRESHOLD) ? brightness : 0, 0);
	ledSet(2, 0, (sensors[1] >= MIN_LINE_THRESHOLD) ? brightness : 0, 0);
	ledSet(4, 0, (sensors[2] >= MIN_LINE_THRESHOLD) ? brightness : 0, 0);
	ledRefresh();
}

// Live sensor debug for positioning the robot at the starting (...) anchor
static void runPlacementDebug(uint16_t durationMs)
{
	uint16_t elapsed = 0;

	while(elapsed < durationMs)
	{
		if(buttonDown()) break;

		readCalibratedSensors(sensors);
		showSensorLEDs(LED_DEBUG_BRIGHTNESS);
		serialTX("%4d  %4d  %4d\r\n", (int)sensors[0], (int)sensors[1], (int)sensors[2]);

		_delay_ms(PLACE_DEBUG_STEP_MS);
		elapsed += PLACE_DEBUG_STEP_MS;
	}
}

// Returns 1 when all 3 sensors read white (...)
static uint8_t isWhiteGap()
{
	readCalibratedSensors(sensors);
	showSensorLEDs(LED_RUN_BRIGHTNESS);
	return (sensors[0] < MIN_LINE_THRESHOLD &&
	sensors[1] < MIN_LINE_THRESHOLD &&
	sensors[2] < MIN_LINE_THRESHOLD);
}

// Confirms whitespace gap (...) across GAP_DEBOUNCE_COUNT consecutive reads
static uint8_t isWhiteGapDebounced()
{
	uint8_t count = 0;
	uint8_t i;
	for(i = 0; i < GAP_DEBOUNCE_COUNT; ++i)
	{
		if(isWhiteGap()) count++;
	}
	return (count == GAP_DEBOUNCE_COUNT);
}

// Returns 1 when any sensor sees black tape (entering edge or cross)
static uint8_t hasLineDetected()
{
	readCalibratedSensors(sensors);
	showSensorLEDs(LED_RUN_BRIGHTNESS);
	return (sensors[0] >= MIN_LINE_THRESHOLD ||
	sensors[1] >= MIN_LINE_THRESHOLD ||
	sensors[2] >= MIN_LINE_THRESHOLD);
}

// - - - Movement Primitives - - - //

// Starts in a whitespace gap (...), enters edge (.o.), follows with PD, stops at next gap (...)
static void followEdgeToGap(int8_t dirSign, uint8_t speedLimit)
{
	int32_t lastError = 0;
	uint32_t lastLinePos = 100;

	// Phase A: Drive straight out of starting (...) gap until sensors catch the black edge (.o.)
	while(!hasLineDetected())
	{
		if(buttonDown()) return;
		driveStraight(dirSign, speedLimit);
	}

	// Phase B: PD line-following along edge (.o.) until hitting the destination (...) gap
	while(!isWhiteGapDebounced())
	{
		if(buttonDown()) return;
		followPD(dirSign, speedLimit, &lastError, &lastLinePos);
	}

	stopMotors();
}

// Starts in (...) on one side of a cross, drives slowly across the node until reaching (...) on the far side
static void traverseCross(int8_t dirSign)
{
	// Phase A: Drive slowly out of starting (...) until sensors enter the cross tape
	while(!hasLineDetected())
	{
		if(buttonDown()) return;
		driveStraight(dirSign, CROSS_TRAVERSE_SPD);
	}

	// Phase B: Continue slowly across the cross tape until sensors exit into the far (...) gap
	while(!isWhiteGapDebounced())
	{
		if(buttonDown()) return;
		driveStraight(dirSign, CROSS_TRAVERSE_SPD);
	}

	stopMotors();
}

// Pure timed 90-degree in-place turn: turnDir = +1 (CCW), turnDir = -1 (CW)
static void turn90OpenLoop(int8_t turnDir)
{
	motorLeft(-turnDir * TURN_SPEED);
	motorRight(turnDir * TURN_SPEED);
	_delay_ms(TURN_90_TIME_MS);
	stopMotors();
}

// - - - PD Controller & Low-Level Motors - - - //

static void driveStraight(int8_t dirSign, uint8_t speedLimit)
{
	motorLeft(dirSign * speedLimit);
	motorRight(dirSign * speedLimit);
}

static void followPD(int8_t dirSign, uint8_t speedLimit, int32_t *lastError, uint32_t *lastLinePos)
{
	uint64_t lineAvg = 0;
	uint32_t lineSum = 0;
	uint32_t linePos = 0;
	uint8_t lineOn = 0;
	uint8_t i;

	int32_t error, derivative, motorPowerDiff, left, right, baseSpeed;
	float pGain = (dirSign >= 0) ? P_GAIN_FWD : P_GAIN_REV;



float dGain = (dirSign >= 0) ? D_GAIN_FWD : D_GAIN_REV;
readCalibratedSensors(sensors);
showSensorLEDs(LED_RUN_BRIGHTNESS);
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
	// Freeze steering if line momentarily drops out
	driveStraight(dirSign, speedLimit);
	return;
}
error = (int32_t)linePos - 100;
derivative = error - *lastError;
*lastError = error;
int8_t steerSign = (dirSign < 0) ? -1 : 1;
motorPowerDiff = steerSign * (int)(((float)error * pGain) + ((float)derivative * dGain));
baseSpeed = speedLimit - abs(motorPowerDiff);
left = clamp((dirSign * baseSpeed) + motorPowerDiff, -speedLimit, speedLimit);
right = clamp((dirSign * baseSpeed) - motorPowerDiff, -speedLimit, speedLimit);
motorLeft(left);
motorRight(right);
}
static void stopMotors()
{
	motorLeft(0);
	motorRight(0);
}
// - - - Calibration - - - //
static void calibrate()
{
	uint8_t i;
	for(i = 0; i < NUM_LINE_SENSORS; ++i)
	{
		maxReadings[i] = 0;
		minReadings[i] = UINT16_MAX;
	}
	motorLeft(CALIBRATION_SPEED);
	motorRight(-CALIBRATION_SPEED);
	runCalibrationCycle(NUM_CALIBRATION_STEPS, minReadings, maxReadings);
	stopMotors();
	_delay_ms(150);
	motorLeft(-CALIBRATION_SPEED);
	motorRight(CALIBRATION_SPEED);
	runCalibrationCycle(NUM_CALIBRATION_STEPS * 2, minReadings, maxReadings);
	stopMotors();
	_delay_ms(150);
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