// 2026 12 23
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

// - - - defines - - - //

#define MAX_SPEED 25
#define REV_MAX_SPEED 15       // slower speed in reverse to prevent front-sensor whip
#define PUSH_SPEED 20          // steady speed for pushing lightweight objects
#define TURN_SPEED 25
#define MIN_LINE_THRESHOLD 45
#define LED_FULL_BRIGHTNESS 100

#define NUM_CALIBRATION_STEPS 5
#define CALIBRATION_SPEED 20
#define CALIBRATION_STEP_DELAY_MS 7

// Forward and Reverse PD gains
#define P_GAIN_FWD 0.6f
#define D_GAIN_FWD 0.9f
#define P_GAIN_REV 0.35f       // gentler gains in reverse (forklift steering effect)
#define D_GAIN_REV 0.5f

// Timing constants (tune for your chassis geometry)
#define BLIND_TURN_MS 220          // ~75 deg open-loop spin before sensor catch
#define TURN_ALIGN_SETTLE_MS 80    // brief PD settle after 90 deg turn
#define BOUNDARY_CENTER_NUDGE_MS 140 // nudge to center axle when target node has no forward branch
#define GAP_DEBOUNCE_COUNT 3       // consecutive white readings required to confirm a gap

// - - - GRID & INITIAL POSE CONFIGURATION (Cartesian: x = col, y = row) - - - //
#define MAX_COL 10                 // x ranges 0..MAX_COL (2-digit supported, up to 99)
#define MAX_ROW 10                 // y ranges 0..MAX_ROW (2-digit supported, up to 99)

#define INIT_X 1                   // starting column (0..MAX_COL)
#define INIT_Y 0                   // starting row (0..MAX_ROW)

// Heading convention (Cartesian): 0 = +X (East), 1 = +Y (North), 2 = -X (West), 3 = -Y (South)
#define DIR_EAST  0
#define DIR_NORTH 1
#define DIR_WEST  2
#define DIR_SOUTH 3
#define INIT_DIR  DIR_NORTH

// Move sequence IDs
#define CMD_STAY 0   // stay 1s
#define CMD_FWD  1   // forward to next front node (1-7)
#define CMD_CCW  2   // ccw 90deg
#define CMD_CW   3   // cw 90deg
#define CMD_RVS  4   // reverse to prev node behind (7-1)
#define CMD_PS1  5   // push start: current node until entering node 1 (1-5)
#define CMD_PS2  6   // continue pushing: (5,6,7,1-5)
#define CMD_PS3  7   // end pushing: back to prev node (5,4,3,2,1)

// - - - EDIT YOUR SEQUENCE HERE - - - //
const uint8_t sequence[] = {1, 0, 2, 3, 4, 5, 6, 7}; //{1, 3, 1, 2, 4, 0}
const uint8_t seqLength = sizeof(sequence) / sizeof(sequence[0]);

// - - - globals - - - //

uint16_t sensors[NUM_LINE_SENSORS];
uint16_t maxReadings[NUM_LINE_SENSORS];
uint16_t minReadings[NUM_LINE_SENSORS];

int8_t curX = INIT_X;
int8_t curY = INIT_Y;
uint8_t curDir = INIT_DIR;

// - - - prototypes - - - //

static void calibrate();
static void readCalibratedSensors(uint16_t *sensors);
static void runCalibrationCycle(uint8_t steps, uint16_t *minReadings, uint16_t *maxReadings);
static void showSensorLEDs();
static void stopMotors();

static uint8_t isWhiteGap();
static uint8_t isWhiteGapDebounced();
static uint8_t isCrossBar();
static uint8_t isCenterLine();

static uint8_t hasBranch(int8_t x, int8_t y, uint8_t dir);
static void stepCoordinates(int8_t stepSign);

static void followPD(int8_t dirSign, uint8_t speedLimit, int32_t *lastError, uint32_t *lastLinePos);
static void driveStraight(int8_t dirSign, uint8_t speedLimit);

static void moveForwardToNode(uint8_t speedLimit, uint8_t stopAtEntry5);
static void moveReverseToNode(uint8_t speedLimit, uint8_t startFromEntry5);
static void turn90(int8_t turnDir); // +1 = CCW (+90 deg Cartesian), -1 = CW (-90 deg Cartesian)

// - - - main entry point - - - //

void runLNFW2()
{
	uint8_t step = 0;

	curX = INIT_X;
	curY = INIT_Y;
	curDir = INIT_DIR;

	ledClear();
	ledRefresh();

	stopMotors();
	motorUseHardBrake(1);

	serialInit();
	serialSetBaudRate(9600);

	// 1. Calibrate on a straight edge segment
	_delay_ms(1000);
	calibrate();

	eeprom_read_block(minReadings, (const void*)STORE_MIN_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
	eeprom_read_block(maxReadings, (const void*)STORE_MAX_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);

	// 2. 3-second delay to place robot cleanly on starting node (1: .o.)
	ledClear();
	ledSet(2, 0, LED_FULL_BRIGHTNESS, 0); // center LED signals ready to place
	ledRefresh();
	_delay_ms(3000);

	// 3. Execute sequence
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
			moveForwardToNode(MAX_SPEED, 0);
			stepCoordinates(1);
			break;

			case CMD_CCW:
			turn90(1);
			curDir = (curDir + 1) % 4;
			break;

			case CMD_CW:
			turn90(-1);
			curDir = (curDir + 3) % 4;
			break;

			case CMD_RVS:
			moveReverseToNode(REV_MAX_SPEED, 0);
			stepCoordinates(-1);
			break;

			case CMD_PS1:
			// Current node (1) -> stop at entry 5 (.o.) of front node
			moveForwardToNode(PUSH_SPEED, 1);
			stepCoordinates(1);
			break;

			case CMD_PS2:
			// Continue from entry 5 -> cross node (6,7) -> stop at entry 5 of next front node
			moveForwardToNode(PUSH_SPEED, 2);
			stepCoordinates(1);
			break;

			case CMD_PS3:
			// End pushing from entry 5 -> reverse back to previous node center (1)
			moveReverseToNode(REV_MAX_SPEED, 1);
			stepCoordinates(-1);
			break;

			default:
			stopMotors();
			break;
		}

		stopMotors();
		_delay_ms(150);
		utilHandleLowPower();
	}

	stopMotors();
	ledClear();
	ledRefresh();
}

// - - - Cartesian grid helpers - - - //

// Returns 1 if a black branch exists leaving node (x, y) in direction dir
static uint8_t hasBranch(int8_t x, int8_t y, uint8_t dir)
{
	if(dir == DIR_EAST  && x >= MAX_COL) return 0;
	if(dir == DIR_WEST  && x <= 0)       return 0;
	if(dir == DIR_NORTH && y >= MAX_ROW) return 0;
	if(dir == DIR_SOUTH && y <= 0)       return 0;
	return 1;
}

// Updates (curX, curY) after moving forward (+1) or reverse (-1) one grid edge
static void stepCoordinates(int8_t stepSign)
{
	int8_t dx = 0, dy = 0;
	if(curDir == DIR_EAST)  dx = 1;
	if(curDir == DIR_WEST)  dx = -1;
	if(curDir == DIR_NORTH) dy = 1;
	if(curDir == DIR_SOUTH) dy = -1;

	curX = clamp(curX + (stepSign * dx), 0, MAX_COL);
	curY = clamp(curY + (stepSign * dy), 0, MAX_ROW);
}

// - - - Sensor pattern helpers - - - //

static void showSensorLEDs()
{
	ledClear();
	ledSet(0, 0, (sensors[0] >= MIN_LINE_THRESHOLD) ? LED_FULL_BRIGHTNESS : 0, 0);
	ledSet(2, 0, (sensors[1] >= MIN_LINE_THRESHOLD) ? LED_FULL_BRIGHTNESS : 0, 0);
	ledSet(4, 0, (sensors[2] >= MIN_LINE_THRESHOLD) ? LED_FULL_BRIGHTNESS : 0, 0);
	ledRefresh();
}

// All 3 sensors off (...)
static uint8_t isWhiteGap()
{
	readCalibratedSensors(sensors);
	showSensorLEDs();
	return (sensors[0] < MIN_LINE_THRESHOLD &&
	sensors[1] < MIN_LINE_THRESHOLD &&
	sensors[2] < MIN_LINE_THRESHOLD);
}

// Debounced white gap check to prevent false triggers on tape glare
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

// Cross-bar detection (State 6): triggers on ooo, o.., or ..o so slight skew doesn't miss
static uint8_t isCrossBar()
{
	readCalibratedSensors(sensors);
	showSensorLEDs();
	return (sensors[0] >= MIN_LINE_THRESHOLD || sensors[2] >= MIN_LINE_THRESHOLD);
}

// Center line detection (.o.)
static uint8_t isCenterLine()
{
	readCalibratedSensors(sensors);
	showSensorLEDs();
	return (sensors[1] >= MIN_LINE_THRESHOLD);
}

// - - - 7-Step Ideal Sequence Movement Primitives - - - //

// stopMode: 0 = full move (1->7), 1 = ps1 (1->5), 2 = ps2 (5->6->7->1->5)
static void moveForwardToNode(uint8_t speedLimit, uint8_t stopMode)
{
	int32_t lastError = 0;
	uint32_t lastLinePos = 100;

	int8_t nextX = curX + (curDir == DIR_EAST ? 1 : (curDir == DIR_WEST ? -1 : 0));
	int8_t nextY = curY + (curDir == DIR_NORTH ? 1 : (curDir == DIR_SOUTH ? -1 : 0));
	uint8_t destHasFrontBranch = hasBranch(nextX, nextY, curDir);

	// If continuing push from State 5 (ps2), cross current node (5 -> 6 -> 7/1) first
	if(stopMode == 2)
	{
		while(!isCrossBar())
		{
			if(buttonDown()) return;
			followPD(1, speedLimit, &lastError, &lastLinePos);
		}
		while(isCrossBar())
		{
			if(buttonDown()) return;
			driveStraight(1, speedLimit);
		}
	}

	// State 1 -> 2: Leaving current node stub (.o.) until 1st white gap (...)
	while(!isWhiteGapDebounced())
	{
		if(buttonDown()) return;
		followPD(1, speedLimit, &lastError, &lastLinePos);
	}

	// State 2 -> 3: Crossing 1st white gap (...) straight (frozen steering) until edge (.o.)
	while(!isCenterLine())
	{
		if(buttonDown()) return;
		driveStraight(1, speedLimit);
	}

	// State 3 -> 4: Following edge (.o.) until 2nd white gap (...)
	while(!isWhiteGapDebounced())
	{
		if(buttonDown()) return;
		followPD(1, speedLimit, &lastError, &lastLinePos);
	}

	// State 4 -> 5: Crossing 2nd white gap (...) straight until entering destination node (.o.)
	while(!isCenterLine())
	{
		if(buttonDown()) return;
		driveStraight(1, speedLimit);
	}

	// If ps1 or ps2, stop right at State 5 (.o.) before pushing into the node center
	if(stopMode == 1 || stopMode == 2)
	{
		stopMotors();
		return;
	}

	// State 5 -> 6: Advance along entry stub (.o.) until hitting perpendicular cross-bar (ooo)
	while(!isCrossBar())
	{
		if(buttonDown()) return;
		followPD(1, speedLimit, &lastError, &lastLinePos);
	}

	// State 6 -> 7: Cross perpendicular bar (ooo) onto forward branch (.o.) or boundary center
	while(isCrossBar())
	{
		if(buttonDown()) return;
		driveStraight(1, speedLimit);
	}

	if(destHasFrontBranch)
	{
		// Lock onto forward branch (.o.) so axle sits squarely on node center
		while(!isCenterLine())
		{
			if(buttonDown()) return;
			driveStraight(1, speedLimit);
		}
	}
	else
	{
// Outer boundary T-junction or corner (no forward branch): nudge axle onto node center
driveStraight(1, speedLimit);
_delay_ms(BOUNDARY_CENTER_NUDGE_MS);
}
stopMotors();
}
// startFromEntry5: 0 = normal reverse from node center (7->1), 1 = ps3 reverse from State 5 (5->1)
static void moveReverseToNode(uint8_t speedLimit, uint8_t startFromEntry5)
{
	int32_t lastError = 0;
	uint32_t lastLinePos = 100;
	int8_t prevX = curX - (curDir == DIR_EAST ? 1 : (curDir == DIR_WEST ? -1 : 0));
	int8_t prevY = curY - (curDir == DIR_NORTH ? 1 : (curDir == DIR_SOUTH ? -1 : 0));
	uint8_t prevHasBackBranch = hasBranch(prevX, prevY, (curDir + 2) % 4);
	if(!startFromEntry5)
	{
		// Starting at node center (1): back across current node's cross-bar (6) and rear stub (5)
		while(!isCrossBar())
		{
			if(buttonDown()) return;
			driveStraight(-1, speedLimit);
		}
		while(isCrossBar())
		{
			if(buttonDown()) return;
			driveStraight(-1, speedLimit);
		}
	}
	// State 5 -> 4: Back off rear stub (.o.) into white gap (...)
	while(!isWhiteGapDebounced())
	{
		if(buttonDown()) return;
		followPD(-1, speedLimit, &lastError, &lastLinePos);
	}
	// State 4 -> 3: Cross white gap (...) straight in reverse until hitting edge (.o.)
	while(!isCenterLine())
	{
		if(buttonDown()) return;
		driveStraight(-1, speedLimit);
	}
	// State 3 -> 2: Reverse along edge (.o.) until hitting white gap (...) before previous node
	while(!isWhiteGapDebounced())
	{
		if(buttonDown()) return;
		followPD(-1, speedLimit, &lastError, &lastLinePos);
	}
	// State 2 -> 1: Cross white gap (...) straight in reverse until front sensors catch previous node
	while(!isCenterLine())
	{
		if(buttonDown()) return;
		driveStraight(-1, speedLimit);
	}
	// If previous node is an outer boundary with no rear stub behind it, nudge slightly to center axle
	if(!prevHasBackBranch)
	{
		driveStraight(-1, speedLimit);
		_delay_ms(BOUNDARY_CENTER_NUDGE_MS / 2);
	}
	stopMotors();
}
// Rotates 90 degrees: turnDir = +1 (CCW), turnDir = -1 (CW)
static void turn90(int8_t turnDir)
{
	int32_t lastError = 0;
	uint32_t lastLinePos = 100;
	uint8_t i;
	// Target direction after 90-deg turn
	uint8_t targetDir = (turnDir == 1) ? ((curDir + 1) % 4) : ((curDir + 3) % 4);
	uint8_t targetHasBranch = hasBranch(curX, curY, targetDir);
	// 1. Open-loop spin past current branch (~75 deg)
	motorLeft(-turnDir * TURN_SPEED);
	motorRight(turnDir * TURN_SPEED);
	_delay_ms(BLIND_TURN_MS);
	// 2. Sensor-assisted catch if a branch exists in the target direction
	if(targetHasBranch)
	{
		while(1)
		{
			if(buttonDown()) return;
			if(isCenterLine()) break;
			motorLeft(-turnDir * TURN_SPEED);
			motorRight(turnDir * TURN_SPEED);
		}
		stopMotors();
		// Brief zero-forward-speed PD alignment settle so robot faces straight down new branch
		for(i = 0; i < (TURN_ALIGN_SETTLE_MS / 10); ++i)
		{
			followPD(0, 15, &lastError, &lastLinePos);
			_delay_ms(10);
		}
	}
	else
	{
		// No branch in target direction (facing out of grid perimeter): finish remaining ~15 deg by time
		_delay_ms(BLIND_TURN_MS / 5);
	}
	stopMotors();
}
// - - - Controllers & Motors - - - //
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
		// Freeze steering if line momentarily drops out
		driveStraight(dirSign, speedLimit);
		return;
	}
	error = (int32_t)linePos - 100;
	derivative = error - *lastError;
	*lastError = error;
	// When dirSign == 0 (in-place turn settle), steer only without forward motion
	int8_t steerSign = (dirSign < 0) ? -1 : 1;
	motorPowerDiff = steerSign * (int)(((float)error * pGain) + ((float)derivative * dGain));
	if(dirSign == 0)
	{
		left = clamp(motorPowerDiff, -speedLimit, speedLimit);
		right = clamp(-motorPowerDiff, -speedLimit, speedLimit);
	}
	else
	{
		baseSpeed = speedLimit - abs(motorPowerDiff);
		left = clamp((dirSign * baseSpeed) + motorPowerDiff, -speedLimit, speedLimit);
		right = clamp((dirSign * baseSpeed) - motorPowerDiff, -speedLimit, speedLimit);
	}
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