/*
 * lnfw21.c
 *
 * Created: 2026-12-23 16:37:12
 *  Author: Hendry
 * with google gemini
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
#include <string.h>

// - - - FIXED CONSTANTS & EEPROM LAYOUT - - - //

#define MIN_LINE_THRESHOLD   45    // calibrated sensor cutoff (0-100): >= 45 black (o), < 45 white (.)
#define GAP_DEBOUNCE_COUNT   1     // consecutive (...) reads to confirm whitespace gap
#define CMD_PAUSE_MS         150   // settle pause (ms) between sequence commands
#define PLACE_DEBUG_STEP_MS  20    // polling interval (ms) during placement debug
#define NUM_CALIBRATION_STEPS 5    // sensor samples per LED step during calibration
#define LED_RUN_BRIGHTNESS   255   // LED brightness (0-255) during run
#define LED_DEBUG_BRIGHTNESS 100   // LED brightness (0-255) during placement debug
#define LONG_PRESS_MS        5000  // 5-second hold to revert EEPROM & exit to menu
#define MAX_SEQ_LEN          32    // max moveset commands in sequence
#define RVS_BIAS_V			 -10	// reverse bias for reversing

// Store TuneParams safely after line sensor min/max EEPROM blocks
//(Tip: Any time you add, remove, or reorder a field inside TuneParams, bump TUNE_EEPROM_MAGIC by 1 so old EEPROM layouts never corrupt the new struct.)
#define TUNE_EEPROM_MAGIC    0xA6
#define STORE_TUNE_ADDR      (STORE_MAX_READING_SENSOR_1_ADDR + (sizeof(uint16_t) * NUM_LINE_SENSORS) + 8)

// - - - MOVESET SEQUENCE IDs - - - //
#define CMD_STAY 0   // stay 1s at current anchor (...)
#define CMD_FWD  1   // upper (...) -> PD fwd (.o.) -> lower (...) -> slow traverse cross -> upper (...)
#define CMD_CCW  2   // 75% open-loop + center catch CCW 90-deg rotation
#define CMD_CW   3   // 75% open-loop + center catch CW 90-deg rotation
#define CMD_RVS  4   // upper (...) -> slow rev traverse cross -> lower (...) -> PD rev (.o.) -> upper (...)
#define CMD_PS1  5   // push start: upper (...) -> PD fwd (.o.) -> stop at lower (...)
#define CMD_PS2  6   // push continue: lower (...) -> slow traverse cross -> upper (...) -> PD fwd (.o.) -> lower (...)
#define CMD_PS3  7   // push end: lower (...) -> PD rev (.o.) -> stop at upper (...)

// - - - RUNTIME TUNABLE PARAMETERS STRUCT - - - //

//#define MIN_REV_WHEEL_PWM 22   // keeps inner wheel above motor stall deadband during reverse turns


typedef struct {
	uint8_t  magic;
	float    pFwd;           // forward proportional gain
	float    dFwd;           // forward derivative gain
	float    pRev;           // reverse proportional gain
	float    dRev;           // reverse derivative gain
	uint8_t  fwdSpeed;       // forward max PWM (0-100)
	uint8_t  revSpeed;       // reverse max PWM (0-100)
	uint8_t  minrev_wh_pwm;	 // keeps inner wheel above motor stall deadband during reverse turns
	uint8_t  crossSpeed;     // open-loop cross traverse PWM
	uint8_t  turnSpeed;      // 90-deg rotation PWM
	uint16_t turn90Ms;       // full 90-deg rotation time (ms)
	uint16_t minEdgeMs;      // minimum time on edge before allowing gap trigger (ms)
	uint8_t  calSpeed;       // calibration rotation PWM
	uint16_t calStepDelayMs; // delay per calibration sample step (ms)
	uint16_t placeDebugMs;   // post-calibration placement linedebug duration (ms)
	uint8_t  seqLen;         // active sequence length (1..MAX_SEQ_LEN)
	uint8_t  seq[MAX_SEQ_LEN];
} TuneParams;

// - - - GLOBALS - - - //

uint16_t sensors[NUM_LINE_SENSORS];
uint16_t maxReadings[NUM_LINE_SENSORS];
uint16_t minReadings[NUM_LINE_SENSORS];

static TuneParams cfg;

// - - - PROTOTYPES - - - //

static void loadDefaultParams(TuneParams *p);
static void loadParamsFromEEPROM();
static void saveParamsToEEPROM();

static void calibrate();
static void readCalibratedSensors(uint16_t *sensors);
static void runCalibrationCycle(uint8_t steps, uint16_t *minReadings, uint16_t *maxReadings);
static void showSensorLEDs(uint8_t brightness);
static void stopMotors();

// Button check: returns 0 = none, 1 = short press, 2 = 5s long press
static uint8_t checkButtonEvent();
static uint8_t runPlacementDebug(uint16_t durationMs);
static uint8_t runSerialUpdateMode();
static void printParamsOverSerial();

static uint8_t isWhiteGap();
static uint8_t isWhiteGapDebounced();
static uint8_t hasLineDetected();
//static uint8_t isCenterLine();

static void driveStraight(int8_t dirSign, uint8_t speedLimit);
static void followPD(int8_t dirSign, uint8_t speedLimit, int32_t *lastError, uint32_t *lastLinePos);

static uint8_t followEdgeToGap(int8_t dirSign, uint8_t speedLimit);
static uint8_t traverseCross(int8_t dirSign);
static uint8_t turn90OpenLoop(int8_t turnDir);

// - - - PARAMETER STORAGE HELPERS - - - //

static void loadDefaultParams(TuneParams *p)
{
	const uint8_t defaultSeq[] = {1,4};
	uint8_t i;

	p->magic          = TUNE_EEPROM_MAGIC;
	p->pFwd           = 0.40f;
	p->dFwd           = 0.80f;
	p->pRev           = 0.06f;
	p->dRev           = 0.08f;
	p->fwdSpeed       = 20;
	p->revSpeed       = 20;
	p->minrev_wh_pwm  = 12;
	p->crossSpeed     = 10;
	p->turnSpeed      = 25;
	p->turn90Ms       = 600;
	p->minEdgeMs      = 10;
	p->calSpeed       = 18;
	p->calStepDelayMs = 7;
	p->placeDebugMs   = 2000;
	p->seqLen         = sizeof(defaultSeq);

	for(i = 0; i < MAX_SEQ_LEN; ++i)
	{
		p->seq[i] = (i < p->seqLen) ? defaultSeq[i] : 0;
	}
}

static void loadParamsFromEEPROM()
{
	eeprom_read_block(&cfg, (const void*)STORE_TUNE_ADDR, sizeof(TuneParams));
	if(cfg.magic != TUNE_EEPROM_MAGIC || cfg.seqLen == 0 || cfg.seqLen > MAX_SEQ_LEN)
	{
		loadDefaultParams(&cfg);
		saveParamsToEEPROM();
	}
}

static void saveParamsToEEPROM()
{
	cfg.magic = TUNE_EEPROM_MAGIC;
	eeprom_write_block(&cfg, (void*)STORE_TUNE_ADDR, sizeof(TuneParams));
}

// - - - MAIN ENTRY POINT - - - //

void runLNFW21()
{
	uint8_t step = 0;
	uint8_t evt = 0;
	uint8_t exitProgram = 0;

	ledClear();
	ledRefresh();

	stopMotors();
	motorUseHardBrake(1);

	serialInit();
	serialSetBaudRate(9600);

	// 1. Load saved TuneParams (or initialize defaults on first boot)
	loadParamsFromEEPROM();

	// 2. Calibrate on straight black edge segment
	_delay_ms(1000);
	calibrate();

	eeprom_read_block(minReadings, (const void*)STORE_MIN_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
	eeprom_read_block(maxReadings, (const void*)STORE_MAX_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);

	// 3. Placement debug window before starting sequence loop
	evt = runPlacementDebug(cfg.placeDebugMs);
	if(evt == 2)
	{
		loadParamsFromEEPROM();
		stopMotors();
		ledClear();
		ledRefresh();
		return;
	}
	else if(evt == 1)
	{
		if(runSerialUpdateMode() == 2) return;
	}

	// 4. Continuous main sequence loop
	while(!exitProgram)
	{
		for(step = 0; step < cfg.seqLen; ++step)
		{
			evt = checkButtonEvent();
			if(evt == 2)
			{
				exitProgram = 1;
				break;
			}
			else if(evt == 1)
			{
				if(runSerialUpdateMode() == 2)
				{
					exitProgram = 1;
					break;
				}
				step = 0; // restart sequence from step 0 after serial update
			}

			switch(cfg.seq[step])
			{
				case CMD_STAY:
				{
					uint16_t elapsed = 0;
					stopMotors();
					while(elapsed < 1000)
					{
						readCalibratedSensors(sensors);
						showSensorLEDs(LED_RUN_BRIGHTNESS);
						evt = checkButtonEvent();
						if(evt != 0) break;
						_delay_ms(20);
						elapsed += 20;
					}
					break;
				}

				case CMD_FWD:
				evt = followEdgeToGap(1, cfg.fwdSpeed);
				if(evt == 0) evt = traverseCross(1);
				break;

				case CMD_CCW:
				evt = turn90OpenLoop(1);
				break;

				case CMD_CW:
				evt = turn90OpenLoop(-1);
				break;

				case CMD_RVS:
				evt = traverseCross(-1);
				if(evt == 0) evt = followEdgeToGap(-1, cfg.revSpeed);
				break;

				case CMD_PS1:
				evt = followEdgeToGap(1, cfg.fwdSpeed);
				break;

				case CMD_PS2:
				evt = traverseCross(1);
				if(evt == 0) evt = followEdgeToGap(1, cfg.fwdSpeed);
				break;

				case CMD_PS3:
				evt = followEdgeToGap(-1, cfg.revSpeed);
				break;

				default:
				stopMotors();
				evt = 0;
				break;
			}

			stopMotors();

			// Handle button events that interrupted a move mid-execution
			if(evt == 2)
			{
				exitProgram = 1;
				break;
			}
			else if(evt == 1)
			{
				if(runSerialUpdateMode() == 2)
				{
					exitProgram = 1;
					break;
				}
				break; // break inner for-loop to restart sequence cleanly
			}
			
			ledSet(3,0,0,100);
			ledRefresh();
			_delay_ms(CMD_PAUSE_MS);
			ledClear();
			utilHandleLowPower();
		}
	}

	// Long press cleanup: revert to last saved EEPROM params and return to program selection
	loadParamsFromEEPROM();
	stopMotors();
	ledClear();
	ledRefresh();
}

// - - - BUTTON, PLACEMENT DEBUG & SERIAL UPDATE MODE - - - //

// Returns: 0 = not pressed, 1 = short press (<5s), 2 = long press (>=5s)
static uint8_t checkButtonEvent()
{
	uint16_t heldMs = 0;
	uint8_t ledIdx, j;

	if(!buttonDown()) return 0;

	stopMotors();
	_delay_ms(30); // debounce
	if(!buttonDown()) return 0;

	while(buttonDown())
	{
		// Visual 5-LED progress bar during hold toward 5s long-press
		ledIdx = (uint8_t)((heldMs * NUM_LEDS) / LONG_PRESS_MS);
		ledClear();
		for(j = 0; j < NUM_LEDS; ++j)
		{
			if(j <= ledIdx) ledSet(j, 60, 0, 0); // red bar indicates hold progress
		}
		ledRefresh();

		if(heldMs >= LONG_PRESS_MS)
		{
			ledClear();
			ledRefresh();
			while(buttonDown()); // wait for release
			return 2;
		}

		_delay_ms(50);
		heldMs += 50;
	}

	ledClear();
	ledRefresh();
	return 1;
}

static uint8_t runPlacementDebug(uint16_t durationMs)
{
	uint16_t elapsed = 0;
	uint8_t evt = 0;

	while(elapsed < durationMs)
	{
		evt = checkButtonEvent();
		if(evt != 0) return evt;

		readCalibratedSensors(sensors);
		showSensorLEDs(LED_DEBUG_BRIGHTNESS);
		serialTX("%4d  %4d  %4d\r\n", (int)sensors[0], (int)sensors[1], (int)sensors[2]);

		_delay_ms(PLACE_DEBUG_STEP_MS);
		elapsed += PLACE_DEBUG_STEP_MS;
	}
	return 0;
}

static void printParamsOverSerial()
{
	uint8_t i;
	uint16_t pf = (uint16_t)(cfg.pFwd * 100.0f + 0.5f);
	uint16_t df = (uint16_t)(cfg.dFwd * 100.0f + 0.5f);
	uint16_t pr = (uint16_t)(cfg.pRev * 100.0f + 0.5f);
	uint16_t dr = (uint16_t)(cfg.dRev * 100.0f + 0.5f);

	serialTX("\r\n=== SERIAL TUNE (Type KEY=VAL + Enter | G=Go, S=Save, P=Print) ===\r\n");
	serialTX("PF=%u.%02u  DF=%u.%02u  PR=%u.%02u  DR=%u.%02u\r\n",
	pf / 100, pf % 100, df / 100, df % 100, pr / 100, pr % 100, dr / 100, dr % 100);
	serialTX("FWD=%u  REV=%u  RVSPWM=%u CRS=%u  TRN=%u\r\n",
	cfg.fwdSpeed, cfg.revSpeed, cfg.minrev_wh_pwm, cfg.crossSpeed, cfg.turnSpeed);
	serialTX("T90=%u  EDG=%u  DBG=%u  CAL=%u  CDL=%u\r\n",
	cfg.turn90Ms, cfg.minEdgeMs, cfg.placeDebugMs, cfg.calSpeed, cfg.calStepDelayMs);
	serialTX("Q=");
	for(i = 0; i < cfg.seqLen; ++i)
	{
		serialTX("%u%s", cfg.seq[i], (i + 1 < cfg.seqLen) ? "," : "\r\n");
	}
}

// Parses a complete line like "CDL=5", "PF=0.85", "Q=3,4,1", "S", or "G"
// Returns: 0 = stay in serial mode, 1 = resume main loop
static uint8_t parseSerialLine(char *line)
{
	char *eq;
	char *valStr;
	uint8_t i;

	// Strip leading spaces
	while(*line == ' ' || *line == '\t') line++;
	if(*line == '\0') return 0;

	// Single-letter commands (when no '=' is present)
	eq = strchr(line, '=');
	if(eq == NULL)
	{
		if(line[0] == 'g' || line[0] == 'G') return 1;
		if(line[0] == 's' || line[0] == 'S')
		{
			saveParamsToEEPROM();
			serialTX("OK: Saved to EEPROM.\r\n");
			return 0;
		}
		if(line[0] == 'p' || line[0] == 'P')
		{
			printParamsOverSerial();
			return 0;
		}
		serialTX("ERR: Use KEY=VAL (e.g. CDL=5 or Q=3,4,1)\r\n");
		return 0;
	}

	*eq = '\0';
	valStr = eq + 1;

	// Uppercase key in-place
	for(i = 0; line[i] != '\0'; ++i)
	{
		if(line[i] >= 'a' && line[i] <= 'z') line[i] -= 32;
	}

	if(strcmp(line, "PF") == 0)       cfg.pFwd = (float)atof(valStr);
	else if(strcmp(line, "DF") == 0)  cfg.dFwd = (float)atof(valStr);
	else if(strcmp(line, "PR") == 0)  cfg.pRev = (float)atof(valStr);
	else if(strcmp(line, "DR") == 0)  cfg.dRev = (float)atof(valStr);
	else if(strcmp(line, "FWD") == 0) cfg.fwdSpeed = (uint8_t)clamp(atoi(valStr), 10, 100);
	else if(strcmp(line, "REV") == 0) cfg.revSpeed = (uint8_t)clamp(atoi(valStr), 10, 100);
	else if(strcmp(line, "RVSPWM") == 0) cfg.minrev_wh_pwm = (uint8_t)clamp(atoi(valStr), 0, 100);
	else if(strcmp(line, "CRS") == 0) cfg.crossSpeed = (uint8_t)clamp(atoi(valStr), 10, 100);
	else if(strcmp(line, "TRN") == 0) cfg.turnSpeed = (uint8_t)clamp(atoi(valStr), 10, 100);
	else if(strcmp(line, "T90") == 0) cfg.turn90Ms = (uint16_t)max(10, atoi(valStr));
	else if(strcmp(line, "EDG") == 0) cfg.minEdgeMs = (uint16_t)max(0, atoi(valStr));
	else if(strcmp(line, "DBG") == 0) cfg.placeDebugMs = (uint16_t)max(0, atoi(valStr));
	else if(strcmp(line, "CAL") == 0) cfg.calSpeed = (uint8_t)clamp(atoi(valStr), 10, 60);
	else if(strcmp(line, "CDL") == 0) cfg.calStepDelayMs = (uint16_t)max(1, atoi(valStr));
	else if(strcmp(line, "Q") == 0)
	{
		uint8_t idx = 0;
		for(i = 0; valStr[i] != '\0' && idx < MAX_SEQ_LEN; ++i)
		{
			if(valStr[i] >= '0' && valStr[i] <= '7')
			{
				cfg.seq[idx++] = (uint8_t)(valStr[i] - '0');
			}
		}
		if(idx > 0) cfg.seqLen = idx;
	}
	else
	{
		serialTX("ERR: Unknown key '%s'\r\n", line);
		return 0;
	}

	printParamsOverSerial();
	return 0;
}

// Returns 1 to resume main loop, 2 if 5s long press triggered revert & exit
static uint8_t runSerialUpdateMode()
{
	uint8_t evt = 0;
	char lineBuf[48];
	uint8_t bufIdx = 0;
	char ch;

	stopMotors();
	ledClear();
	ledSet(2, 0, 0, 120);
	ledRefresh();

	// Flush stale RX byte
	while(serialRXAvailable())
	{
		(void)serialRX();
	}

	printParamsOverSerial();

	while(1)
	{
		evt = checkButtonEvent();
		if(evt == 2)
		{
			loadParamsFromEEPROM();
			return 2;
		}
		else if(evt == 1)
		{
			return 1;
		}

		// Tight loop reads incoming burst into lineBuf BEFORE any slow serialTX occurs
		while(serialRXAvailable())
		{
			ch = (char)(serialRX() & 0x7F);

			if(ch == '\r' || ch == '\n')
			{
				if(bufIdx > 0)
				{
					lineBuf[bufIdx] = '\0';
					bufIdx = 0;
					if(parseSerialLine(lineBuf) == 1)
					{
						return 1;
					}
				}
			}
			else if(ch == '\b' || ch == 127)
			{
				if(bufIdx > 0) bufIdx--;
			}
			else if(bufIdx < (sizeof(lineBuf) - 1))
			{
				lineBuf[bufIdx++] = ch;
			}
		}

		utilHandleLowPower();
	}
}




// - - - SENSOR HELPERS - - - //

static void showSensorLEDs(uint8_t brightness)
{
	ledClear();
	ledSet(0, 0, (sensors[0] >= MIN_LINE_THRESHOLD) ? brightness : 0, 0);
	ledSet(2, 0, (sensors[1] >= MIN_LINE_THRESHOLD) ? brightness : 0, 0);
	ledSet(4, 0, (sensors[2] >= MIN_LINE_THRESHOLD) ? brightness : 0, 0);
	ledRefresh();
}

static uint8_t isWhiteGap()
{
	readCalibratedSensors(sensors);
	showSensorLEDs(LED_RUN_BRIGHTNESS);
	if (sensors[0] < MIN_LINE_THRESHOLD &&
	sensors[1] < MIN_LINE_THRESHOLD &&
	sensors[2] < MIN_LINE_THRESHOLD){
		ledSet(1,100,0,0);
		ledRefresh();
	}

	return (sensors[0] < MIN_LINE_THRESHOLD &&
	sensors[1] < MIN_LINE_THRESHOLD &&
	sensors[2] < MIN_LINE_THRESHOLD);
}

static uint8_t isWhiteGapDebounced()
{
	uint8_t count = 0;
	uint8_t i;
	for(i = 0; i < GAP_DEBOUNCE_COUNT; ++i)
	{
		if(isWhiteGap()) count++;
	}
	if (count == GAP_DEBOUNCE_COUNT){
		ledSet(1,0,0,100);
		ledRefresh();
	}
	
	return (count == GAP_DEBOUNCE_COUNT);
}

static uint8_t hasLineDetected()
{
	readCalibratedSensors(sensors);
	showSensorLEDs(LED_RUN_BRIGHTNESS);
	return (sensors[0] >= MIN_LINE_THRESHOLD ||
	sensors[1] >= MIN_LINE_THRESHOLD ||
	sensors[2] >= MIN_LINE_THRESHOLD);
}

//static uint8_t isCenterLine()
//{
	//readCalibratedSensors(sensors);
	//showSensorLEDs(LED_RUN_BRIGHTNESS);
	//return (sensors[1] >= MIN_LINE_THRESHOLD);
//}

// - - - SHAPE-AGNOSTIC MOVEMENT PRIMITIVES - - - //

// Returns 0 on normal completion, or button event (1 = short, 2 = long)
static uint8_t followEdgeToGap(int8_t dirSign, uint8_t speedLimit)
{
	int32_t lastError = 0;
	uint32_t lastLinePos = 100;
	uint16_t edgeElapsedMs = 0;
	uint8_t evt = 0;

	// Phase A: Exit starting (...) gap straight until catching edge (.o.)
	while(!hasLineDetected())
	{
		evt = checkButtonEvent();
		if(evt != 0) return evt;
		driveStraight(dirSign, speedLimit);
	}

	// Phase B: PD follow along edge (.o.) with minEdgeMs guard against crooked entry
	while(1)
	{
		evt = checkButtonEvent();
		if(evt != 0) return evt;

		if(edgeElapsedMs >= cfg.minEdgeMs && isWhiteGapDebounced())
		{
			break;
		}

		followPD(dirSign, speedLimit, &lastError, &lastLinePos);
		_delay_ms(5);
		edgeElapsedMs += 5;
	}

	stopMotors();
	return 0;
}

// Slow open-loop cross traversal from (...) to (...)
static uint8_t traverseCross(int8_t dirSign)
{
	uint16_t crossMs = 0;
	uint8_t evt = 0;

	// Phase A: Enter cross tape from (...)
	while(!hasLineDetected())
	{
		evt = checkButtonEvent();
		if(evt != 0) return evt;
		driveStraight(dirSign, cfg.crossSpeed);
	}

	// Phase B: Cross tape until reaching far (...) gap (with 60ms minimum clear guard)
	while(1)
	{
		evt = checkButtonEvent();
		if(evt != 0) return evt;

		if(crossMs >= 60 && isWhiteGapDebounced())
		{
			break;
		}

		driveStraight(dirSign, cfg.crossSpeed);
		_delay_ms(5);
		crossMs += 5;
	}

	stopMotors();
	return 0;
}

// 75% blind spin + center sensor catch (with 115% timeout fallback for outer boundaries)
// Pure timed 90-degree in-place turn: turnDir = +1 (CCW), turnDir = -1 (CW)
static uint8_t turn90OpenLoop(int8_t turnDir)
{
	uint16_t elapsed = 0;
	uint8_t evt = 0;

	motorLeft(-turnDir * cfg.turnSpeed);
	motorRight(turnDir * cfg.turnSpeed);

	while(elapsed < cfg.turn90Ms)
	{
		evt = checkButtonEvent();
		if(evt != 0) return evt;
		_delay_ms(5);
		elapsed += 5;
	}

	stopMotors();
	return 0;
}


// - - - PD CONTROLLER, MOTORS & CALIBRATION - - - //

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
	float pGain = (dirSign >= 0) ? cfg.pFwd : cfg.pRev;
	float dGain = (dirSign >= 0) ? cfg.dFwd : cfg.dRev;

	readCalibratedSensors(sensors);
	showSensorLEDs(LED_RUN_BRIGHTNESS);

	for(i = 0; i < NUM_LINE_SENSORS; ++i)
	{
		lineAvg += (uint64_t)(sensors[i]) * (i * 100);
		lineSum += sensors[i];
		if(sensors[i] >= MIN_LINE_THRESHOLD) lineOn = 1;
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

	motorPowerDiff = (int)(((float)error * pGain) + ((float)derivative * dGain));

	if(dirSign >= 0)
	{
		baseSpeed = speedLimit - abs(motorPowerDiff);
		left = clamp(baseSpeed + motorPowerDiff, 0, speedLimit);
		right = clamp(baseSpeed - motorPowerDiff, 0, speedLimit);
	}
	else
	{
		// In reverse: line on right (error > 0) -> left wheel reverses faster to swing nose right
		// Limit diff so inner wheel stays >= cfg.minrev_wh_pwm (never stalls into a pivot)
		int32_t maxDiff = (int32_t)speedLimit - cfg.minrev_wh_pwm;
		if(maxDiff < 0) maxDiff = 0;
		motorPowerDiff = clamp(motorPowerDiff, -maxDiff, maxDiff);

		left  = clamp(-(int32_t)speedLimit + motorPowerDiff, -(int32_t)speedLimit, -cfg.minrev_wh_pwm);
		right = clamp(-(int32_t)speedLimit - motorPowerDiff, -(int32_t)speedLimit, -cfg.minrev_wh_pwm);
	}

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

	motorLeft(cfg.calSpeed);
	motorRight(-cfg.calSpeed);
	runCalibrationCycle(NUM_CALIBRATION_STEPS, minReadings, maxReadings);

	stopMotors();
	_delay_ms(150);

	motorLeft(-cfg.calSpeed);
	motorRight(cfg.calSpeed);
	runCalibrationCycle(NUM_CALIBRATION_STEPS * 2, minReadings, maxReadings);

	stopMotors();
	_delay_ms(150);

	motorLeft(cfg.calSpeed);
	motorRight(-cfg.calSpeed);
	runCalibrationCycle(NUM_CALIBRATION_STEPS, minReadings, maxReadings);

	stopMotors();

	eeprom_write_block(minReadings, (void*)STORE_MIN_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
	eeprom_write_block(maxReadings, (void*)STORE_MAX_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
}

static void runCalibrationCycle(uint8_t steps, uint16_t *minReadings, uint16_t *maxReadings)
{
	uint16_t sensors[NUM_LINE_SENSORS];
	uint8_t i, j, k;
	uint16_t d;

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
			for(d = 0; d < cfg.calStepDelayMs; ++d)
			{
				_delay_ms(1);
			}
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
