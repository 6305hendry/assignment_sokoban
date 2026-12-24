/*
 * lndbg2.c
 *
 * Created: 2026-12-22 15:48:56
 *  Author: Hendry
 */ 

#include "programs/lndbg2.h"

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

#define MIN_LINE_THRESHOLD 45
#define LED_ON_BRIGHTNESS 100

// - - - prototypes - - - //

static void readCalibratedSensors(uint16_t *sensors);

// - - - globals - - - //

uint16_t sensors[NUM_LINE_SENSORS];
uint16_t maxReadings[NUM_LINE_SENSORS];
uint16_t minReadings[NUM_LINE_SENSORS];

// - - - implementations - - - //

void runLndbg2()
{
	uint8_t done;

	ledClear();
	ledRefresh();

	serialInit();
	serialSetBaudRate(9600);
	
	motorLeft(0);
	motorRight(0);
	motorUseHardBrake(1);

	eeprom_read_block(minReadings, (const void*)STORE_MIN_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
	eeprom_read_block(maxReadings, (const void*)STORE_MAX_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);

	done = 0;
	while(!done)
	{
		readCalibratedSensors(sensors);

		ledClear();
		ledSet(0, 0, (sensors[0] >= MIN_LINE_THRESHOLD) ? LED_ON_BRIGHTNESS : 0, 0);
		ledSet(2, 0, (sensors[1] >= MIN_LINE_THRESHOLD) ? LED_ON_BRIGHTNESS : 0, 0);
		ledSet(4, 0, (sensors[2] >= MIN_LINE_THRESHOLD) ? LED_ON_BRIGHTNESS : 0, 0);
		ledRefresh();

		if(buttonDown())
		{
			_delay_ms(50);
			while(buttonDown());
			done = 1;
		}

		serialTX("%4d  %4d  %4d\r\n", (int)sensors[0], (int)sensors[1], (int)sensors[2]);

		utilHandleLowPower();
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
