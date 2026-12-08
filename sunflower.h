/*
 * sunflower.h
 *
 * SEH500 Sunflower Solar Tracker - shared definitions
 *
 * This header is the "contract" between the C code (sunflower_main.c) and the
 * assembly modules (sunflower_hw.s and sunflower_track.s). Every assembly
 * function that C calls is declared here
 *
 */

#ifndef SUNFLOWER_H_
#define SUNFLOWER_H_

#include <stdint.h>

/* ------------------------------------------------------------------------- */
/* Sensor array layout                                                       */
/* ------------------------------------------------------------------------- */
#define SENSOR_TL   0
#define SENSOR_TR   1
#define SENSOR_BL   2
#define SENSOR_BR   3
#define NUM_SENSORS 4

/* computeErrors */
#define ERR_PAN     0   /* (left - right), scaled to parts-per-thousand */
#define ERR_TILT    1   /* (top - bottom), scaled to parts-per-thousand */

/* ------------------------------------------------------------------------- */
/* Servo channels on FTM0                                                    */
/* ------------------------------------------------------------------------- */
#define SERVO_PAN_CH    1   /* FTM0_CH1 on PTC2 = FRDM Jumper 1 - 14 (D6)*/
#define SERVO_TILT_CH   2   /* FTM0_CH2 on PTC3 = FRDM Jumper 1 - 16 (D7)*/

/* ------------------------------------------------------------------------- */
/* Control-loop timing                                                       */
/* ------------------------------------------------------------------------- */
/* The PIT counts down from LDVAL at the bus clock (60 MHz on the default     */
/* FRDM-K64F clock setup). 60,000,000 / 50 = 1,200,000 counts per tick.      */
#define PIT_LDVAL_50HZ  (1200000u - 1u)
#define LOOP_HZ         50u

/* ------------------------------------------------------------------------- */
/* Hardware driver functions - implemented in sunflower_hw.s                 */
/* ------------------------------------------------------------------------- */

/* Turns on the clocks for ports B and C, ADC0, ADC1, FTM0 and the PIT, sets
 * the pin multiplexers (A0-A3 analog, D6/D7 to FTM0), configures both ADCs
 * for 16-bit software-triggered conversions, and starts FTM0 generating
 * 50 Hz servo PWM. Call once at start-up, after the BOARD_Init* calls. */
void hw_init(void);

/* Reads all four photoresistor channels (blocking, roughly 1 ms in total)
 * and stores the raw 16-bit results in out[0..3] in TL, TR, BL, BR order.
 * Brighter light gives a bigger number with the divider wiring used. */
void read_sensors(uint32_t out[NUM_SENSORS]);

/* Sets the pulse width for one servo. channel is SERVO_PAN_CH or
 * SERVO_TILT_CH. ticks is the pulse width in FTM counts (1 count is about
 * 1.07 us; 1406 counts is about 1.5 ms, the servo centre). Use
 * angleToTicks() to convert degrees into ticks. */
void servo_write(uint32_t channel, uint32_t ticks);

/* Loads the PIT channel 0 period, enables its interrupt and starts it. */
void pit_start(uint32_t ldval);

/* Clears the PIT channel 0 interrupt flag. Must be called inside the ISR,
 * otherwise the interrupt fires again immediately. */
void pit_clear_flag(void);

/* ------------------------------------------------------------------------- */
/* Tracking algorithm functions - implemented in sunflower_track.s           */
/* ------------------------------------------------------------------------- */

/* Combines the four sensor readings into two direction errors:
 *   err[ERR_PAN]  = 1000 * ((TL + BL) - (TR + BR)) / total
 *   err[ERR_TILT] = 1000 * ((TL + TR) - (BL + BR)) / total
 * Dividing by the total makes the result independent of how bright the
 * light is. If the total is below the dark threshold, both errors are set
 * to 0 so the tracker holds its position instead of wandering in the dark.
 * Returns the total brightness. */
uint32_t computeErrors(const uint32_t s[NUM_SENSORS], int32_t err[2]);

/* Moves one axis by a single step toward the light:
 *   err >  +DEADBAND  -> angle + STEP
 *   err <  -DEADBAND  -> angle - STEP
 *   otherwise         -> angle unchanged (prevents jitter when centred)
 * The result is clamped to the safe angle range. Returns the new angle. */
uint32_t updateAngle(uint32_t angle, int32_t err);

/* Converts an angle in degrees (0-180) into FTM ticks for servo_write():
 *   ticks = PULSE_MIN + angle * (PULSE_MAX - PULSE_MIN) / 180 */
uint32_t angleToTicks(uint32_t angle);

/* ------------------------------------------------------------------------- */
/* Setting up LED to indicate if the sunflower mode is AUTO or MANUAL
 * Declaring button_init and button_pressed a well      */
/* ------------------------------------------------------------------------- */
void setup(void);                  
void funcLedOn(uint32_t manual);   /* 0 = AUTO (green), 1 = MANUAL (red) */
void     button_init(void);
uint32_t button_pressed(void);
int32_t uart_getc_nb(void);     /* getting next serial byte, or -1 if none */

#endif /* SUNFLOWER_H_ */
