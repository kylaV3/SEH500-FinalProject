/*
 * sunflower_main.c
 *
 * SEH500 Sunflower Solar Tracker - application entry point
 *
 * What this file does:
 *   1. Brings up the board.
 *   2. Calls hw_init(), button_init() and funcLedOn() to set up the ADCs, the servo PWM and the pins, SW2 and LED.
 *   3. Start the PIT at 50 Hz. ISR will count ticks;
 *
 * Serial settings: 115200 baud, 8N1 (MCUXpresso terminal or any serial monitor).
 * CSV columns: tick,TL,TR,BL,BR,errPan,errTilt,pan,tilt,total
 */

#include <stdio.h>
#include "board.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "fsl_debug_console.h"

/* Projects made with the New Project wizard have peripherals.h (Config Tools);
 * SDK example projects such as hello_world do not. This includes it only if
 * it exists, so the file builds in either kind of project. */
#if defined(__has_include)
#if __has_include("peripherals.h")
#include "peripherals.h"
#define HAVE_PERIPHERALS_H 1
#endif
#endif

#include "sunflower.h"

/* Depending how we mount the platform, flip its sign to -1 if the axis is moving in the opposite direction as expected */
#define PAN_DIRECTION       (+1)
#define TILT_DIRECTION      (+1)

/* Centering both servos at power-up, in degrees. */
#define ANGLE_CENTRE        90u

/* Printing a telemetry line every N ticks (10 ticks at 50 Hz = 5 lines/s). */
#define TELEMETRY_DIVIDER   10u

/* This allows us to test our board and connectivity after relocating and
 * setup of the demo. Set to 1 to skip tracking and slowly sweep both servos
 * between 20 and 160 degrees while printing sensor values. */
#define SERVO_SWEEP_TEST    0

/* ------------------------------------------------------------------------- */
/* Shared state between the ISR and main()                                   */
/* ------------------------------------------------------------------------- */

/* Incremented by the PIT ISR 50 times a second. "volatile" tells the compiler
 * that the value can change outside main(), so it must re-read it every time. */
static volatile uint32_t g_tick_count = 0u;

/* ------------------------------------------------------------------------- */
/* PIT channel 0 interrupt service routine                                   */
/* ------------------------------------------------------------------------- */

void PIT0_IRQHandler(void)
{
    pit_clear_flag();   /* assembly: acknowledge the interrupt first */
    g_tick_count++;     /* telling main() a new tick has arrived */
}

/* ------------------------------------------------------------------------- */
/* Small helpers                                                             */
/* ------------------------------------------------------------------------- */

/* Busy-waits until the ISR has counted 'ticks' more ticks (20 ms each). */
static void wait_ticks(uint32_t ticks)
{
    uint32_t start = g_tick_count;
    while ((g_tick_count - start) < ticks)
    {
        __asm volatile("nop");
    }
}

/* Prints one CSV telemetry line. Kept in one place so we can change the
 * format without touching the loop. */
static void print_telemetry(uint32_t tick, const uint32_t s[NUM_SENSORS],
                            const int32_t err[2], uint32_t pan, uint32_t tilt,
                            uint32_t total)
{
    PRINTF("%u,%u,%u,%u,%u,%d,%d,%u,%u,%u\r\n",
           tick,
           s[SENSOR_TL], s[SENSOR_TR], s[SENSOR_BL], s[SENSOR_BR],
           (int)err[ERR_PAN], (int)err[ERR_TILT],
           pan, tilt, total);
}

/*Setting up SW2 button presses on the board. We want to overload this button with
 * 2 operations.  A short button press will reset the sunflower and return it back to
 * default resting postion (centre).  A long button press will toggle the sunflower between
 * AUTO sun tracking mode, and MANUAL sun tracking mode.
 */
#define SHORT_PRESS_TICKS   3u                /* 60 ms: filters switch bounce */
#define LONG_PRESS_TICKS    (3u * LOOP_HZ)    /* 3 s = 150 ticks */
#define RESET_HOLD_TICKS    (2u * LOOP_HZ)    /* stay at centre 2 s after a reset */

typedef enum { MODE_AUTO = 0, MODE_MANUAL = 1 } tracker_mode_t;
typedef enum { SW2_NONE = 0, SW2_SHORT, SW2_LONG } sw2_event_t;

/* Calling once per tick. Times how long SW2 is pressed and reports:
 *   SW2_LONG  is the moment the pressed reaches 3 s (still pressed), once per press
 *   SW2_SHORT is on release, if held 60 ms to just under 3 s
 * A long press never also reports a short press. */

static sw2_event_t sw2_poll(void)
{
    static uint32_t held = 0u;      /* counting ticks SW2 has been held */
    sw2_event_t event = SW2_NONE;

    if (button_pressed())
    {
        held++;
        if (held == LONG_PRESS_TICKS)
        {
            event = SW2_LONG;
        }
    }
    else
    {
        if ((held >= SHORT_PRESS_TICKS) && (held < LONG_PRESS_TICKS))
        {
            event = SW2_SHORT;
        }
        held = 0u;
    }
    return event;
}

#define MANUAL_STEP_DEG  2u     /* setting the degrees moved per key press */
#define FORCE_STEP       1000   /* alerts an error far outside the deadband */

/* Moves one axis MANUAL_STEP_DEG degrees in 'direction' (+1 or -1).
 * Reuses updateAngle() and ensuring movement is clamped to the
 * safe 20-160 degree range. */
static uint32_t manual_step(uint32_t angle, int32_t direction)
{
    uint32_t i;
    for (i = 0u; i < MANUAL_STEP_DEG; i++)
    {
        angle = updateAngle(angle, direction * FORCE_STEP);
    }
    return angle;
}

/* MANUAL mode: reads every key waiting on the serial port.
 * W / S = tilt up / down     A / D = pan left / right     C = centre*/

static void handle_keyboard(uint32_t *pan, uint32_t *tilt)
{
    int32_t c;
    while ((c = uart_getc_nb()) >= 0)       /* starting with draining all waiting bytes */
    {
        switch (c) //Upper and lower case both work. Other keys will be ignored
        {
            case 'w': case 'W': *tilt = manual_step(*tilt, +TILT_DIRECTION); break;
            case 's': case 'S': *tilt = manual_step(*tilt, -TILT_DIRECTION); break;
            case 'a': case 'A': *pan  = manual_step(*pan,  +PAN_DIRECTION);  break;
            case 'd': case 'D': *pan  = manual_step(*pan,  -PAN_DIRECTION);  break;
            case 'c': case 'C': *pan  = ANGLE_CENTRE; *tilt = ANGLE_CENTRE;  break;
            default: break;
        }
    }
}


/* ------------------------------------------------------------------------- */
/* main                                                                      */
/* ------------------------------------------------------------------------- */
int main(void)
{
    uint32_t sensors[NUM_SENSORS];      /* raw ADC readings: TL, TR, BL, BR */
    int32_t  err[2];                    /* pan / tilt error, parts per thousand */
    uint32_t pan  = ANGLE_CENTRE;       /* current pan angle, degrees */
    uint32_t tilt = ANGLE_CENTRE;       /* current tilt angle, degrees */
    uint32_t total;                     /* total brightness from computeErrors */
    uint32_t last_tick;
    tracker_mode_t mode = MODE_AUTO;    /* defaulting the mode to AUTO mode*/
    uint32_t hold_ticks = 0u;           /* initializing hold_ticks value*/

    /* --- Board bring-up --- */
    BOARD_InitBootPins();
    BOARD_InitBootClocks();
#ifdef HAVE_PERIPHERALS_H
    BOARD_InitBootPeripherals();
#endif
#ifndef BOARD_INIT_DEBUG_CONSOLE_PERIPHERAL
    BOARD_InitDebugConsole();
#endif

    PRINTF("\r\nSEH500 Sunflower Tracker - first tracking loop\r\n");

    /* --- Our hardware (assembly) --- */
    hw_init();                                          /* ADCs, PWM, pins */
    button_init(); 										/* initializing button*/
    setup();
    funcLedOn(0u);    /* initializing LED and start in AUTO mode: GREEN */
    servo_write(SERVO_PAN_CH,  angleToTicks(pan));    /* go to centre position*/
    servo_write(SERVO_TILT_CH, angleToTicks(tilt));

    /* --- Start the 50 Hz control tick --- */
    pit_start(PIT_LDVAL_50HZ);      /* assembly: PIT channel 0 running */
    NVIC_EnableIRQ(PIT0_IRQn);      /* CMSIS: let the interrupt reach the CPU */

    wait_ticks(LOOP_HZ);            /* give the servos 1 s to reach centre */

    PRINTF("tick,TL,TR,BL,BR,errPan,errTilt,pan,tilt,total\r\n");

    last_tick = g_tick_count;

    /* ===================================================================== */
    /* Control loop: one pass per PIT tick (every 20 ms)                     */
    /* ===================================================================== */
    while (1)
    {
        /* Wait here until the ISR says a new tick has started. */
        if (g_tick_count == last_tick)
        {
            __asm volatile("nop");
            continue;
        }
        last_tick = g_tick_count;

        /* Measure: four ADC readings (assembly). */
        read_sensors(sensors);

        /* Decide: which way is brighter? (assembly) */
        total = computeErrors(sensors, err);

#if SERVO_SWEEP_TEST
        /* Bring-up mode: ignore the sensors and sweep 20..160..20 degrees
         * (one degree every 2 ticks), so we can check both servos move. */
        {
            static int32_t sweep_dir = 1;
            if ((last_tick & 1u) == 0u)
            {
                pan = (uint32_t)((int32_t)pan + sweep_dir);
                if (pan >= 160u) { sweep_dir = -1; }
                if (pan <= 20u)  { sweep_dir = +1; }
                tilt = pan;
            }
        }
#else
        /* check if button is pressed */

        sw2_event_t event = sw2_poll();

        if (event == SW2_SHORT)                     /* short press: then reset and centre sunflower */
        {
            pan  = ANGLE_CENTRE;
            tilt = ANGLE_CENTRE;
            hold_ticks = RESET_HOLD_TICKS;
            PRINTF("SW2: reset to centre\r\n");
        }
        else if (event == SW2_LONG)                 /* 3 s hold: long press, toggle mode */
        {
            mode = (mode == MODE_AUTO) ? MODE_MANUAL : MODE_AUTO;
            funcLedOn(mode == MODE_MANUAL);           /* manual = LED on */
            PRINTF("SW2: %s The current mode is\r\n", (mode == MODE_AUTO) ? "AUTO" : "MANUAL");

            /* printing if any of the W/A/S/D/C were pressed */
            if (mode == MODE_MANUAL)
            {
                PRINTF("Keys: W/S tilt, A/D pan, C centre\r\n");
            }
        }

        if (hold_ticks > 0u)
        {
            hold_ticks--;                       /* parked after a SW2 reset */
        }
        else if (mode == MODE_AUTO)
        {
            while (uart_getc_nb() >= 0) { }     /* discard keys typed in AUTO */
            pan  = updateAngle(pan,  PAN_DIRECTION  * err[ERR_PAN]);
            tilt = updateAngle(tilt, TILT_DIRECTION * err[ERR_TILT]);
        }
        else
        {
            handle_keyboard(&pan, &tilt);       /* MANUAL: keyboard keys W/A/S/D control */
        }
        /* MODE_MANUAL: angles stay where they are until a serial command
         * changes them. If C was pressed, then the platform is reset/centred */

#endif

        /* Converting to pulse widths and update the PWM (assembly). */
        servo_write(SERVO_PAN_CH,  angleToTicks(pan));
        servo_write(SERVO_TILT_CH, angleToTicks(tilt));

        /* Reporting telemetry a few times a second */
        if ((last_tick % TELEMETRY_DIVIDER) == 0u)
        {
            print_telemetry(last_tick, sensors, err, pan, tilt, total);
        }

    }

    return 0;
}
