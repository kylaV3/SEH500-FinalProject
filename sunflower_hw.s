@ =============================================================================
@ sunflower_hw.s
@
@ SEH500 Sunflower Solar Tracker - hardware driver layer (GNU assembler)
@
@ What this module does:
@   Talks directly to the K64F peripheral registers, using function.s: 
@   load the register address into a
@   register, read-modify-write with ORR / BIC, store it back.
@
@   Functions (all callable from C, in sunflower.h):
@     hw_init         - clocks, pin mux, ADC0/ADC1 setup, FTM0 50 Hz PWM
@     read_sensors    - convert all four photoresistor channels into an array
@     servo_write     - set one servo's pulse width (FTM0 channel value)
@     pit_start       - start PIT channel 0 as the control-loop tick
@     pit_clear_flag  - acknowledge the PIT interrupt inside the ISR
@
@ Register addresses come from the K64 Sub-Family Reference Manual (K64P144M120SF5RM).
@
@ =============================================================================

.syntax unified             @ unified syntax used
.cpu cortex-m4              @ cpu is cortex-m4
.thumb                      @ use thumb encoding

@ -----------------------------------------------------------------------------
@ System Integration Module - clock gates.
.equ SIM_SCGC3,     0x40048030      @ bit 27 = ADC1
.equ SIM_SCGC5,     0x40048038      @ bit 10 = PORTB, bit 11 = PORTC
.equ SIM_SCGC6,     0x4004803C      @ bit 23 = PIT, bit 24 = FTM0, bit 27 = ADC0

@ Port control (pin multiplexer). PCRn lives at PORTx_BASE + 4*n.
.equ PORTB_BASE,    0x4004A000
.equ PORTC_BASE,    0x4004B000
.equ PCR_MUX_ALT0,  0x000           @ ALT0 = analog function (ADC input)
.equ PCR_MUX_ALT4,  0x400           @ ALT4 = FTM0 channel on PTC2 / PTC3

@ Analog-to-digital converters
.equ ADC0_BASE,     0x4003B000
.equ ADC1_BASE,     0x400BB000
.equ ADC_SC1A,      0x00            @ write channel here to start a conversion
.equ ADC_CFG1,      0x08            @ clock source, divider, resolution
.equ ADC_CFG2,      0x0C            @ channel mux select, sample time
.equ ADC_RA,        0x10            @ conversion result
.equ ADC_SC2,       0x20            @ trigger select, voltage reference
.equ ADC_SC3,       0x24            @ hardware averaging, calibration
.equ ADC_COCO,      0x80            @ SC1A bit 7: conversion complete flag
@ CFG1 = ADIV /8 (0x60) | ADLSMP long sample (0x10) | MODE 16-bit (0x0C) | bus clock
@ 60 MHz bus / 8 = 7.5 MHz ADC clock, inside the 16-bit mode limit.
.equ ADC_CFG1_VAL,  0x7C
@ SC3 = AVGE (0x04) | AVGS 16 samples (0x02): the ADC averages 16 readings per
@ result in hardware, smoothing out noise.
.equ ADC_SC3_VAL,   0x06

@ FlexTimer 0 - servo PWM
.equ FTM0_BASE,     0x40038000
.equ FTM_SC,        0x00            @ status and control: clock source, prescaler
.equ FTM_CNT,       0x04            @ counter
.equ FTM_MOD,       0x08            @ modulo: counter wraps after this value
.equ FTM_C0V,       0x10            @ channel 0 value; channel n is at 0x10 + 8*n
.equ FTM_C1SC,      0x14            @ channel 1 status and control
.equ FTM_C2SC,      0x1C            @ channel 2 status and control
.equ FTM_CNTIN,     0x4C            @ counter initial value
@ 60 MHz / 64 = 937,500 counts per second; 20 ms period = 18,750 counts.
.equ FTM_MOD_VAL,   18749           @ 18750 - 1
.equ FTM_SC_START,  0x0E            @ CLKS = system clock (0x08) | PS = /64 (0x06)
.equ FTM_CnSC_EPWM, 0x28            @ MSB (0x20) | ELSB (0x08) = edge-aligned, high-true pulse
.equ SERVO_CENTRE,  1406            @ 1.5 ms * 937.5 counts/ms = servo centre

@ Periodic Interrupt Timer
.equ PIT_BASE,      0x40037000
.equ PIT_MCR,       0x000           @ module control: MDIS (bit 1), FRZ (bit 0)
.equ PIT_LDVAL0,    0x100           @ channel 0 load value (period)
.equ PIT_TCTRL0,    0x108           @ channel 0 control: TIE (bit 1), TEN (bit 0)
.equ PIT_TFLG0,     0x10C           @ channel 0 flag: write 1 to clear TIF

@ Used for initializing the button_init and button_pressed
.equ PORTC_PCR6,      0x4004B018    @ pin control register for PTC6 (SW2)
.equ GPIOC_PDIR,      0x400FF090    @ GPIOC data input register
.equ GPIOC_PDDR,      0x400FF094    @ GPIOC data direction register
.equ PCR_GPIO_PULLUP, 0x103         @ MUX = ALT1 (GPIO) | PE | PS = pull-up on
.equ SW2_BIT,         (1<<6)        @ PTC6


@ Used for initializing the uart_getc_nb and keyboard key press
.equ UART0_BASE, 0x4006A000         @ UART0 = the OpenSDA USB serial port
.equ UART_S1,    0x04               @ status register 1
.equ UART_D,     0x07               @ data register (one byte)
.equ UART_RDRF,  0x20               @ S1 bit 5: receive data register full

@ -----------------------------------------------------------------------------
@ The order here sets the order of the output array (TL, TR, BL, BR).
@ -----------------------------------------------------------------------------
.section .rodata
.align 2
sensor_table:
    .word ADC0_BASE, 12             @ TL -> A0 -> PTB2  -> ADC0_SE12
    .word ADC0_BASE, 13             @ TR -> A1 -> PTB3  -> ADC0_SE13
    .word ADC1_BASE, 14             @ BL -> A2 -> PTB10 -> ADC1_SE14
    .word ADC1_BASE, 15             @ BR -> A3 -> PTB11 -> ADC1_SE15

.text                               @ put code in the code section

@ =============================================================================
@ void hw_init(void)
@
@ Purpose: one-time hardware setup, called from main() before the loop starts.
@ Steps:   1. turn on the clock gates, 2. route the pins,
@          3. configure both ADCs, 4. start FTM0 producing 50 Hz PWM.
@ Uses:    r0-r2 as scratch, calls adc_config and ftm0_config.
@ =============================================================================
.global hw_init
.type hw_init, %function
hw_init:
    push    {r4, lr}                @ save LR because we call other functions

    @ --- 1. Clock gates (read-modify-write) ---
    ldr     r1, =SIM_SCGC3          @ ADC1 clock
    ldr     r0, [r1]                @ read current value
    orr     r0, r0, #(1<<27)        @ set ADC1 bit
    str     r0, [r1]                @ write it back

    ldr     r1, =SIM_SCGC5          @ port clocks
    ldr     r0, [r1]
    orr     r0, r0, #(1<<10)        @ PORTB (sensor pins PTB2, 3, 10, 11)
    orr     r0, r0, #(1<<11)        @ PORTC (servo pins PTC2, 3)
    str     r0, [r1]

    ldr     r1, =SIM_SCGC6          @ PIT, FTM0, ADC0 clocks
    ldr     r0, [r1]
    ldr     r2, =((1<<23) | (1<<24) | (1<<27))
    orr     r0, r0, r2
    str     r0, [r1]

    @ --- 2. Pin multiplexing ---
    @ Sensor pins: ALT0 = analog input to the ADC.
    ldr     r1, =PORTB_BASE
    mov     r0, #PCR_MUX_ALT0
    str     r0, [r1, #(4*2)]        @ PORTB_PCR2  (A0)
    str     r0, [r1, #(4*3)]        @ PORTB_PCR3  (A1)
    str     r0, [r1, #(4*10)]       @ PORTB_PCR10 (A2)
    str     r0, [r1, #(4*11)]       @ PORTB_PCR11 (A3)

    @ Servo pins: ALT4 connects the pin to an FTM0 channel output.
    ldr     r1, =PORTC_BASE
    mov     r0, #PCR_MUX_ALT4
    str     r0, [r1, #(4*2)]        @ PORTC_PCR2 -> FTM0_CH1 (D6, pan)
    str     r0, [r1, #(4*3)]        @ PORTC_PCR3 -> FTM0_CH2 (D7, tilt)

    @ --- 3. ADCs: same settings for both modules ---
    ldr     r0, =ADC0_BASE          @ argument: which ADC to set up
    bl      adc_config
    ldr     r0, =ADC1_BASE
    bl      adc_config

    @ --- 4. Servo PWM ---
    bl      ftm0_config

    pop     {r4, pc}                @ restore and return to main()

@ -----------------------------------------------------------------------------
@ adc_config (internal helper, not called from C)
@ Input: r0 = ADC module base address (ADC0_BASE or ADC1_BASE)
@ Sets 16-bit single-ended mode, software trigger, 16-sample hardware average.
@ -----------------------------------------------------------------------------
.type adc_config, %function
adc_config:
    mov     r1, #ADC_CFG1_VAL
    str     r1, [r0, #ADC_CFG1]     @ clock /8, long sample, 16-bit
    mov     r1, #0
    str     r1, [r0, #ADC_CFG2]     @ default channel mux, default sample time
    str     r1, [r0, #ADC_SC2]      @ software trigger, VREFH/VREFL reference
    mov     r1, #ADC_SC3_VAL
    str     r1, [r0, #ADC_SC3]      @ hardware averaging on, 16 samples
    bx      lr

@ -----------------------------------------------------------------------------
@ ftm0_config (internal helper, not called from C)
@ Sets FTM0 to a 20 ms (50 Hz) period with channels 1 and 2 as edge-aligned
@ PWM outputs, both starting at 1.5 ms (servo centre), then starts the counter.
@ -----------------------------------------------------------------------------
.type ftm0_config, %function
ftm0_config:
    ldr     r0, =FTM0_BASE
    mov     r1, #0
    str     r1, [r0, #FTM_SC]       @ stop the counter while configuring
    str     r1, [r0, #FTM_CNTIN]    @ count from 0
    str     r1, [r0, #FTM_CNT]      @ any write resets the counter to CNTIN
    movw    r1, #FTM_MOD_VAL
    str     r1, [r0, #FTM_MOD]      @ period = 18750 counts = 20 ms

    mov     r1, #FTM_CnSC_EPWM
    str     r1, [r0, #FTM_C1SC]     @ channel 1 (pan) = PWM
    str     r1, [r0, #FTM_C2SC]     @ channel 2 (tilt) = PWM

    movw    r1, #SERVO_CENTRE
    str     r1, [r0, #(FTM_C0V + 8*1)]  @ C1V = 1.5 ms
    str     r1, [r0, #(FTM_C0V + 8*2)]  @ C2V = 1.5 ms

    mov     r1, #FTM_SC_START
    str     r1, [r0, #FTM_SC]       @ select clock and prescaler: counter runs
    bx      lr

@ =============================================================================
@ void read_sensors(uint32_t out[4])
@
@ Purpose: sample all four photoresistors once per control-loop tick.
@ Input:   r0 = pointer to a 4-word array in RAM
@ Output:  out[0..3] = raw 16-bit ADC results in TL, TR, BL, BR order
@ Method:  walks sensor_table with post-indexed loads, starts each 
@          conversion by writing the channel number to SC1A, then
@          polls COCO until it is done.
@ Note:    polling is blocking but short (well under the 20 ms tick).
@ =============================================================================
.global read_sensors
.type read_sensors, %function
read_sensors:
    push    {r4, r5, r6, lr}        @ r4, r5 are callee-saved (even count keeps SP 8-byte aligned)
    ldr     r4, =sensor_table       @ r4 walks the lookup table
    mov     r5, #4                  @ r5 = sensors left to read

read_next:
    ldr     r1, [r4], #4            @ r1 = ADC base address, advance pointer
    ldr     r2, [r4], #4            @ r2 = channel number,   advance pointer
    str     r2, [r1, #ADC_SC1A]     @ writing SC1A starts a conversion

wait_coco:
    ldr     r3, [r1, #ADC_SC1A]     @ read status
    tst     r3, #ADC_COCO           @ conversion complete?
    beq     wait_coco               @ not yet: keep polling

    ldr     r3, [r1, #ADC_RA]       @ read result (this also clears COCO)
    str     r3, [r0], #4            @ out[i] = result, advance output pointer
    subs    r5, r5, #1              @ one fewer sensor left (sets Z flag)
    bne     read_next               @ loop until all four are read

    pop     {r4, r5, r6, pc}

@ =============================================================================
@ void servo_write(uint32_t channel, uint32_t ticks)
@
@ Purpose: set a servo's pulse width. The FTM latches the new value at the
@          end of the current 20 ms period, so there are no glitches.
@ Input:   r0 = FTM0 channel number (1 = pan, 2 = tilt)
@          r1 = pulse width in FTM counts (from angleToTicks)
@ Method:  CnV address = FTM0_BASE + 0x10 + 8 * channel
@ =============================================================================
.global servo_write
.type servo_write, %function
servo_write:
    cmp     r0, #7                  @ FTM0 has channels 0-7 only
    bhi     servo_write_done        @ ignore an invalid channel number
    ldr     r2, =(FTM0_BASE + FTM_C0V)
    add     r2, r2, r0, lsl #3      @ r2 += channel * 8
    str     r1, [r2]                @ CnV = ticks
servo_write_done:
    bx      lr

@ =============================================================================
@ void pit_start(uint32_t ldval)
@
@ Purpose: start the periodic tick that paces the tracking loop.
@ Input:   r0 = load value = (bus clock / tick rate) - 1
@ Note:    the NVIC side (NVIC_EnableIRQ(PIT0_IRQn)) is done in C.
@ =============================================================================
.global pit_start
.type pit_start, %function
pit_start:
    ldr     r1, =PIT_BASE
    mov     r2, #0x01               @ MDIS = 0 (module on), FRZ = 1 (pause in debugger)
    str     r2, [r1, #PIT_MCR]      @ must be written before the channel registers
    str     r0, [r1, #PIT_LDVAL0]   @ tick period
    mov     r2, #0x01
    str     r2, [r1, #PIT_TFLG0]    @ clear any stale flag
    mov     r2, #0x03               @ TIE (interrupt enable) | TEN (timer enable)
    str     r2, [r1, #PIT_TCTRL0]
    bx      lr

@ =============================================================================
@ void pit_clear_flag(void)
@
@ Purpose: acknowledge the PIT channel 0 interrupt. Call it first thing in
@          PIT0_IRQHandler.
@ Note:    DSB makes sure the write reaches the peripheral before the ISR
@          returns; otherwise the interrupt can fire a second time.
@ =============================================================================
.global pit_clear_flag
.type pit_clear_flag, %function
pit_clear_flag:
    ldr     r1, =(PIT_BASE + PIT_TFLG0)
    mov     r0, #0x01               @ write 1 to clear TIF
    str     r0, [r1]
    dsb                             @ wait for the write to complete
    bx      lr


@ =============================================================================
@ void button_init(void)
@
@ Purpose: to make PTC6 a GPIO input with pull-up.
@ Call after hw_init(), which turns on the PORTC clock.
@ =============================================================================

.global button_init
.type button_init, %function
button_init:
    ldr     r1, =PORTC_PCR6
    movw    r0, #PCR_GPIO_PULLUP
    str     r0, [r1]                @ route PTC6 to GPIO, enable pull-up
    ldr     r1, =GPIOC_PDDR
    ldr     r0, [r1]
    bic     r0, r0, #SW2_BIT        @ clear bit 6 = input
    str     r0, [r1]
    bx      lr

@ =============================================================================
@ uint32_t button_pressed(void)
@
@ Purpose: to return 1 while SW2 is held, else 0.
@ SW2 pulls the pin LOW when pressed.
@ =============================================================================

.global button_pressed
.type button_pressed, %function
button_pressed:
    ldr     r1, =GPIOC_PDIR
    ldr     r0, [r1]                @ read all port C input pins
    tst     r0, #SW2_BIT            @ is bit 6 low?
    ite     eq
    moveq   r0, #1                  @ low  -> pressed
    movne   r0, #0                  @ high -> released
    bx      lr


@ =============================================================================
@ int32_t uart_getc_nb(void)
@
@ Purpose: Returns the next received byte (0-255), or -1 if nothing has arrived.
@
@ =============================================================================

.global uart_getc_nb
.type uart_getc_nb, %function
uart_getc_nb:
    ldr     r1, =UART0_BASE
    ldrb    r2, [r1, #UART_S1]      @ read status
    tst     r2, #UART_RDRF          @ has a byte arrived?
    beq     uart_no_data            @ no: return -1
    ldrb    r0, [r1, #UART_D]       @ yes: return the byte
    bx      lr
uart_no_data:
    mov     r0, #-1
    bx      lr

.end
