.syntax unified             @ unified syntax used
.cpu cortex-m4              @ cpu is cortex-m4
.thumb                      @ use thumb encoding

.text                       @ put code in the code section

.global setup               @ declare as a global variable
.type setup, %function      @ set to function type


setup:
    ldr r1, =0x40048038     @ System Clock Gate Control Register 5 (SIM_SCGC5)
    ldr r0, [r1]            @ read current register value
    orr r0, r0, #(1<<10)    @ set bit 10 of R0 to 1, makes red pin usable
    orr r0, r0, #(1<<13)	@ enable clock for port E (bit 13), for green led
    str r0, [r1]            @ apply the new settings

    ldr r1, =0x4004A058     @ PTB22 Pin Control Register (PORTB_PCR22)
    mov r0, #0x00000100     @ set pin to GPIO mode
    str r0, [r1]            @ apply the new settings

	ldr r1, =0x4004D068		@ PTE26 PCR (porte_PCR26), green led
	mov r0, #0x00000100		@ set pin to GPIO mode
	str r0, [r1]			@ apply the new settings

    ldr r1, =0x400FF054     @ GPIOB Port Data Direction Register (GPIOB_PDDR)
    ldr r0, [r1]			@ read current register value
    ldr r2, =0x00400000		@ set pins 22 as output
    orr r0, r0, r2			@ enable output for red led
    str r0, [r1]			@ apply the new settings

    ldr r1, =0x400FF114		@ GPIOE PDDR
    ldr r0, [r1]			@ read current register value
    ldr r2, =0x04000000		@ set pin 26 as output
    orr r0, r0, r2			@ enable output for green led
    str r0, [r1]			@ apply the new setting

    bx  lr

.global funcLedOn             @ declare as a global variable
.type funcLedOn, %function    @ set to function type

/*
adding support for GREEN and RED LED based on mode.
void funcLedOn(uint32_t manual)
r0 = 0, auto mode:   GREEN on, red off
r0 != 0, manual mode: RED on,   green off
*/

funcLedOn:
    ldr r1, =0x400FF040     @ GPIOB Port Data Output Register (GPIOB_PDOR)
    ldr r2, [r1]            @ read current register value
    ldr r3, =0x00400000     @ pin 22 (red)
    orr r2, r2, r3          @ start with red off (high)

    ldr r3, =0x400FF100     @ GPIOE PDOR
    ldr r12, [r3]           @ read current register value

    cmp r0, #0              @ Checks mode, if r0=0: auto, else: manual
    bne ledManual          @ non-zero = MANUAL

ledAuto:
    bic r12, r12, #(1<<26)  @ clear masked bit, pin 26 low = green on
    b ledWrite

ledManual:
    orr r12, r12, #(1<<26)  @ pin 26 high = green off
    bic r2, r2, #(1<<22)    @ clear masked bit, pin 22 low = red on

ledWrite:
    str r2, [r1]            @ write port B (red) value
    str r12, [r3]           @ write port E (green) value
    bx  lr

.global funcLedOff            @ declare as a global variable
.type funcLedOff, %function   @ set to function type

funcLedOff:
    ldr r1, =0x400FF040     @ GPIOB Port Data Output Register (GPIOB_PDOR)
    ldr r0, [r1]			@ read current register value
    ldr r2, =0x00400000		@ load mask of pin 22 into R2
    orr r0, r0, r2			@ set red led to high
    str r0, [r1]			@ apply settings

    ldr r1, =0x400FF100		@ GPIOE PDOR
    ldr r0, [r1]			@ read current register value
    ldr r2, =0x04000000		@ load mask of pin 26 into R2
    orr r0, r0, r2			@ set green led to high
    str r0, [r1]			@ apply settings

    bx  lr


.end

