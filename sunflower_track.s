.syntax unified             @ unified syntax used
.cpu cortex-m4              @ cpu is cortex-m4
.thumb                      @ use thumb encoding

@ constants
.equ DARK_THRESHOLD, 4000   @ if TL + TR + BL + BR <= 4000, then there is no light
.equ DEADBAND,       40     @ to avoid servo jitter
.equ STEP,           1      @ degrees moved per tick
.equ ANGLE_MIN,      20     @ min angle
.equ ANGLE_MAX,      160	@ max angle
.equ ANGLE_RANGE,    180    @ angle cap
.equ PULSE_MIN,      469    @ 0.5 ms in FTM counts (0.5 ms * 937.5 counts/ms) = 0 deg
.equ PULSE_MAX,      2344   @ 2.5 ms in FTM counts (2.5 ms * 937.5 counts/ms) = 180 deg
.equ SCALE,          1000   @ everything is expressed in parts per thousand

.text

/*
r0 points to sensor array
r1 points to output array
err[0] = SCALE * ((TL + BL) - (TR + BR)) / total   (+ = left brighter)
err[1] = SCALE * ((TL + TR) - (BL + BR)) / total   (+ = top brighter)
*/

.global computeErrors
.type computeErrors, %function
computeErrors:
    push    {r4-r8, lr}             @ save registers into stack

	ldr     r2, [r0, #0]			@ r2 = TL
	ldr     r3, [r0, #4]			@ r3 = TR
	ldr     r4, [r0, #8]			@ r4 = BL
	ldr     r5, [r0, #12]			@ r5 = BR

    add     r6, r2, r3              @ r6 = TL + TR
    add     r6, r6, r4              @ r6 + BL
    add     r6, r6, r5              @ r6 + BR = total brightness

    ldr     r7, =DARK_THRESHOLD
    cmp     r6, r7                  @ see if its dark outside
    blo     errorsDark             @ branch if r6 lower than r7

    @ pan error (left col - right col)
    add     r7, r2, r4              @ r7 = TL + BL
    add     r8, r3, r5              @ r8 = TR + BR
    sub     r7, r7, r8              @ r7 = left - right, signed
    movw    r8, #SCALE
    mul     r7, r7, r8              @ scale up first so that divide keeps precision
    sdiv    r7, r7, r6              @ signed divide by total
    str     r7, [r1, #0]            @ err[0]is pan error in the array

    @ tilt error (top row - bottom row)
    add     r7, r2, r3              @ r7 = TL + TR
    add     r8, r4, r5              @ r8 = BL + BR
    sub     r7, r7, r8              @ r7 = top - bottom, signed
    movw    r8, #SCALE
    mul     r7, r7, r8
    sdiv    r7, r7, r6
    str     r7, [r1, #4]            @ err[1] is tilt error in the array
    b       errorsDone

errorsDark:
    mov     r7, #0
    str     r7, [r1, #0]            @ sets pan error to 0, no movement needed
    str     r7, [r1, #4]            @ sets tilt error to 0, "

errorsDone:
    mov     r0, r6                  @ return total brightness
    pop     {r4-r8, pc}				@ restore and return registers


.global updateAngle
.type updateAngle, %function
updateAngle:
    cmp     r1, #DEADBAND           @ signed compare against +deadband
    ble     checkNegative           @ if err <= +deadband, go to checkNegative
    add     r0, r0, #STEP           @ if err > 40, angle increases by 1 step
    b       angleBounds

checkNegative:
    cmp     r1, #-DEADBAND          @ compares err with -deadband
    bge     angleBounds             @ if err >= -deadband, go to angleBounds
    sub     r0, r0, #STEP           @ if err < -40, angle decreases by 1

angleBounds:
    cmp     r0, #ANGLE_MIN          @ signed compares, cannot move past min
    it      lt
    movlt   r0, #ANGLE_MIN          @ if less than min, move up to min
    cmp     r0, #ANGLE_MAX
    it      gt
    movgt   r0, #ANGLE_MAX          @ if more than max, move down to max
    bx      lr

/*
r0 = angle in degrees (anything above 180 is treated as 180)
Formula: r0 = PULSE_MIN + angle * (PULSE_MAX - PULSE_MIN) / ANGLE_RANGE
*/
.global angleToTicks
.type angleToTicks, %function
angleToTicks:
    cmp     r0, #ANGLE_RANGE        @ unsigned compare
    it      hi
    movhi   r0, #ANGLE_RANGE        @ cap at 180 degrees

    movw    r1, #(PULSE_MAX - PULSE_MIN)
    mul     r0, r0, r1              @ angle * pulse span
    mov     r1, #ANGLE_RANGE
    udiv    r0, r0, r1              @ / by 180
    movw    r1, #PULSE_MIN
    add     r0, r0, r1              @ + offset for 0 degrees
    bx      lr

.end
