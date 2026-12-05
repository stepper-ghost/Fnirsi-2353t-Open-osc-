#include "openosc/fnirsi/stack_probe.h"

.syntax unified
.cpu cortex-m4
.thumb

.section .isr_vector,"a",%progbits
.word _estack
.word Reset_Handler
.rept 13
.word Default_Handler
.endr
.word SysTick_Handler
.rept 9
.word Default_Handler
.endr
.word EXINT3_IRQHandler
.rept 9
.word Default_Handler
.endr
.word openosc_fnirsi_usb_irq /* USB high priority */
.word openosc_fnirsi_usb_irq /* USB low priority */
.rept 17
.word Default_Handler
.endr
.word USART2_IRQHandler
.rept 3
.word Default_Handler
.endr
.word openosc_fnirsi_usb_irq /* USB wakeup */
.rept 53
.word Default_Handler
.endr

.section .text.Reset_Handler,"ax",%progbits
.global Reset_Handler
.thumb_func
Reset_Handler:
    cpsid i
    ldr sp, =_estack
    bl openosc_fnirsi_early_power_hold

    /* No live stack frames here. Measure subsequent stack writes, including interrupts. */
    ldr r0, =_stack_probe_bottom
    ldr r1, =_estack
    ldr r2, =OPENOSC_FNIRSI_STACK_FILL
.Lfill_stack:
    str r2, [r0], #4
    cmp r0, r1
    blo .Lfill_stack

    /* Mask and clear interrupts left by the factory USB updater. */
    ldr r0, =0xE000E010
    movs r1, #0
    str r1, [r0]
    ldr r0, =0xE000ED04
    ldr r1, =0x0A000000
    str r1, [r0]
    ldr r0, =0xE000E180
    ldr r2, =0xE000E280
    movs r1, #0
    mvns r1, r1
    str r1, [r0]
    str r1, [r0, #4]
    str r1, [r0, #8]
    str r1, [r2]
    str r1, [r2, #4]
    str r1, [r2, #8]

    /* Install the guest vectors and turn on the Cortex-M4F floating-point unit. */
    ldr r0, =0xE000ED08
    ldr r1, =0x08007000
    str r1, [r0]
    ldr r0, =0xE000ED88
    ldr r1, [r0]
    orr r1, r1, #0x00F00000
    str r1, [r0]
    dsb
    isb

    ldr r0, =_sidata
    ldr r1, =_sdata
    ldr r2, =_edata
1:  cmp r1, r2
    bhs 2f
    ldr r3, [r0], #4
    str r3, [r1], #4
    b 1b
2:  ldr r1, =_sbss
    ldr r2, =_ebss
    movs r3, #0
3:  cmp r1, r2
    bhs 4f
    str r3, [r1], #4
    b 3b
4:  bl __libc_init_array
    cpsie i
    bl main
    b Default_Handler

.thumb_func
Default_Handler:
    cpsid i
5:  wfi
    b 5b
