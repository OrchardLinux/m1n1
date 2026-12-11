/* SPDX-License-Identifier: MIT */

/*
 * Entry from the 32-bit iBoot, which starts m1n1 as its kernel: ARM state,
 * MMU and caches off, r0 = boot arguments (physical). m1n1 is linked at 0
 * and runs wherever iBoot put it.
 */

.syntax unified
.arm

.section .init, "ax"

.globl _start
.type _start, %function
_start:
    cpsid   aif, #0x13          @ SVC, IRQ/FIQ/abort masked
    mov     r8, r0              @ boot arguments

#if defined(A32_EARLY_WDT_SECS) && A32_EARLY_WDT_SECS > 0
    /*
     * Arm the watchdog before anything that can hang, with iBoot's own
     * wdt_enable() sequence (iBEC n42 12H321 @ 0xbff01bb4). It counts at
     * 24 MHz; the proxy disarms it once the host talks to it, and
     * next_stage_enter hands it over (wdt_handover).
     */
    ldr     r4, .L_wdt_base
    mov     r5, #0
    str     r5, [r4, #0xc]      @ CTRL = 0
    ldr     r6, .L_wdt_ticks
    str     r6, [r4, #0x4]      @ BITE = timeout
    mov     r6, #0x80000000
    str     r6, [r4, #0x0]      @ CUR = 0x80000000
    mov     r6, #0xc
    str     r6, [r4, #0xc]      @ CTRL = enable | reset enable
    str     r5, [r4, #0x0]      @ CUR = 0
    dsb
#endif

    /*
     * iBEC hands over with MMU and caches off but only L1 cleaned; write
     * back what it left in L2 before m1n1 stores anything uncached, as XNU
     * does (see dcache_clean_inv_all_nostack). r8 survives.
     */
    bl      dcache_clean_inv_all_nostack

    /* A word holding a symbol reads as its link address until it is relocated */
    adr     r4, _start
    ldr     r5, .L_start
    sub     r9, r4, r5          @ r9 = where the image really starts

    ldr     r0, .L_stack_bot
    add     sp, r0, r9

#ifdef A32_CRUMB_PHYS
    /* Breadcrumb before anything that can hang; it uses no globals */
    mov     r0, r8
    bl      a32_crumb_entry
#endif

    mov     r0, r9
    ldr     r1, .L_rel_start
    add     r1, r1, r9
    ldr     r2, .L_rel_end
    add     r2, r2, r9
    bl      apply_rel

    mov     r0, r8
    mov     r1, r9
    bl      _start_c
1:  b       1b

.align 2
.L_start:       .word _start
.L_stack_bot:   .word _stack_bot
.L_rel_start:   .word _rel_start
.L_rel_end:     .word _rel_end
#if defined(A32_EARLY_WDT_SECS) && A32_EARLY_WDT_SECS > 0
.L_wdt_base:    .word A32_WDT_BASE
.L_wdt_ticks:   .word (A32_EARLY_WDT_SECS * 24000000)
#endif

.globl reboot
.type reboot, %function
reboot:
    bl      wdt_reboot
1:  b       1b

/*
 * void next_stage_enter(void *entry, u32 r0, u32 r1, u32 r2)
 * Jump to the next stage with the first three argument registers set.
 */
.globl next_stage_enter
.type next_stage_enter, %function
next_stage_enter:
    push    {r0-r3, r4, lr}
    bl      wdt_handover        @ disarm, or re-arm with A32_WDT_LINUX_SECS
    pop     {r0-r3, r4, lr}
    mov     r12, r0
    mov     r0, r1
    mov     r1, r2
    mov     r2, r3
    bx      r12
