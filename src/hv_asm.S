/* spDx-License-Identifier: MIT */

#include "exception.h"
#include "cpu_regs.h"

.macro gexit
    .long 0x00201400
.endm

.extern _v_sp0_sync
.extern _v_sp0_irq
.extern _v_sp0_fiq
.extern _v_sp0_serr
.extern hv_exc_sync
.extern hv_exc_irq
.extern hv_exc_fiq
.extern hv_exc_serr
.extern hv_sptm_exc_genter

.align 11
.globl _hv_vectors_start
_hv_vectors_start:

    /* EL2 with SP_EL0 */
    mov x9, '0'
    b cpu_reset
    .align 7
    mov x9, '1'
    b exc_unk
    .align 7
    mov x9, '2'
    b exc_unk
    .align 7
    mov x9, '3'
    b exc_unk
    .align 7

    /* EL2 with SP_EL2 */
    b _v_sp0_sync
    .align 7
    b _v_sp0_irq
    .align 7
    b _v_sp0_fiq
    .align 7
    b _v_sp0_serr
    .align 7

    /* EL1/0 64-bit */
    b _v_hv_sync
    .align 7
    b _v_hv_irq
    .align 7
    b _v_hv_fiq
    .align 7
    b _v_hv_serr
    .align 7

    /* EL1/0 32-bit */
    mov x9, 'p'
    b exc_unk
    .align 7
    mov x9, 'q'
    b exc_unk
    .align 7
    mov x9, 'r'
    b exc_unk
    .align 7
    mov x9, 's'
    b exc_unk
    .align 7

.globl _hv_entry
.type _hv_entry, @function
_hv_entry:
    stp x28, x29, [sp, #-16]!
    stp x26, x27, [sp, #-16]!
    stp x24, x25, [sp, #-16]!
    stp x22, x23, [sp, #-16]!
    stp x20, x21, [sp, #-16]!
    stp x18, x19, [sp, #-16]!
    stp x16, x17, [sp, #-16]!
    stp x14, x15, [sp, #-16]!
    stp x12, x13, [sp, #-16]!
    stp x10, x11, [sp, #-16]!
    stp x8, x9, [sp, #-16]!
    stp x6, x7, [sp, #-16]!
    stp x4, x5, [sp, #-16]!
    stp x2, x3, [sp, #-16]!
    stp x0, x1, [sp, #-16]!

    dsb sy
    isb

    mov x0, sp
    ret

.globl _hv_return
.type _hv_return, @function
_hv_return:
    ldp x0, x1, [sp], #16
    ldp x2, x3, [sp], #16
    ldp x4, x5, [sp], #16
    ldp x6, x7, [sp], #16
    ldp x8, x9, [sp], #16
    ldp x10, x11, [sp], #16
    ldp x12, x13, [sp], #16
    ldp x14, x15, [sp], #16
    ldp x16, x17, [sp], #16
    ldp x18, x19, [sp], #16
    ldp x20, x21, [sp], #16
    ldp x22, x23, [sp], #16
    ldp x24, x25, [sp], #16
    ldp x26, x27, [sp], #16
    ldp x28, x29, [sp], #16
    ldr x30, [sp], #16

    add sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)

    eret

.globl _v_hv_sync
.type _v_hv_sync, @function
_v_hv_sync:
    msr pan, #0
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _hv_entry
    mov x1, #0
    bl hv_exc_sync

    b _hv_return

.globl _v_hv_irq
.type _v_hv_irq, @function
_v_hv_irq:
    msr pan, #0
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _hv_entry
    bl hv_exc_irq

    b _hv_return

.globl _v_hv_fiq
.type _v_hv_fiq, @function
_v_hv_fiq:
    msr pan, #0
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _hv_entry
    bl hv_exc_fiq

    b _hv_return

.globl _v_hv_serr
.type _v_hv_serr, @function
_v_hv_serr:
    msr pan, #0
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _hv_entry
    bl hv_exc_serr

    b _hv_return

.extern hv_saved_sp

.globl hv_enter_guest
.type hv_enter_guest, @function
hv_enter_guest:
    stp x29, x30, [sp, #-16]!
    stp x27, x28, [sp, #-16]!
    stp x25, x26, [sp, #-16]!
    stp x23, x24, [sp, #-16]!
    stp x21, x22, [sp, #-16]!
    stp x19, x20, [sp, #-16]!
    str x18, [sp, #-16]!

    mrs x7, tpidr_el2
    ldr x6, =hv_saved_sp
    mov x5, sp
    str x5, [x6, x7, LSL #3]

    mrs x5, daif
    // XNU requires all exceptions, including debug, masked on kernel entry.
    mov x6, #0x3c5 // D | A | I | F | EL1h
    orr x5, x5, x6
    msr spsr_el2, x5

    msr elr_el2, x4
    mov x5, #0
    msr sp_el0, x5
    msr sp_el1, x5

    eret

.globl hv_exit_guest
.type hv_exit_guest, @function
hv_exit_guest:
    mrs x7, tpidr_el2
    ldr x6, =hv_saved_sp
    ldr x5, [x6, x7, LSL #3]
    mov sp, x5

    ldr x18, [sp], #16
    ldp x19, x20, [sp], #16
    ldp x21, x22, [sp], #16
    ldp x23, x24, [sp], #16
    ldp x25, x26, [sp], #16
    ldp x27, x28, [sp], #16
    ldp x29, x30, [sp], #16

    ret

/*
 * Guarded GL2 vector table (VBAR_GL2 / VBAR_GL1 under VHE in GL2).
 * Preserves and exposes ASPSR_GL2 across lower-EL traps so exceptions from
 * physical GL1/GL0 (SPTM, cL4, TXM, Exclave apps) return cleanly to GL1/GL0
 * and domain transitions can toggle the target Guarded (G) bit.
 */
.align 11
.globl _hv_gl2_vectors_start
_hv_gl2_vectors_start:
    /* GL2 with SP_EL0 */
    mov x9, 'G'
    b exc_unk
    .align 7
    mov x9, 'H'
    b exc_unk
    .align 7
    mov x9, 'I'
    b exc_unk
    .align 7
    mov x9, 'J'
    b exc_unk
    .align 7

    /* GL2 with SP_GL2 */
    b _v_sp0_sync
    .align 7
    b _v_sp0_irq
    .align 7
    b _v_sp0_fiq
    .align 7
    b _v_sp0_serr
    .align 7

    /* Lower EL (EL1/GL1/EL0/GL0) 64-bit */
    b _v_hv_gl2_sync
    .align 7
    b _v_hv_gl2_irq
    .align 7
    b _v_hv_gl2_fiq
    .align 7
    b _v_hv_gl2_serr
    .align 7

    /* Lower EL 32-bit */
    mov x9, 'P'
    b exc_unk
    .align 7
    mov x9, 'Q'
    b exc_unk
    .align 7
    mov x9, 'R'
    b exc_unk
    .align 7
    mov x9, 'S'
    b exc_unk
    .align 7

_v_hv_gl2_sync:
    msr pan, #0
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _hv_entry
    sub sp, sp, #16
    mrs x2, SYS_IMP_APL_ASPSR_GL1
    str x2, [sp]
    mov x1, sp
    bl hv_exc_sync
    ldr x2, [sp]
    add sp, sp, #16
    b _v_hv_gl2_return

_v_hv_gl2_irq:
    msr pan, #0
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _hv_entry
    sub sp, sp, #16
    mrs x2, SYS_IMP_APL_ASPSR_GL1
    str x2, [sp]
    bl hv_exc_irq
    ldr x2, [sp]
    add sp, sp, #16
    b _v_hv_gl2_return

_v_hv_gl2_fiq:
    msr pan, #0
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _hv_entry
    sub sp, sp, #16
    mrs x2, SYS_IMP_APL_ASPSR_GL1
    str x2, [sp]
    bl hv_exc_fiq
    ldr x2, [sp]
    add sp, sp, #16
    b _v_hv_gl2_return

_v_hv_gl2_serr:
    msr pan, #0
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _hv_entry
    sub sp, sp, #16
    mrs x2, SYS_IMP_APL_ASPSR_GL1
    str x2, [sp]
    bl hv_exc_serr
    ldr x2, [sp]
    add sp, sp, #16
    /* fall through to _v_hv_gl2_return */

/*
 * Return epilogue for Host GL2 lower-EL vectors.
 *  - If bit 0 (GXF_STATUS_GUARDED) of x2 is set: restore ASPSR_GL2 and ERET
 *    from Host GL2 directly back to guarded GL1/GL0.
 *  - If bit 0 of x2 is clear: drop from Host GL2 -> unguarded Host EL2 via
 *    gexit first so the final ERET executes from EL2 (guaranteeing G=0).
 */
_v_hv_gl2_return:
    tbnz x2, #0, 1f

    mrs x4, SYS_IMP_APL_ELR_GL1
    mrs x5, SYS_IMP_APL_SPSR_GL1
    msr elr_el2, x4
    msr spsr_el2, x5
    mov x3, sp
    add sp, sp, #SIZEOF_EXC_INFO
    adr x4, 2f
    mov x5, #0x3c9
    msr SYS_IMP_APL_ELR_GL1, x4
    msr SYS_IMP_APL_SPSR_GL1, x5
    msr SYS_IMP_APL_ASPSR_GL1, xzr
    isb
    gexit
2:
    ldp x0, x1, [x3, #0]
    ldr x2, [x3, #16]
    ldp x4, x5, [x3, #32]
    ldp x6, x7, [x3, #48]
    ldp x8, x9, [x3, #64]
    ldp x10, x11, [x3, #80]
    ldp x12, x13, [x3, #96]
    ldp x14, x15, [x3, #112]
    ldp x16, x17, [x3, #128]
    ldp x18, x19, [x3, #144]
    ldp x20, x21, [x3, #160]
    ldp x22, x23, [x3, #176]
    ldp x24, x25, [x3, #192]
    ldp x26, x27, [x3, #208]
    ldp x28, x29, [x3, #224]
    ldr x30, [x3, #240]
    ldr x3, [x3, #24]
    eret

1:
    msr SYS_IMP_APL_ASPSR_GL1, x2
    isb
    b _hv_return

/*
 * Dual-purpose GXF_ENTRY_EL2 handler:
 *  - If entered from EL2 (SPSR_GL2.M[3:2] == 2), serve Graviton's gl2_call().
 *  - If entered from lower EL (e.g. cL4 calling SPTM via genter), save guest
 *    context and dispatch hv_sptm_exc_genter().
 */
.globl _hv_genter_entry
.type _hv_genter_entry, @function
_hv_genter_entry:
    stp x9, x10, [sp, #-16]!
    mrs x9, SYS_IMP_APL_SPSR_GL1
    ubfx x10, x9, #2, #2
    cmp x10, #2
    ldp x9, x10, [sp], #16
    bne _hv_genter_from_guest

    /* Host gl2_call(func=x0, a=x1, b=x2, c=x3, d=x4) */
    stp x29, x30, [sp, #-16]!
    stp x23, x24, [sp, #-16]!
    stp x21, x22, [sp, #-16]!
    stp x19, x20, [sp, #-16]!

    mrs x20, SYS_IMP_APL_SPSR_GL1
    mrs x21, SYS_IMP_APL_ASPSR_GL1
    mrs x22, SYS_IMP_APL_ESR_GL1
    mrs x23, SYS_IMP_APL_ELR_GL1
    mrs x24, SYS_IMP_APL_FAR_GL1

    mov x5, x0
    mov x0, x1
    mov x1, x2
    mov x2, x3
    mov x3, x4
    blr x5

    msr SYS_IMP_APL_SPSR_GL1, x20
    msr SYS_IMP_APL_ASPSR_GL1, x21
    msr SYS_IMP_APL_ESR_GL1, x22
    msr SYS_IMP_APL_ELR_GL1, x23
    msr SYS_IMP_APL_FAR_GL1, x24

    ldp x19, x20, [sp], #16
    ldp x21, x22, [sp], #16
    ldp x23, x24, [sp], #16
    ldp x29, x30, [sp], #16
    isb
    gexit

_hv_genter_from_guest:
    msr pan, #0
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _hv_entry
    sub sp, sp, #16
    mrs x2, SYS_IMP_APL_ASPSR_GL1
    str x2, [sp]
    mov x1, sp
    bl hv_sptm_exc_genter
    ldr x2, [sp]
    add sp, sp, #16
    msr SYS_IMP_APL_ASPSR_GL1, x2
    isb
    b _hv_return

/*
 * Install GL2 exception & genter vectors (must be invoked via gl2_call()).
 * x0 = vbar_gl2, x1 = genter_el2, x2 = abort_el2
 */
.globl hv_install_gl2_vectors
.type hv_install_gl2_vectors, @function
hv_install_gl2_vectors:
    msr SYS_IMP_APL_VBAR_GL1, x0
    msr SYS_IMP_APL_GXF_ENTER_EL1, x1
    msr SYS_IMP_APL_GXF_ABORT_EL1, x2
    isb
    ret

/*
 * Drop from Host GL2 back to unguarded Host EL2, preserving callee-saved regs
 * and stack pointer.
 */
.globl hv_leave_gl2
.type hv_leave_gl2, @function
hv_leave_gl2:
    mov x9, sp
    adr x10, 1f
    mov x11, #0x3c9
    msr SYS_IMP_APL_ELR_GL1, x10
    msr SYS_IMP_APL_SPSR_GL1, x11
    msr SYS_IMP_APL_ASPSR_GL1, xzr
    isb
    gexit
1:
    mov sp, x9
    ret
