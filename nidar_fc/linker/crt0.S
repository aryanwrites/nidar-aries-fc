/* ============================================================================
 * crt0.S - Bare-metal startup assembly (runs first on CPU reset/boot).
 * Sets up the global pointer (gp) and stack pointer (sp), initializes .data,
 * zeroes .bss (uninitialized globals), and then jumps to C main().
 * ============================================================================ */

.section .init          /* Placed at the very start of memory by the linker script */
.globl _start
.type _start, @function

_start:
    la gp, _gp          /* Load global pointer used for fast small-data access */
    la sp, _sp          /* Load top-of-stack pointer for C function calls */

    /* Copy initialized global variables (.data) if stored separately from RAM */
    la a0, _data_lma
    la a1, _data
    la a2, _edata
    beq a0, a1, 2f
    bgeu a1, a2, 2f
1:
    lw t0, 0(a0)
    sw t0, 0(a1)
    addi a0, a0, 4
    addi a1, a1, 4
    bltu a1, a2, 1b
2:

    /* Zero out uninitialized global/static variables (.bss) */
    la a0, __bss_start
    la a1, _end
    bgeu a0, a1, 4f
3:
    sw zero, 0(a0)
    addi a0, a0, 4
    bltu a0, a1, 3b
4:

    call main           /* Enter flight controller C firmware */
5:
    j 5b                /* Trap here if main() ever returns */
