/*
 * Panasonic DC-S5M2 (Socionext Milbeaut M20V / sc2006) research machine.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Linux device-tree addresses are from artifacts/ram/s5m2-real.dtb.
 * The V3.7 camera firmware supplies the RTOS peripheral and LCD layouts.
 *
 *   compatible : "socionext,pvc04v-MC8223-2ND", "socionext,sc2006"
 *   CPU        : 4 x arm,cortex-a53, PSCI 0.2 via SMC
 *   RAM        : memory@4,03700000  reg = <0x4 0x03700000 0x0 0x0A000000>
 *   GIC        : arm,gic-v3  dist @ 0xD000000, redist @ 0xD080000
 *   timer      : arm,armv8-timer, PPIs 13/14/11/10 (the classic assignment,
 *                NOT the BSA 26..30 numbers)
 *   console    : serial1 = /soc/usio_uart@e700070  (chosen/stdout-path)
 *   uarts      : 8 x usio_uart @ 0xE700000 + n*0x10, 0x10 bytes each
 *
 * The camera configuration starts Linux and three RTOS cores, with panel,
 * controls, NAND and SD models. The sensor timing and LCD compositing paths
 * are separate from the image processing and encoding engines.
 */

#include "qemu/osdep.h"
#include "s5m2-jpeg.h"
#include <math.h>
#include <sys/mman.h>
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qapi/error.h"
#include "qapi/qmp/qlist.h"
#include "qemu/error-report.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/notify.h"
#include "qemu/units.h"
#include "exec/address-spaces.h"
#include "hw/boards.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "hw/arm/boot.h"
#include "hw/intc/arm_gicv3.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "hw/sd/sd.h"
#include "hw/sd/sdhci.h"
#include "sysemu/blockdev.h"
#include "sysemu/sysemu.h"
#include "sysemu/reset.h"
#include "sysemu/runstate.h"
#include "qemu/timer.h"
#include "chardev/char-fe.h"
#include "ui/console.h"
#include "ui/input.h"
#include "ui/surface.h"
#include "hw/display/edid.h"
#include "target/arm/cpu.h"
#include "target/arm/cpu-qom.h"
#include "target/arm/gtimer.h"
#include <zlib.h>

/* ---- device tree constants -------------------------------------------- */
#define S5M2_PROBE_BASE      0x0E000000ULL
#define S5M2_PROBE_SIZE      0x0A000000ULL   /* 160 MiB 外设区 */
#define S5M2_RAM_BASE        0x403700000ULL   /* memory@4,03700000        */
#define S5M2_RAM_SIZE        0x0A000000ULL    /* 160 MiB                  */
#define S5M2_KERNEL_LOAD     0x403880000ULL   /* ARM64 Image header here  */
/* 低端 RAM：覆盖固件镜像区。DTB 的 memory 节点只描述 0x4_03700000 起的 160 MiB，
 * 但 U-Boot 把 rfs1/rfs2 放在 0x4_012A0000 / 0x4_016A0000，内核的 slram
 * 驱动要能读到它们。真实板子上这块也是物理内存。 */
#define S5M2_RTOS_BASE       0x40F926000ULL   /* storage table entry 0     */
#define S5M2_RTOS_V37_SIZE    0x1A5200
#define S5M2_RTOS_MAILBOX     0x08400200ULL
#define S5M2_SD_BUNDLE_ADDR   0x406000000ULL
#define S5M2_SD_BUNDLE_LIMIT  0x6000000U
#define S5M2_SD_BUNDLE_HEADER 0x200U
/* RTOS 在 MMU 关闭阶段 VA=PA，所以它访问的 0x1_xxx 必须是真内存 */
#define S5M2_RTOS_HIRAM      0x100000000ULL   /* 0x1_00000000：覆盖 RTOS 用到的全部 0x1_xxx */
#define S5M2_RTOS_HIRAM_SIZE 0x20000000ULL   /* 512 MiB */
#define S5M2_RTOS_VA_OFFSET  0x300000000ULL
#define S5M2_RTOS_VAHI       0x10F926000ULL   /* 镜像在 0x1_xxx 里的对应位置 */
#define S5M2_RTOS_ENTRY      0x40F938020ULL   /* b +0x50B70                */
#define S5M2_RTOS_BOOT       0x40F926000ULL   /* 真实启动入口：设 VBAR/SP、
                                               * 清 BSS、发握手、blr 内核   */
/* RTOS 入口的第一条指令是 stp x29,x30,[sp,#-0x20]!，所以调用者必须先给栈。
 * 每个核一块 64 KiB，放在 RTOS 镜像下方（0x4_0F926000 之下）。 */
#define S5M2_RTOS_STACK_BASE 0x40F700000ULL
#define S5M2_RTOS_STACK_SIZE 0x10000ULL
/* 在 TCG 下预先改写 SP（xregs[31] 或 sp_el[]）会让该核停止调度，
 * 所以改用 trampoline：核从这段代码开始，它自己按 MPIDR 算栈再跳原入口。
 *
 *   mrs  x16, MPIDR_EL1
 *   ubfx x16, x16, #0, #2
 *   add  x16, x16, #1
 *   lsl  x16, x16, #16          ; (n+1) * 64 KiB
 *   ldr  x17, =S5M2_RTOS_STACK_BASE
 *   add  x17, x17, x16
 *   mov  sp,  x17
 *   ldr  x16, =S5M2_RTOS_ENTRY
 *   br   x16
 */
#define S5M2_RTOS_TRAMP      0x40F600000ULL
/* L1 页表：项 4-7 把 0x1_xxxxxxxx 映射到 0x4_xxxxxxxx，项 16-19 做恒等映射
 * （trampoline 自己要在 0x4_0F600xxx 继续跑）。1 GB block，AttrIndx 0，
 * AF=1。 */
#define S5M2_RTOS_PT         0x40F500000ULL
#define S5M2_RTOS_PT64       0x40F300000ULL
static const uint64_t s5m2_rtos_pt64[] = {
    0x0000000000000705ULL, 0x0000000020000705ULL, 0x0000000040000705ULL, 0x0000000060000705ULL,
    0x0000000080000705ULL, 0x00000000A0000705ULL, 0x00000000C0000705ULL, 0x00000000E0000705ULL,
    0x0000000400000705ULL, 0x0000000420000705ULL, 0x0000000440000705ULL, 0x0000000460000705ULL,
    0x0000000480000705ULL, 0x00000004A0000705ULL, 0x00000004C0000705ULL, 0x00000004E0000705ULL,
    0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL,
    0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL,
    0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL,
    0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL,
    0x0000000400000705ULL, 0x0000000420000705ULL, 0x0000000440000705ULL, 0x0000000460000705ULL,
    0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL,
    0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL,
    0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL,
    0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL,
    0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL,
    0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL,
    0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL,
};

/* 64 KB 粒度、39 位 VA、起始 level 2 的页表。
 *   索引     = VA[38:26]（13 位，8192 项）
 *   表项覆盖 = 2^26 = 64 MB
 * 必须和 RTOS 自己的 TCR_EL1（TG0=1）保持一致。 */
#define S5M2_PT64_ENTRIES   8192
#define S5M2_PT64_COVER     (1ULL << 26)
#define S5M2_PT64_ATTR      0x705ULL

static void s5m2_build_pt64(uint64_t *pt)
{
    int i;

    for (i = 0; i < S5M2_PT64_ENTRIES; i++) {
        uint64_t va = (uint64_t)i * S5M2_PT64_COVER;
        uint64_t pa;

        if (va < 0x100000000ULL) {
            pa = va;
        } else if (va >= 0x100000000ULL && va < 0x200000000ULL) {
            pa = 0x400000000ULL + (va - 0x100000000ULL);
        } else if (va >= 0x400000000ULL && va < 0x410000000ULL) {
            pa = va;
        } else {
            pt[i] = 0;
            continue;
        }
        pt[i] = ((pa >> 26) << 26) | S5M2_PT64_ATTR;
    }
}

static const uint32_t s5m2_rtos_pt[] = {
    0x00000405, 0x00000000, 0x40000405, 0x00000000, 0x80000405, 0x00000000, 0xC0000405, 0x00000000, 0x00000405, 0x00000004,
    0x40000405, 0x00000004, 0x80000405, 0x00000004, 0xC0000405, 0x00000004, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000405, 0x00000004, 0x40000405, 0x00000004, 0x80000405, 0x00000004, 0xC0000405, 0x00000004,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000,
};
static const uint32_t s5m2_rtos_tramp[] = {
    0xD29E0009, 0xF2A1E9E9, 0xF2C00089, 0xF9000120, 0xD2800000, 0xF2A00600, 0xD5181040, 0xD29E0109,
    0xF2A1E9E9, 0xF2C00089, 0xF9000120, 0xD29FFFE0, 0xF2BFFFE0, 0xD518A200, 0xD29E0209, 0xF2A1E9E9,
    0xF2C00089, 0xF9000120, 0xD286A320, 0xF2A00040, 0xD5182040, 0xD29E0309, 0xF2A1E9E9, 0xF2C00089,
    0xF9000120, 0xD2800000, 0xF2A1EA00, 0xF2C00080, 0xD5182000, 0xD29E0409, 0xF2A1E9E9, 0xF2C00089,
    0xF9000120, 0xD5381000, 0x9241F800, 0x9243F800, 0xB2400000, 0xD5181000, 0xD29E0509, 0xF2A1E9E9,
    0xF2C00089, 0xF9000120, 0xD5033FDF, 0xD29E0609, 0xF2A1E9E9, 0xF2C00089, 0xF9000120, 0xD53800B0,
    0xD3400610, 0x91000610, 0xD370BE10, 0xD2800011, 0xF2A1EE11, 0xF2C00031, 0x8B100231, 0x9100023F,
    0xD29E0709, 0xF2A1E9E9, 0xF2C00089, 0xF9000120, 0x580000D0, 0xD29E0809, 0xF2A1E9E9, 0xF2C00089,
    0xF9000130, 0xD61F0200, 0x0F926000, 0x00000004,
};
/* 可视化帧缓冲：RTOS 直接写这块内存，QEMU 把它显示出来。
 * 放在 0x4_20000000（主 RAM 之外），RTOS 的页表把 0x4_00000000-0x6_00000000
 * 映射成 Normal cached，所以它写得到。 */
#define S5M2_FB_BASE         0x420000000ULL
#define S5M2_FB_WIDTH        800
#define S5M2_FB_HEIGHT       600
#define S5M2_FB_BPP          4
#define S5M2_FB_STRIDE       (S5M2_FB_WIDTH * S5M2_FB_BPP)
#define S5M2_FB_SIZE         ((uint64_t)S5M2_FB_STRIDE * S5M2_FB_HEIGHT)
#define S5M2_LCD_WIDTH       960
#define S5M2_LCD_HEIGHT      640
#define S5M2_LCD_SOURCE_Y    320

#define S5M2_VIDRAM_BASE     0x4C0000000ULL   /* 描述符里的视频缓冲 0x4_C27E0000 */
#define S5M2_VIDRAM_SIZE     0x10000000ULL   /* 256 MB，覆盖 180 MB 视频区 */
#define S5M2_LOWRAM_BASE     0x400000000ULL
#define S5M2_LOWRAM_SIZE     0x03700000ULL    /* 到 0x4_03700000 为止，55 MiB */
#define S5M2_BOOTROM_SIZE    (256 * KiB)
#define S5M2_BOOTROM_MIRROR  0x08000000ULL
/* RTOS 的 L2 表把 0x0..0x0FBC0000 恒等映射，期望 DRAM 就在那里。
 * 我们机器上那段只有 unknown_mmio，所以补两块 DRAM（避开 UART/GIC 窗口）。 */
#define S5M2_RTOS_LODRAM1    0x000100000ULL   /* 0x0_00100000 */
#define S5M2_RTOS_LODRAM1_SZ 0x0C000000ULL    /* 到 0x0_0C100000 */
#define S5M2_RTOS_LODRAM2    0x0D100000ULL
#define S5M2_RTOS_LODRAM2_SZ 0x00050000ULL    /* 到 0xD150000（doorbell 前） */
#define S5M2_RTOS_LODRAM3    0x0D160000ULL    /* doorbell 之后 */
#define S5M2_RTOS_LODRAM3_SZ 0x00EA0000ULL    /* 到 0xE000000 */

#define S5M2_GICD_BASE       0x0D000000ULL
#define S5M2_GICR_BASE       0x0D080000ULL
#define S5M2_GICR_TYPER_LAST BIT(4)
#define S5M2_UART_BASE       0x0E700000ULL
#define S5M2_UART_STRIDE     0x10ULL
#define S5M2_UART_COUNT      8
#define S5M2_UART_IRQ_RX     305              /* e700000 rx = 0x131       */
#define S5M2_UART_IRQ_TX     314              /* e700000 tx = 0x13a       */
#define S5M2_RTOS_UART       4
#define S5M2_MICON_UART      5
#define S5M2_MICON_KEY_COUNT 11
#define S5M2_NUM_SPI         384
#define S5M2_GIC_INTERNAL    32
#define S5M2_NUM_IRQ         (S5M2_GIC_INTERNAL + S5M2_NUM_SPI)
#define S5M2_COMMEM_BASE     0x4AC000000ULL
#define S5M2_RTOS_COUNTER    0x0D140008ULL
#define S5M2_RTOS_COUNTER_HZ 24000000U
#define S5M2_RTOS_TICK_BASE  0x0E0000C0ULL
#define S5M2_APP_TIMER_BASE  0x0E000000ULL
#define S5M2_PERI_TIMER_BASE 0x0E000090ULL
#define S5M2_RTOS_AUX_TIMER  0x0E000130ULL
#define S5M2_APP_TIMER_SPI  215
#define S5M2_PERI_TIMER_SPI 224
#define S5M2_RTOS_TICK_SPI   227
#define S5M2_TICK_RELOAD     BIT(4)
#define S5M2_TICK_IRQ_EN     BIT(3)
#define S5M2_TICK_UNDERFLOW  BIT(2)
#define S5M2_TICK_COUNT_EN   BIT(1)
#define S5M2_TICK_TRIGGER    BIT(0)
#define S5M2_UPDATE_STATUS   0x0df8003cULL

#define S5M2_NAND_BASE        0x19800000ULL
#define S5M2_NAND_CMD_SIZE    0x1100
#define S5M2_NAND_SPI         199
#define S5M2_NAND_CTRL_STATUS 0x118
#define S5M2_NAND_INIT_DONE   BIT(9)
#define S5M2_NAND_LAYOUT      0x424
#define S5M2_NAND_DEVICE_ID   0x808
#define S5M2_NAND_PAGE_SIZE   2048
#define S5M2_NAND_SPARE_SIZE  64
#define S5M2_NAND_RAW_PAGE    (S5M2_NAND_PAGE_SIZE + S5M2_NAND_SPARE_SIZE)
#define S5M2_NAND_BLOCK_PAGES 64
#define S5M2_NAND_PAGES       0x20000
#define S5M2_NAND_RAW_SIZE    ((size_t)S5M2_NAND_PAGES * S5M2_NAND_RAW_PAGE)
#define S5M2_NAND_BUFFER_BASE 0x18000000ULL
#define S5M2_NAND_BUFFER_SIZE 0x10000
#define S5M2_NAND_DMA_BASE    0x80000000ULL
#define S5M2_ADC_BASE         0x0DFF5000ULL
#define S5M2_ADC_INTID        0x18a
#define S5M2_ADC_START        BIT(8)
#define S5M2_ADC_DONE         BIT(1)
#define S5M2_LENS_GPIO_BASE   0x0DFFB000ULL
#define S5M2_LENS_RELEASE_N   BIT(2)
#define S5M2_CSIO8_BASE       0x0DE00000ULL
#define S5M2_CSIO8_RX_INTID   0x159
#define S5M2_CSIO8_TX_INTID   0x162
#define S5M2_DISP_BASE        0x16480000ULL
#define S5M2_DISP_CHANNELS    4
#define S5M2_DISP_STRIDE      0x4000
#define S5M2_DISP_REGS        (S5M2_DISP_STRIDE / 4)
#define S5M2_DISP_LTRG        0x0100
#define S5M2_DISP_LIDT        0x0200
#define S5M2_DISP_LISIZE      0x0208
#define S5M2_DISP_Y_ADDR      0x0210
#define S5M2_DISP_C_ADDR      0x0230
#define S5M2_DISP_Y_PITCH     0x0250
#define S5M2_DISP_C_PITCH     0x0254
#define S5M2_DISP_HSTART      0x0274
#define S5M2_DISP_LDSTA       0x0800
#define S5M2_DISP_STATE       0x1200   /* bits[1:0]: 2 = running */
#define S5M2_DISP_MODE        0x120c
#define S5M2_DISP_IRQ_ENABLE  0x1210
#define S5M2_DISP_IRQ_STATUS  0x1214
#define S5M2_DISP_KICK        0x1224
#define S5M2_LCD_CHANNEL      1
#define S5M2_LCD_VBLANK       BIT(16)
#define S5M2_LCD_FRAME_EVENT  BIT(24)
#define S5M2_LCD_TIMING_IRQS  (S5M2_LCD_VBLANK | S5M2_LCD_FRAME_EVENT)
#define S5M2_LCD_INTID        0x8d
#define S5M2_LCD_REFRESH_HZ   60
#define S5M2_GPU_BASE         0x16E00000ULL
#define S5M2_GPU_CLOCK_IDLE   (BIT(16) | BIT(17) | BIT(18))
#define S5M2_GPU_IDLE         0x80000fffU
#define S5M2_GPU_INTR_STATUS  0x10
#define S5M2_GPU_INTR_ENABLE  0x14
#define S5M2_GPU_CHIP_FEATURES 0x1c
#define S5M2_GPU_FEATURE_VG    BIT(28)
#define S5M2_GPU_CHIP_MODEL    0x20
#define S5M2_GPU_CHIP_REV      0x24
#define S5M2_GPU_MINOR_FEATURES 0x34
#define S5M2_GPU_MINOR_FEATURES_1 0x74
#define S5M2_GPU_VG_FE_ADDR   0x500
#define S5M2_GPU_VG_FE_COUNT  0x504
#define S5M2_GPU_VG_INTID     0x97
#define S5M2_GPU_REGISTER_SIZE 0x4000
#define S5M2_VG_CONTROL       (0x2800 / 4)
#define S5M2_VG_NON_ZERO      BIT(4)
#define S5M2_VG_SOLID_COLOR   (0x2808 / 4)
#define S5M2_VG_TARGET_FORMAT (0x2840 / 4)
#define S5M2_VG_TARGET        (0x2844 / 4)
#define S5M2_VG_TARGET_STRIDE (0x2848 / 4)
#define S5M2_VG_TARGET_SIZE   (0x284c / 4)
#define S5M2_VG_PATH_FORMAT   (0x28f4 / 4)
#define S5M2_VG_PATH_MATRIX   (0x2900 / 4)
#define S5M2_VG_IMAGE1_ORIGIN (0x2860 / 4)
#define S5M2_VG_IMAGE1_STEP_X (0x2870 / 4)
#define S5M2_VG_IMAGE1_STEP_Y (0x2880 / 4)
#define S5M2_VG_IMAGE1_BASE   (0x28a4 / 4)
#define S5M2_VG_IMAGE1_STRIDE (0x28ac / 4)
#define S5M2_VG_IMAGE1_FORMAT (0x28b8 / 4)
#define S5M2_VG_IMAGE1_SIZE   (0x28bc / 4)
#define S5M2_VG_EVENT         (0x3804 / 4)
#define S5M2_RTOS_LCD_PLANE   0x415cf28e0ULL /* V3.7 AVIO output 0, layer 6 */
#define S5M2_BIS_DATA_BASE    0x1E000000ULL
#define S5M2_BIS_DATA_SIZE    0x20000
#define S5M2_BIS_MAILBOX      0x4000
#define S5M2_BIS_STANDBY     0x2c
#define S5M2_APU_STANDBY_ACK BIT(3)
#define S5M2_BIS_CONFIG       0x8000
#define S5M2_BIS_WORK         0x10000
#define S5M2_BIS_REPLY        0x18000
#define S5M2_BIS_OUTPUT       0x1A000
#define S5M2_BIS_COMMANDS     (S5M2_BIS_WORK + 0x4e50)
#define S5M2_BIS_OUTPUT_HEADER (S5M2_BIS_WORK + 0x5260)
#define S5M2_BIS_SLOTS        64
#define S5M2_BIS_SPI_BASE     0x0f001000
#define S5M2_SENTOP_BASE      0x16000000ULL
#define S5M2_SENTOP_SIZE      0x400
#define S5M2_SEN_VD_ENABLE    0x0f8
#define S5M2_SEN_VD_STATUS    0x100
#define S5M2_SEN_HD_STATUS    0x104
#define S5M2_VMI0_SET         0x108
#define S5M2_VMI0_VADDR       0x130
#define S5M2_VMI0_HADDR       0x140
#define S5M2_VMI0_MASK        0x11
#define S5M2_SGVHD_ENABLE     0x160
#define S5M2_SGVHD_STATUS     0x164
#define S5M2_VHDSGCTL         0x168
#define S5M2_SG_SET           0x170
#define S5M2_SG_VADDR         0x180
#define S5M2_SEN_G_STATUS     0x1a0
#define S5M2_SG_VD_MASK       0x01010101U
#define S5M2_SG_VD_INTID      0xb5
#define S5M2_SG_REFRESH_HZ    60
#define S5M2_SG_PERIOD_NS     (NANOSECONDS_PER_SECOND / S5M2_SG_REFRESH_HZ)
#define S5M2_SG_VDOCYC        0x18
#define S5M2_SG_VDOW          0x1c
#define S5M2_SG_HDOCYC        0x28
#define S5M2_SG_CTL1          0x0c
#define S5M2_SG_CTL4          0x58
#define S5M2_SG_VDOWCYC       0x5c
#define S5M2_SSG_MAX_CHANNELS 8
#define S5M2_SSG_MAX_STRIDE  0x200
#define S5M2_SSG_DELAY_TRIGGER 0x6400
#define S5M2_SSG_DELAY_STRIDE  0x20
#define S5M2_SSG_DELAY_CHANNELS 32
#define S5M2_SSG_COUNTER_ENABLE  0x6200
#define S5M2_SSG_COUNTER_STATUS  0x6280
#define S5M2_SSG_COUNTER_TRIGGER 0x6900
#define S5M2_SSG_COUNTER_LIMIT   0x6904
#define S5M2_SSG_COUNTER_CLEAR   0x6910
#define S5M2_SSG_COUNTER_INTID   0x9f
#define S5M2_SSG_COUNTER_HZ      27000000
#define S5M2_PAYLOAD_SOURCE  0x42D0E0000ULL
#define S5M2_PAYLOAD_DEST    0x41CA36000ULL
#define S5M2_PAYLOAD_OFFSET  0x800
#define S5M2_PAYLOAD_LEGACY_OFFSET 0xA00
#define S5M2_PAYLOAD_SIZE    0xE176AD
#define S5M2_PAYLOAD_MAX_SIZE 0x1000000
#define S5M2_PAYLOAD_UNPACKED_SIZE 0x225C580
#define S5M2_PAYLOAD_DESCRIPTOR   0x80100
#define S5M2_TRACE_CTL_PTR        0x10fab21c0ULL   /* holds trace control block VA */
#define S5M2_TRACE_CONSOLE_PTR    0x11d11e430ULL   /* holds console enable byte VA */
#define S5M2_TRACE_FLAGS          0x000f
#define S5M2_TRACE_ISP            BIT(12)
#define S5M2_IRQ_INJECT_MAX       8

/*
 * DTB /soc/timer: interrupts = <1 13 4>, <1 14 4>, <1 11 4>, <1 10 4>
 * i.e. secure-phys 13, non-secure-phys 14, virtual 11, hypervisor 10.
 */
#define S5M2_PPI_SEC         13
#define S5M2_PPI_PHYS        14
#define S5M2_PPI_VIRT        11
#define S5M2_PPI_HYP         10

/* ---- usio_uart -------------------------------------------------------- */
/*
 * Register layout taken verbatim from the mainline Linux driver
 * drivers/tty/serial/milbeaut_usio.c (Socionext, GPL-2.0):
 *
 *   SMR   0  u8   SOE=bit0, SBL=bit3
 *   SCR   1  u8   TXE=0 RXE=1 TBIE=2 TIE=3 RIE=4 UPCL=7
 *   ESCR  2  u8   L_8BIT=0, P=3, PEN=4, FLWEN=7
 *   SSR   3  u8   TBI=0 TDRE=1 RDRF=2 ORE=3 FRE=4 PE=5 REC=7 BRK=8
 *   DR    4  u16  data register            <-- write = transmit
 *   BGR   6  u16  baud: quot = uartclk/baud - 1
 *   FCR  12  u16  FE1=0 FE2=1 FCL1=2 FCL2=3 FSET=4 FTIE=9 FDRQ=10 FRIIE=11
 *   FBYTE 14 u16  low byte = TX bytes pending, high byte = RX bytes
 *
 * The console path is simply:
 *     while (!(readb(SSR) & SSR_TDRE)) cpu_relax();
 *     writew(c, DR);
 * so SSR must always report TBI|TDRE for the transmitter to make progress.
 * This model drains TX instantly and echoes transmitted
 * bytes of the console port to stderr.
 */
#define TYPE_S5M2_USIO_UART "s5m2-usio-uart"
OBJECT_DECLARE_SIMPLE_TYPE(S5M2UsioUartState, S5M2_USIO_UART)

#define MLB_USIO_REG_SMR    0
#define MLB_USIO_REG_SCR    1
#define MLB_USIO_REG_ESCR   2
#define MLB_USIO_REG_SSR    3
#define MLB_USIO_REG_DR     4
#define MLB_USIO_REG_BGR    6
#define MLB_USIO_REG_FCR    12
#define MLB_USIO_REG_FBYTE  14

#define MLB_USIO_SCR_TXE    (1u << 0)
#define MLB_USIO_SCR_RXE    (1u << 1)
#define MLB_USIO_SCR_TBIE   (1u << 2)
#define MLB_USIO_SCR_TIE    (1u << 3)
#define MLB_USIO_SCR_RIE    (1u << 4)
#define MLB_USIO_SCR_UPCL   (1u << 7)
#define MLB_USIO_SSR_TBI    (1u << 0)
#define MLB_USIO_SSR_TDRE   (1u << 1)
#define MLB_USIO_SSR_RDRF   (1u << 2)
#define MLB_USIO_SSR_REC    (1u << 7)
#define MLB_USIO_FCR_FCL1   (1u << 2)
#define MLB_USIO_FCR_FCL2   (1u << 3)
#define MLB_USIO_FCR_FTIE   (1u << 9)
#define MLB_USIO_FCR_FDRQ   (1u << 10)

typedef struct S5M2MiconRtc {
    bool valid;
    int64_t offset;
} S5M2MiconRtc;

struct S5M2UsioUartState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq_rx;
    qemu_irq irq_tx;
    uint8_t smr, scr, escr, ssr;
    uint16_t bgr, fcr;
    uint32_t index;
    uint32_t logged;
    bool console;
    bool micon;
    CharBackend chr;
    uint8_t rxbuf[256];
    unsigned rx_head, rx_tail;
    uint8_t micon_request[8];
    uint8_t loader1_micon_body[35];
    bool loader1_micon_body_valid;
    uint8_t loader1_micon_latch;
    bool loader1_micon_status_valid;
    uint32_t loader1_micon_status;
    unsigned micon_request_len;
    S5M2MiconRtc *rtc;
    uint16_t body_battery_adc;
    QemuInputHandlerState *micon_keys;
    uint16_t keys_down;
    uint16_t keys_pending;
    unsigned mode_dial;
    bool burst_drive;
    uint8_t key_reports[S5M2_MICON_KEY_COUNT];
    bool micon_keys_changed;
};

/* Transmitter is always ready in this model. */
static bool s5m2_uart_rx_pending(S5M2UsioUartState *s)
{
    return s->rx_head != s->rx_tail;
}

static void s5m2_rtos_irq_group1(unsigned intid);

static uint8_t s5m2_uart_ssr(S5M2UsioUartState *s)
{
    uint8_t v = (s->ssr & ~(MLB_USIO_SSR_TBI | MLB_USIO_SSR_TDRE | MLB_USIO_SSR_RDRF))
                | MLB_USIO_SSR_TBI | MLB_USIO_SSR_TDRE;
    if (s5m2_uart_rx_pending(s)) {
        v |= MLB_USIO_SSR_RDRF;
    }
    return v;
}

static void s5m2_uart_update_irqs(S5M2UsioUartState *s)
{
    bool rx = (s->scr & MLB_USIO_SCR_RIE) && s5m2_uart_rx_pending(s);
    bool tx = (s->scr & (MLB_USIO_SCR_TBIE | MLB_USIO_SCR_TIE)) ||
              (s->fcr & MLB_USIO_FCR_FTIE);

    /* The DTB wires level-high IRQs. RX stays asserted until the guest
     * drains the FIFO, and TX stays asserted while its ready IRQ is enabled. */
    if (s->index == S5M2_MICON_UART ||
        (s->index == S5M2_RTOS_UART &&
         (getenv("S5M2_RTOS") || getenv("S5M2_RTOS_SD_BOOT")))) {
        /* The RTOS UART handlers acknowledge Group 1 interrupts. */
        if (rx) {
            s5m2_rtos_irq_group1(S5M2_UART_IRQ_RX + s->index +
                                 S5M2_GIC_INTERNAL);
        }
        if (tx) {
            s5m2_rtos_irq_group1(S5M2_UART_IRQ_TX + s->index +
                                 S5M2_GIC_INTERNAL);
        }
    }
    qemu_set_irq(s->irq_rx, rx);
    qemu_set_irq(s->irq_tx, tx);
}

/* chardev -> UART receive path (stdin). */
static int s5m2_uart_can_receive(void *opaque)
{
    S5M2UsioUartState *s = opaque;
    return sizeof(s->rxbuf) - ((s->rx_head - s->rx_tail) & (sizeof(s->rxbuf) - 1)) - 1;
}

static void s5m2_uart_receive(void *opaque, const uint8_t *buf, int size)
{
    S5M2UsioUartState *s = opaque;
    int i;

    for (i = 0; i < size; i++) {
        unsigned next = (s->rx_head + 1) & (sizeof(s->rxbuf) - 1);
        if (next == s->rx_tail) {
            break;                      /* full */
        }
        s->rxbuf[s->rx_head] = buf[i];
        s->rx_head = next;
    }
    s5m2_uart_update_irqs(s);
}

/* The directional pad is on ADC 10. MENU/SET is a separate status input. */
static const QKeyCode s5m2_camera_keys[S5M2_MICON_KEY_COUNT] = {
    Q_KEY_CODE_LEFT, Q_KEY_CODE_RIGHT, Q_KEY_CODE_UP, Q_KEY_CODE_DOWN,
    Q_KEY_CODE_RET, Q_KEY_CODE_TAB, Q_KEY_CODE_SPC, Q_KEY_CODE_ESC, Q_KEY_CODE_F,
    Q_KEY_CODE_BACKSPACE, Q_KEY_CODE_D,
};
static const uint16_t s5m2_camera_dpad_adc[] = { 0, 0x610, 0x2e2, 0x96a };
#define S5M2_MICON_DPAD_MASK 0x0f
#define S5M2_MICON_MENU_SET BIT(4)
#define S5M2_MICON_QUICK    BIT(5)
#define S5M2_KEY_HALF       BIT(6)
#define S5M2_MICON_RETURN   BIT(7)
#define S5M2_KEY_FULL       BIT(8)
#define S5M2_KEY_PLAYBACK   BIT(9)
#define S5M2_MICON_DISP     BIT(10)

/* Pointer clicks operate the focused menu item. Each notch or click produces
 * one camera switch pulse, including horizontal scrolling on a trackpad. */
static const uint16_t s5m2_pointer_keys[INPUT_BUTTON__MAX] = {
    [INPUT_BUTTON_LEFT] = S5M2_MICON_MENU_SET,
    [INPUT_BUTTON_RIGHT] = S5M2_MICON_RETURN,
    [INPUT_BUTTON_WHEEL_LEFT] = BIT(0),
    [INPUT_BUTTON_WHEEL_RIGHT] = BIT(1),
    [INPUT_BUTTON_WHEEL_UP] = BIT(2),
    [INPUT_BUTTON_WHEEL_DOWN] = BIT(3),
};

/* Either ADC ladder can select a detent. The other ladder is open. */
static const struct {
    QKeyCode key;
    uint16_t adc5, adc7;
} s5m2_mode_dial[] = {
    { Q_KEY_CODE_V, 0x9a0, 0xfff },  /* Creative Video on startup */
    { Q_KEY_CODE_P, 0xfff, 0x688 },
    { Q_KEY_CODE_A, 0xfff, 0x9a0 },
    { Q_KEY_CODE_S, 0xfff, 0xc9a },
    { Q_KEY_CODE_M, 0xc9a, 0xfff },
};

static void s5m2_micon_latch_key(S5M2UsioUartState *s, unsigned index)
{
    s->keys_pending |= BIT(index);
    /* Keep brief host taps visible across the firmware's key debounce polls. */
    s->key_reports[index] = 3;
}

static void s5m2_micon_report_keys(S5M2UsioUartState *s, uint16_t mask)
{
    uint16_t pending = s->keys_pending & mask;

    while (pending) {
        unsigned index = ctz32(pending);
        uint16_t key = BIT(index);

        if (--s->key_reports[index] == 0) {
            s->keys_pending &= ~key;
            s->micon_keys_changed |= !(s->keys_down & key);
        }
        pending &= ~key;
    }
}

static void s5m2_micon_input_event(DeviceState *dev, QemuConsole *src,
                                   InputEvent *event)
{
    S5M2UsioUartState *s = S5M2_USIO_UART(dev);
    const InputKeyEvent *key;
    QKeyCode code;

    if (event->type == INPUT_EVENT_KIND_BTN) {
        const InputBtnEvent *button = event->u.btn.data;
        uint16_t mask = s5m2_pointer_keys[button->button];

        if (button->down && mask) {
            s5m2_micon_latch_key(s, ctz32(mask));
        }
        return;
    }
    key = event->u.key.data;
    code = qemu_input_key_value_to_qcode(key->key);
    if (code == Q_KEY_CODE_1 || code == Q_KEY_CODE_2) {
        bool burst = code == Q_KEY_CODE_2;

        if (key->down && s->burst_drive != burst) {
            s->burst_drive = burst;
            s->micon_keys_changed = true;
        }
        return;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(s5m2_mode_dial); i++) {
        if (code == s5m2_mode_dial[i].key) {
            if (key->down && s->mode_dial != i) {
                s->mode_dial = i;
                s->micon_keys_changed = true;
            }
            return;
        }
    }
    for (unsigned i = 0; i < ARRAY_SIZE(s5m2_camera_keys); i++) {
        if (s5m2_camera_keys[i] == code) {
            uint16_t keys = deposit32(s->keys_down, i, 1, key->down);

            if (key->down && keys != s->keys_down) {
                s5m2_micon_latch_key(s, i);
            }
            s->micon_keys_changed |= keys != s->keys_down;
            s->keys_down = keys;
            return;
        }
    }
}

static const QemuInputHandler s5m2_micon_input = {
    .name = "S5M2 camera controls",
    .mask = INPUT_EVENT_MASK_KEY | INPUT_EVENT_MASK_BTN,
    .event = s5m2_micon_input_event,
};

/* The wire calendar is camera-local. Use Unix seconds for arithmetic and
 * leave time-zone conversion to the firmware. The clock runs while QEMU is off.
 */
static int64_t s5m2_micon_host_seconds(void)
{
    return g_get_real_time() / G_USEC_PER_SEC;
}

static bool s5m2_micon_rtc_calendar(const S5M2MiconRtc *rtc, uint8_t calendar[6])
{
    g_autoptr(GDateTime) date = NULL;
    int64_t seconds;
    int year;

    if (!rtc->valid ||
        sadd64_overflow(s5m2_micon_host_seconds(), rtc->offset, &seconds)) {
        return false;
    }
    date = g_date_time_new_from_unix_utc(seconds);
    if (!date) {
        return false;
    }
    year = g_date_time_get_year(date);
    if (year < 2000 || year > 2099) {
        return false;
    }
    calendar[0] = g_date_time_get_hour(date);
    calendar[1] = g_date_time_get_minute(date);
    calendar[2] = g_date_time_get_second(date);
    calendar[3] = g_date_time_get_day_of_month(date);
    calendar[4] = g_date_time_get_month(date);
    calendar[5] = year - 2000;
    return true;
}

static void s5m2_micon_rtc_set(S5M2MiconRtc *rtc, const uint8_t calendar[6])
{
    g_autoptr(GDateTime) date = NULL;
    int year = 2000 + calendar[5];

    if (year > 2099 || calendar[0] > 23 || calendar[1] > 59 ||
        calendar[2] > 59 || !g_date_valid_dmy(calendar[3], calendar[4], year)) {
        return;
    }
    date = g_date_time_new_utc(year, calendar[4], calendar[3],
                               calendar[0], calendar[1], calendar[2]);
    if (date) {
        rtc->offset = g_date_time_to_unix(date) - s5m2_micon_host_seconds();
        rtc->valid = true;
    }
}

/* The V3.7 sub-controller uses fixed eight-byte UART requests. */
static void s5m2_micon_reply(S5M2UsioUartState *s)
{
    uint8_t response[36] = { s->micon_request[0] };
    uint16_t keys = s->keys_down | s->keys_pending;
    static const uint16_t adc_inputs[16] = {
        [0] = 0xa1c,  /* Thermistor, scaled by 25/100 to 0x287. */
        [1] = 0x800,  /* Neutral three-position control. */
        [2] = 0x499,  /* Thermistor, scaled by 55/100 to 0x287. */
        [6] = 0x499,  /* Thermistor, scaled by 55/100 to 0x287. */
        [9] = 0x800,  /* White balance / ISO rocker, centered. */
        [10] = 0xfff, /* Released switch. */
        [11] = 0x800, /* Display / delete (menu return) rocker, centered. */
    };
    int size;

    /* The Loader1 profile stores the bodies of its five cached replies,
     * in the same order as the cache records in SRAM. */
    static const struct {
        uint8_t command, bytes;
    } loader1_replies[] = {
        { 0x4b, 3 }, { 0x4a, 23 }, { 0x40, 3 }, { 0x42, 3 }, { 0x17, 3 },
    };

    if (s->loader1_micon_body_valid) {
        size_t offset = 0;

        /* Boot status is stored by Loader1 in DRAM, outside the SRAM capture. */
        if (response[0] == 0x4e && s->micon_request[1] == 1 &&
            s->loader1_micon_status_valid) {
            response[1] = s->loader1_micon_status >> 16;
            stw_be_p(response + 2, s->loader1_micon_status);
            s5m2_uart_receive(s, response, 4);
            return;
        }
        if (response[0] == 0x5a) {
            /* Loader1 sends its startup notification and awaits a four-byte ACK. */
            s5m2_uart_receive(s, response, 4);
            return;
        }
        for (unsigned i = 0; i < ARRAY_SIZE(loader1_replies); i++) {
            unsigned length = loader1_replies[i].bytes;

            if (s->micon_request[0] == loader1_replies[i].command) {
                memcpy(response + 1, s->loader1_micon_body + offset, length);
                if (response[0] == 0x4b) {
                    if (s->micon_request[1] == 1) {
                        uint8_t mask = s->micon_request[3];
                        s->loader1_micon_latch = (s->loader1_micon_latch & ~mask) |
                                                 (s->micon_request[2] & mask);
                    }
                    response[1] = s->loader1_micon_latch;
                }
                s5m2_uart_receive(s, response, 1 + length);
                info_report("s5m2: Loader1 Micon command %#x, %u-byte reply",
                            response[0], 1 + length);
                return;
            }
            offset += length;
        }
    }

    switch (s->micon_request[0]) {
    case 0x03:
        /* The sub-controller reports the installed USB charger firmware.
         * Both stock V3.6 and V3.7 ship USBCHARGE 0x010a for board ID 8. */
        response[1] = 0x08;
        response[2] = 0x01;
        response[4] = 0x0a;
        size = 8;
        break;
    case 0x0c:
    case 0x14:
        size = 8;
        break;
    case 0x43:
        s5m2_micon_rtc_set(s->rtc, s->micon_request + 1);
        size = 4;
        break;
    case 0x44:
        s5m2_micon_rtc_calendar(s->rtc, response + 1);
        size = 8;
        break;
    case 0x15:
        response[1] = 0x1f;
        response[2] = 0x90;
        if (keys & S5M2_MICON_MENU_SET) {
            response[2] &= ~BIT(4);
        }
        s->micon_keys_changed = false;
        s5m2_micon_report_keys(s, S5M2_MICON_MENU_SET);
        size = 4;
        break;
    case 0x56:
        response[1] = s->micon_keys_changed || s->keys_pending;
        size = 4;
        break;
    case 0x4c:
        if (s->micon_request[1] == 1) {
            for (unsigned i = 0; i < ARRAY_SIZE(adc_inputs); i++) {
                stw_be_p(response + 1 + 2 * i, adc_inputs[i]);
            }
            stw_be_p(response + 1 + 2 * 3, s->body_battery_adc);
            stw_be_p(response + 1 + 2 * 5, s5m2_mode_dial[s->mode_dial].adc5);
            stw_be_p(response + 1 + 2 * 7, s5m2_mode_dial[s->mode_dial].adc7);
            /* The drive dial's ADC 12 detents are single (0) and burst (0x270). */
            stw_be_p(response + 1 + 2 * 12, s->burst_drive ? 0x270 : 0);
            if (keys & S5M2_MICON_QUICK) {
                stw_be_p(response + 1 + 2 * 1, 0xfff);
            }
            if (keys & S5M2_MICON_RETURN) {
                stw_be_p(response + 1 + 2 * 11, 0xfff);
            } else if (keys & S5M2_MICON_DISP) {
                stw_be_p(response + 1 + 2 * 11, 0);
            }
            if (keys & S5M2_MICON_DPAD_MASK) {
                unsigned direction = ctz32(keys & S5M2_MICON_DPAD_MASK);

                stw_be_p(response + 1 + 2 * 10, s5m2_camera_dpad_adc[direction]);
            }
            /* The shutter and playback GPIOs share this key scan cycle. */
            s5m2_micon_report_keys(s, S5M2_MICON_DPAD_MASK | S5M2_MICON_QUICK |
                                     S5M2_MICON_RETURN | S5M2_KEY_HALF |
                                     S5M2_KEY_FULL | S5M2_KEY_PLAYBACK | S5M2_MICON_DISP);
            size = sizeof(response);
        } else {
            size = 4;
        }
        break;
    case 0x52:
        size = 12;
        break;
    case 0x09:
    case 0x0a:
    case 0x11:
    case 0x26:
    case 0x42:
    case 0x45:
    case 0x46:
    case 0x47:
    case 0x48:
    case 0x4b:
    case 0x4f:
    case 0x51:
    case 0x55:
    case 0x58:
    case 0x60:
        size = 4;
        break;
    default:
        return;
    }

    s5m2_uart_receive(s, response, size);
}

static uint64_t s5m2_uart_read(void *opaque, hwaddr offset, unsigned size)
{
    S5M2UsioUartState *s = opaque;
    uint64_t v;

    switch (offset) {
    case MLB_USIO_REG_SMR:   v = s->smr;  break;
    case MLB_USIO_REG_SCR:   v = s->scr;  break;
    case MLB_USIO_REG_ESCR:  v = s->escr; break;
    case MLB_USIO_REG_SSR:   v = s5m2_uart_ssr(s); break;
    case MLB_USIO_REG_DR:
        if (s5m2_uart_rx_pending(s)) {
            v = s->rxbuf[s->rx_tail];
            s->rx_tail = (s->rx_tail + 1) & (sizeof(s->rxbuf) - 1);
            s5m2_uart_update_irqs(s);
            qemu_chr_fe_accept_input(&s->chr);
        } else {
            v = 0;
        }
        break;
    case MLB_USIO_REG_BGR:   v = s->bgr;  break;
    case MLB_USIO_REG_FCR:
        v = s->fcr | MLB_USIO_FCR_FDRQ;
        break;
    case MLB_USIO_REG_FCR + 1:
        v = (s->fcr | MLB_USIO_FCR_FDRQ) >> 8;
        break;
    case MLB_USIO_REG_FBYTE:
        v = ((s->rx_head - s->rx_tail) & (sizeof(s->rxbuf) - 1)) << 8;
        break;
    case MLB_USIO_REG_FBYTE + 1:
        v = (s->rx_head - s->rx_tail) & (sizeof(s->rxbuf) - 1);
        break;
    default:
        v = 0;
        break;
    }
    if (s->logged < 48) {
        s->logged++;
        qemu_log_mask(LOG_UNIMP,
                      "S5M2_UART%u rd off=%02" HWADDR_PRIx " size=%u -> 0x%"
                      PRIx64 "\n", s->index, offset, size, v);
    }
    return v;
}

static void s5m2_uart_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    S5M2UsioUartState *s = opaque;

    if (s->logged < 48) {
        s->logged++;
        qemu_log_mask(LOG_UNIMP,
                      "S5M2_UART%u wr off=%02" HWADDR_PRIx " size=%u val=0x%"
                      PRIx64 "\n", s->index, offset, size, value);
    }

    switch (offset) {
    case MLB_USIO_REG_SMR:
        s->smr = value;
        break;
    case MLB_USIO_REG_SCR:
        s->scr = value;
        if (value & MLB_USIO_SCR_UPCL) {
            /* software reset: clears the transmitter state */
            s->scr &= ~MLB_USIO_SCR_UPCL;
        }
        s5m2_uart_update_irqs(s);
        break;
    case MLB_USIO_REG_ESCR:
        s->escr = value;
        break;
    case MLB_USIO_REG_SSR:
        /* writing REC clears the error flags */
        if (value & MLB_USIO_SSR_REC) {
            s->ssr = 0;
        }
        break;
    case MLB_USIO_REG_DR: {
        uint8_t c = value & 0xff;

        if (s->micon) {
            s->micon_request[s->micon_request_len++] = c;
            if (s->micon_request_len == sizeof(s->micon_request)) {
                s->micon_request_len = 0;
                s5m2_micon_reply(s);
            }
        }
        if (s->console && c) {
            /* 有 chardev 就走 chardev（这样 -serial stdio/file 都正确）；
             * 没有就直接写 stdout。 */
            if (qemu_chr_fe_backend_connected(&s->chr)) {
                uint8_t cr = '\r';
                /* 非阻塞写：write_all 在 MMIO 处理函数里可能阻塞，把 vCPU 挂死。 */
                if (c == '\n') {
                    qemu_chr_fe_write(&s->chr, &cr, 1);
                }
                qemu_chr_fe_write(&s->chr, &c, 1);
            } else {
                if (c == '\n') {
                    fputc('\r', stdout);
                }
                fputc(c, stdout);
                fflush(stdout);
            }
        }
        break;
    }
    case MLB_USIO_REG_BGR:
        s->bgr = value;
        break;
    case MLB_USIO_REG_FCR:
        s->fcr = size == 1 ? (s->fcr & 0xff00) | (value & 0xff) : value;
        s5m2_uart_update_irqs(s);
        break;
    case MLB_USIO_REG_FCR + 1:
        s->fcr = (s->fcr & 0xff) | ((value & 0xff) << 8);
        s5m2_uart_update_irqs(s);
        break;
    default:
        break;
    }
}

static const MemoryRegionOps s5m2_uart_ops = {
    .read = s5m2_uart_read,
    .write = s5m2_uart_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 2,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
};

static void s5m2_uart_realize(DeviceState *dev, Error **errp)
{
    S5M2UsioUartState *s = S5M2_USIO_UART(dev);

    s->micon = s->index == S5M2_MICON_UART && getenv("S5M2_MICON");
    if (s->micon && getenv("S5M2_LOADER1_MICON")) {
        const char *path = getenv("S5M2_LOADER1_MICON");
        g_autofree char *body = NULL;
        gsize size;

        if (!g_file_get_contents(path, &body, &size, NULL) ||
            size != sizeof(s->loader1_micon_body)) {
            error_setg(errp, "expected a %zu-byte Loader1 Micon profile",
                       sizeof(s->loader1_micon_body));
            return;
        }
        memcpy(s->loader1_micon_body, body, size);
        s->loader1_micon_body_valid = true;
        const char *status = getenv("S5M2_LOADER1_MICON_STATUS");
        if (status) {
            if (qemu_strtoui(status, NULL, 16, &s->loader1_micon_status) ||
                s->loader1_micon_status > 0xffffff) {
                error_report("s5m2: invalid 24-bit Loader1 Micon status");
                exit(EXIT_FAILURE);
            }
            s->loader1_micon_status_valid = true;
        }
    }
    memory_region_init_io(&s->iomem, OBJECT(dev), &s5m2_uart_ops, s,
                          TYPE_S5M2_USIO_UART, S5M2_UART_STRIDE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq_rx);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq_tx);

    qemu_chr_fe_set_handlers(&s->chr, s5m2_uart_can_receive, s5m2_uart_receive,
                             NULL, NULL, s, NULL, true);
    if (s->micon && getenv("S5M2_KEYS")) {
        s->micon_keys = qemu_input_handler_register(dev, &s5m2_micon_input);
        s->micon_keys_changed = true;
    }
}

static void s5m2_uart_unrealize(DeviceState *dev)
{
    S5M2UsioUartState *s = S5M2_USIO_UART(dev);

    if (s->micon_keys) {
        qemu_input_handler_unregister(s->micon_keys);
        s->micon_keys = NULL;
    }
}

static void s5m2_uart_reset(DeviceState *dev)
{
    S5M2UsioUartState *s = S5M2_USIO_UART(dev);

    s->loader1_micon_latch = s->loader1_micon_body[0];
    s->keys_down = 0;
    s->keys_pending = 0;
    memset(s->key_reports, 0, sizeof(s->key_reports));
    s->micon_keys_changed = s->micon_keys != NULL;
}

static Property s5m2_uart_props[] = {
    DEFINE_PROP_UINT32("index", S5M2UsioUartState, index, 0),
    DEFINE_PROP_BOOL("console", S5M2UsioUartState, console, false),
    DEFINE_PROP_CHR("chardev", S5M2UsioUartState, chr),
    DEFINE_PROP_END_OF_LIST(),
};

static void s5m2_uart_class_init(ObjectClass *oc, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = s5m2_uart_realize;
    dc->unrealize = s5m2_uart_unrealize;
    device_class_set_legacy_reset(dc, s5m2_uart_reset);
    device_class_set_props(dc, s5m2_uart_props);
}

static const TypeInfo s5m2_uart_info = {
    .name = TYPE_S5M2_USIO_UART,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5M2UsioUartState),
    .class_init = s5m2_uart_class_init,
};

/* ---- unmodelled MMIO window ------------------------------------------- */
/*
 * Bring-up aid: absorb reads/writes in the 32-bit peripheral aperture and
 * report them, instead of aborting on the first unknown block.  Every access
 * is logged (bounded) so genuine gaps stay visible.
 */
static uint64_t s5m2_unknown_read(void *opaque, hwaddr offset, unsigned size)
{
    static unsigned n;
    static unsigned limit;

    if (!limit) {
        limit = getenv("S5M2_UNIMPL_LOG_MAX") ?
                atoi(getenv("S5M2_UNIMPL_LOG_MAX")) : 400;
    }
    if (n++ < limit) {
        qemu_log_mask(LOG_UNIMP,
                      "S5M2_UNMODELED read  addr=0x%08" HWADDR_PRIx
                      " size=%u -> 0\n", offset, size);
    }
    return 0;
}

static void s5m2_unknown_write(void *opaque, hwaddr offset, uint64_t value,
                               unsigned size)
{
    static unsigned n;
    static unsigned limit;

    if (!limit) {
        limit = getenv("S5M2_UNIMPL_LOG_MAX") ?
                atoi(getenv("S5M2_UNIMPL_LOG_MAX")) : 400;
    }
    if (n++ < limit) {
        qemu_log_mask(LOG_UNIMP,
                      "S5M2_UNMODELED write addr=0x%08" HWADDR_PRIx
                      " size=%u val=0x%" PRIx64 "\n", offset, size, value);
    }
}

/* MMIO 探针：覆盖外设区，记录访问过的偏移（只记前若干次/去重） */
static uint64_t s5m2_probe_read(void *opaque, hwaddr off, unsigned size)
{
    static int n;
    if (getenv("S5M2_MMIO_TRACE") && n < 200) {
        fprintf(stderr, "MMIO-R: 0x%08llx size=%u\n",
                (unsigned long long)(S5M2_PROBE_BASE + off), size);
        n++;
    }
    return 0;
}

static void s5m2_probe_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    static int n;
    if (getenv("S5M2_MMIO_TRACE") && n < 200) {
        fprintf(stderr, "MMIO-W: 0x%08llx = 0x%llx size=%u\n",
                (unsigned long long)(S5M2_PROBE_BASE + off),
                (unsigned long long)val, size);
        n++;
    }
}

static const MemoryRegionOps s5m2_probe_ops = {
    .read = s5m2_probe_read,
    .write = s5m2_probe_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
};

static const MemoryRegionOps s5m2_unknown_ops = {
    .read = s5m2_unknown_read,
    .write = s5m2_unknown_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
};

static uint64_t s5m2_rtos_counter_read(void *opaque, hwaddr offset,
                                      unsigned size)
{
    uint64_t ticks = muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                              S5M2_RTOS_COUNTER_HZ, NANOSECONDS_PER_SECOND);

    return (uint32_t)(ticks >> (offset * 8));
}

static void s5m2_rtos_counter_write(void *opaque, hwaddr offset,
                                    uint64_t value, unsigned size)
{
    /* The counter registers are read-only. */
}

static const MemoryRegionOps s5m2_rtos_counter_ops = {
    .read = s5m2_rtos_counter_read,
    .write = s5m2_rtos_counter_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* 把文件直接读进 RAM（用于机器初始化期间装入 RTOS）。
 * 路径来自环境变量 S5M2_ROOTFS1 / S5M2_ROOTFS2，未设置就跳过。 */
static MemoryRegion s5m2_lodram1, s5m2_lodram2, s5m2_lodram3;
static MemoryRegion s5m2_hiram;

static bool s5m2_load_into(MemoryRegion *mr, hwaddr base, const char *env)
{
    const char *path = getenv(env);
    FILE *f;
    long size;
    gpointer host;

    if (!path || !*path) {
        return false;
    }
    f = fopen(path, "rb");
    if (!f) {
        warn_report("s5m2: cannot open %s=%s", env, path);
        return false;
    }
    fseek(f, 0, SEEK_END);
    size = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (size <= 0 || base > memory_region_size(mr) ||
        (uint64_t)size > memory_region_size(mr) - base) {
        warn_report("s5m2: %s size %ld does not fit at offset 0x%" HWADDR_PRIx,
                    path, size, base);
        fclose(f);
        return false;
    }
    host = memory_region_get_ram_ptr(mr);
    if (fread((char *)host + base, 1, size, f) != (size_t)size) {
        warn_report("s5m2: short read loading %s", path);
        fclose(f);
        return false;
    }
    fclose(f);
    info_report("s5m2: loaded %s (%ld bytes), region offset 0x%" HWADDR_PRIx,
                path, size, base);
    return true;
}

/* ---- framebuffer ------------------------------------------------------ */
/* The test framebuffer is separate from the camera's native LCD scanout. */
typedef struct S5M2Fb {
    MemoryRegion mem;
    QemuConsole *con;
    DisplaySurface *ds;
    uint32_t *pixels;
    MemoryRegion *camera_ram;
    uint64_t lcd_plane;
    const uint32_t *lcd_regs;
    uint32_t *preview;
} S5M2Fb;

static uint32_t s5m2_argb_over(uint32_t source, uint32_t dest)
{
    unsigned alpha = source >> 24;
    uint32_t result = 0;

    if (!alpha) {
        return dest;
    }
    if (alpha == 255) {
        return source;
    }
    for (unsigned shift = 0; shift < 32; shift += 8) {
        unsigned s = extract32(source, shift, 8);
        unsigned d = extract32(dest, shift, 8);

        result |= MIN(s + (d * (255 - alpha) + 127) / 255, 255) << shift;
    }
    return result;
}

static uint32_t s5m2_argb_premultiply(uint32_t color)
{
    unsigned alpha = color >> 24;
    uint32_t result = color & 0xff000000U;

    for (unsigned shift = 0; shift < 24; shift += 8) {
        unsigned channel = extract32(color, shift, 8);

        result |= ((channel * alpha + 127) / 255) << shift;
    }
    return result;
}

static void s5m2_fb_load_preview(S5M2Fb *fb, const char *path)
{
    const size_t pixels = S5M2_LCD_WIDTH * S5M2_LCD_HEIGHT;
    g_autofree uint8_t *rgb = g_malloc(pixels * 3);
    FILE *input = fopen(path, "rb");
    bool valid;

    if (!input) {
        error_report("s5m2: cannot open preview image %s: %s",
                     path, strerror(errno));
        exit(EXIT_FAILURE);
    }
    valid = fread(rgb, 3, pixels, input) == pixels &&
            fgetc(input) == EOF && !ferror(input);
    fclose(input);
    if (!valid) {
        error_report("s5m2: preview image must be %dx%d packed RGB24 (%zu bytes)",
                     S5M2_LCD_WIDTH, S5M2_LCD_HEIGHT, pixels * 3);
        exit(EXIT_FAILURE);
    }
    fb->preview = g_new(uint32_t, pixels);
    for (size_t i = 0; i < pixels; i++) {
        const uint8_t *pixel = rgb + i * 3;

        fb->preview[i] = 0xff000000U | ((uint32_t)pixel[0] << 16) |
                         ((uint32_t)pixel[1] << 8) | pixel[2];
    }
}

typedef struct S5M2LcdPicture {
    const uint8_t *luma, *chroma;
    uint32_t luma_pitch, chroma_pitch;
    unsigned x, y, width, height, source_x;
} S5M2LcdPicture;

static const uint8_t *s5m2_lcd_plane(const uint8_t *ram, uint64_t ram_size,
                                     const uint32_t *bank, uint32_t pitch,
                                     unsigned row_end, unsigned height)
{
    uint64_t address = ((uint64_t)bank[1] << 32) | bank[0];
    uint64_t length = (uint64_t)(height - 1) * pitch + row_end;

    if (pitch < row_end || address < S5M2_RAM_BASE || length > ram_size ||
        address - S5M2_RAM_BASE > ram_size - length) {
        return NULL;
    }
    return ram + (address - S5M2_RAM_BASE);
}

static bool s5m2_lcd_picture(S5M2Fb *fb, const uint8_t *ram, uint64_t ram_size,
                             S5M2LcdPicture *pic)
{
    const uint32_t *regs = fb->lcd_regs;
    unsigned row_end;

    /* V3.7 enables the main input for playback and submits planar 8-bit
     * Y and interleaved CbCr 4:2:2 to bank zero of IM_DISP_Set_Addr. */
    if (!regs || !(regs[S5M2_DISP_KICK / 4] & 1) ||
        (regs[S5M2_DISP_LTRG / 4] & 3) != 1 || regs[S5M2_DISP_LIDT / 4]) {
        return false;
    }
    pic->x = extract32(regs[S5M2_DISP_LDSTA / 4], 0, 16);
    pic->y = extract32(regs[S5M2_DISP_LDSTA / 4], 16, 14);
    if (pic->x >= S5M2_LCD_WIDTH || pic->y >= S5M2_LCD_HEIGHT) {
        return false;
    }
    pic->width = MIN(extract32(regs[S5M2_DISP_LISIZE / 4], 0, 16),
                     S5M2_LCD_WIDTH - pic->x);
    pic->height = MIN(extract32(regs[S5M2_DISP_LISIZE / 4], 16, 14),
                      S5M2_LCD_HEIGHT - pic->y);
    if (!pic->width || !pic->height) {
        return false;
    }
    /* The driver includes the vertical crop in each plane's DMA address. */
    pic->source_x = extract32(regs[S5M2_DISP_HSTART / 4], 0, 16);
    row_end = pic->source_x + pic->width;
    pic->luma_pitch = regs[S5M2_DISP_Y_PITCH / 4];
    pic->chroma_pitch = regs[S5M2_DISP_C_PITCH / 4];
    pic->luma = s5m2_lcd_plane(ram, ram_size, regs + S5M2_DISP_Y_ADDR / 4,
                               pic->luma_pitch, row_end, pic->height);
    pic->chroma = s5m2_lcd_plane(ram, ram_size, regs + S5M2_DISP_C_ADDR / 4,
                                 pic->chroma_pitch, ROUND_UP(row_end, 2),
                                 pic->height);
    return pic->luma && pic->chroma;
}

static uint32_t s5m2_lcd_ycbcr(unsigned y, const uint8_t *pair)
{
    int cb = pair[0] - 128, cr = pair[1] - 128;
    int r = (int)y + ((359 * cr + 128) >> 8);
    int g = (int)y - ((88 * cb + 183 * cr + 128) >> 8);
    int b = (int)y + ((454 * cb + 128) >> 8);

    return 0xff000000u | (CLAMP(r, 0, 255) << 16) |
           (CLAMP(g, 0, 255) << 8) | CLAMP(b, 0, 255);
}

static void s5m2_fb_camera_scanout(S5M2Fb *fb)
{
    const uint64_t plane_offset = fb->lcd_plane - S5M2_RAM_BASE;
    uint64_t size = memory_region_size(fb->camera_ram);
    uint8_t *ram = memory_region_get_ram_ptr(fb->camera_ram);
    const uint8_t *plane;
    uint64_t address, frame_size;
    unsigned stride, width, height;
    DisplaySurface *surface;
    S5M2LcdPicture pic;
    bool picture;

    if (size < plane_offset + 0x24) {
        return;
    }
    plane = ram + plane_offset;
    address = ldq_le_p(plane + 8);
    stride = ldl_le_p(plane + 0x10);
    width = ldl_le_p(plane + 0x1c);
    height = ldl_le_p(plane + 0x20);
    if (ldl_le_p(plane + 4) != 6 || address < S5M2_RAM_BASE ||
        width != S5M2_LCD_WIDTH || height != S5M2_LCD_HEIGHT ||
        stride < width * 4 ||
        stride > 16384) {
        return;
    }
    address -= S5M2_RAM_BASE;
    /* The VG target is 960 rows. The LCD-sized viewport starts at row 320. */
    frame_size = (S5M2_LCD_SOURCE_Y + height) * (uint64_t)stride;
    if (frame_size > size || address > size - frame_size) {
        return;
    }
    surface = qemu_console_surface(fb->con);
    if (surface_width(surface) != width || surface_height(surface) != height) {
        qemu_console_resize(fb->con, width, height);
        surface = qemu_console_surface(fb->con);
    }
    picture = s5m2_lcd_picture(fb, ram, size, &pic);
    for (unsigned y = 0; y < height; y++) {
        const uint8_t *osd = ram + address +
                             (S5M2_LCD_SOURCE_Y + height - 1 - y) * stride;
        uint8_t *dest = surface_data(surface) + y * surface_stride(surface);

        bool picture_row = picture && y >= pic.y && y - pic.y < pic.height;

        if (!picture_row && !fb->preview) {
            memcpy(dest, osd, width * 4);
            continue;
        }
        for (unsigned x = 0; x < width; x++) {
            uint32_t overlay = ldl_le_p(osd + x * 4);
            uint32_t back = fb->preview ? fb->preview[y * width + x] : 0;

            if (picture_row && x >= pic.x && x - pic.x < pic.width) {
                unsigned sx = pic.source_x + x - pic.x;
                uint64_t sy = y - pic.y;

                back = s5m2_lcd_ycbcr(pic.luma[sy * pic.luma_pitch + sx],
                                      pic.chroma + sy * pic.chroma_pitch + (sx & ~1u));
            }
            stl_le_p(dest + x * 4, s5m2_argb_over(overlay, back));
        }
    }
}

static void s5m2_fb_gfx_update(void *opaque)
{
    S5M2Fb *fb = opaque;

    if (fb->con) {
        if (fb->camera_ram) {
            s5m2_fb_camera_scanout(fb);
        }
        dpy_gfx_update_full(fb->con);
    }
}

static const GraphicHwOps s5m2_fb_ops = {
    .gfx_update = s5m2_fb_gfx_update,
};

/* 一个能一眼认出来的测试图案：横向彩条 + 左上角白色方块 */
static void s5m2_fb_paint_test_pattern(S5M2Fb *fb)
{
    static const uint32_t bars[8] = {
        0xFFFFFFFF, 0xFFFFFF00, 0xFF00FFFF, 0xFF00FF00,
        0xFFFF00FF, 0xFFFF0000, 0xFF0000FF, 0xFF000000,
    };
    uint32_t x, y;

    for (y = 0; y < S5M2_FB_HEIGHT; y++) {
        for (x = 0; x < S5M2_FB_WIDTH; x++) {
            uint32_t c = bars[(x * 8) / S5M2_FB_WIDTH];
            if (x < 80 && y < 80) {
                c = 0xFFFFFFFF;
            }
            fb->pixels[y * S5M2_FB_WIDTH + x] = c;
        }
    }
}

static void s5m2_create_fb(S5M2Fb *fb, bool map_test_fb, bool paint)
{
    fb->con = graphic_console_init(NULL, 0, &s5m2_fb_ops, fb);
    if (!map_test_fb) {
        /* This GPA belongs to the camera's DRAM. Only claim it for diagnostics. */
        qemu_console_resize(fb->con, S5M2_FB_WIDTH, S5M2_FB_HEIGHT);
        return;
    }

    memory_region_init_ram(&fb->mem, NULL, "s5m2.fb", S5M2_FB_SIZE, &error_fatal);
    memory_region_add_subregion(get_system_memory(), S5M2_FB_BASE, &fb->mem);
    fb->pixels = memory_region_get_ram_ptr(&fb->mem);
    fb->ds = qemu_create_displaysurface_from(S5M2_FB_WIDTH, S5M2_FB_HEIGHT,
                                             PIXMAN_x8r8g8b8,
                                             S5M2_FB_STRIDE, (uint8_t *)fb->pixels);
    if (fb->ds) {
        dpy_gfx_replace_surface(fb->con, fb->ds);
    }
    if (paint) {
        s5m2_fb_paint_test_pattern(fb);
        dpy_gfx_update_full(fb->con);
    }
    qemu_log_mask(LOG_GUEST_ERROR,
                  "s5m2: framebuffer 0x%" HWADDR_PRIx " %dx%d x32\n",
                  (hwaddr)S5M2_FB_BASE, S5M2_FB_WIDTH, S5M2_FB_HEIGHT);
}

/* RTOS 核：每次复位后把 PC 拉回 RTOS 入口。机器模型里设的 PC 会被
 * qemu_devices_reset() 覆盖，所以必须挂在 reset 回调里。 */
typedef struct S5M2RtosCores {
    int n_cpus;
    const S5M2MiconRtc *rtc;
} S5M2RtosCores;

static void s5m2_micon_rtc_handoff(const S5M2MiconRtc *rtc)
{
    const hwaddr base = S5M2_LOWRAM_BASE + 0x80000;
    uint8_t calendar[6];
    uint8_t status;

    if (!s5m2_micon_rtc_calendar(rtc, calendar)) {
        return;
    }
    /* The RTOS loads the bootloader's Micon snapshot before querying UART. */
    cpu_physical_memory_write(base + 0x0c, calendar, sizeof(calendar));
    cpu_physical_memory_read(base + 0x1f, &status, sizeof(status));
    status |= BIT(1); /* RTC calendar initialized. */
    cpu_physical_memory_write(base + 0x1f, &status, sizeof(status));
    cpu_physical_memory_read(base + 0x50, &status, sizeof(status));
    status |= BIT(0); /* Micon startup status available. */
    cpu_physical_memory_write(base + 0x50, &status, sizeof(status));
}

static void s5m2_rtos_arm_core(int n)
{
    CPUState *cs = qemu_get_cpu(n);
    ARMCPU *cpu;
    GICv3CPUState *gic_cpu;
    uint64_t sp;

    if (!cs) {
        return;
    }
    cpu = ARM_CPU(cs);
    sp = S5M2_RTOS_STACK_BASE + (n + 1) * S5M2_RTOS_STACK_SIZE;

    /* RTOS 用 MPIDR&3 区分主从核（主核 MPIDR==0 负责发信号）。
     * 真实设备上 RTOS 占 cpu@0-2，所以把核 1-3 的 MPIDR 改成 0-2。
     * 默认不开：从核会忙等主核的信号，把整台机器拖慢，
     * 需要 S5M2_RTOS_MPIDR=1 才启用。 */
    if (getenv("S5M2_RTOS_MPIDR")) {
        const char *m = getenv("S5M2_RTOS_MPIDR");
        cpu->mp_affinity = (m[0] == 'a') ? 0ULL : (uint64_t)(n - 1);
        /* EL1 reads VMPIDR_EL2 while EL2 is enabled. */
        cpu->env.cp15.vmpidr_el2 = cpu->mp_affinity | (1ULL << 31);
    }

    /* RTOS 是 EL1 代码：它自己的初始化设的是 VBAR_EL1(0x40F926018)、
     * CPACR_EL1(0x40F988BA8)、TTBR0_EL1、SCTLR_EL1(0x40F926438)。
     * 若让核停在 EL2，VBAR_EL2 是 0，svc 一跳就进空向量表然后 udf 死循环。
     * 所以这里降到 EL1h，并预置好 EL1 的 MMU 状态。 */
    /* SCR_EL3.RW（bit 10）必须置位，否则 arm_el_is_aa64(env, 1) 返回假，
     * QEMU 会用 AArch32 的 4 KB 粒度翻译我们给的 AArch64 页表 —— 结果全是垃圾。
     * SCR_NS（bit 0）= 1 表示 EL1 处于 Non-Secure。 */
    cpu->env.cp15.scr_el3 = SCR_RW | SCR_NS;
    /* HCR_EL2.RW（bit 31）同样必须置位。arm_el_is_aa64(env, 1) 的完整逻辑是：
     *   先按 SCR_EL3.RW 定 EL1 的宽度，再被 HCR_EL2.RW 二次收窄。
     * 两者都为 1，EL1 才是 AArch64。缺一个就会用 AArch32 的 4 KB 粒度去翻译
     * 我们给的 AArch64 页表。 */
    cpu->env.cp15.hcr_el2 = HCR_RW;

    cpu->env.cp15.mair_el[1]  = 0xFFFFFFFFULL;   /* 8 个 index 全 Normal WB */
    cpu->env.cp15.tcr_el[1]   = 0x2B0197519ULL;  /* T0SZ=25, TG0=1(64KB), PS=1 —— 与 RTOS 一致 */
    cpu->env.cp15.ttbr0_el[1] = S5M2_RTOS_PT64;
    cpu->env.cp15.cpacr_el1   = 0x300000ULL;     /* CP10/CP11 全权 */
    cpu->env.cp15.sctlr_el[1] &= ~(1ULL << 1);   /* A  = 0 */
    cpu->env.cp15.sctlr_el[1] &= ~(1ULL << 3);   /* SA = 0 */
    cpu->env.cp15.sctlr_el[1] |= 1ULL;           /* M  = 1 */

    cpu->env.pc = S5M2_RTOS_TRAMP;
    cpu->env.xregs[0] = n;
    pstate_write(&cpu->env, PSTATE_DAIF | PSTATE_MODE_EL1h);

    /* The firmware's IRQ handler reads ICC_IAR1_EL1. Prepare the CPU
     * interface as the camera's boot firmware does before releasing RTOS. */
    gic_cpu = cpu->env.gicv3state;
    gic_cpu->icc_pmr_el1 = 0xff;
    gic_cpu->icc_igrpen[GICV3_G1NS] = 1;
    if (getenv("S5M2_BOOT_AFF3")) {
        /* Both the RTOS scheduler (0) and Linux ICC mail (15) use Group 1. */
        gic_cpu->gicr_igroupr0 |= BIT(0) | BIT(15);
    }

    /* ARM's WFI wake test also checks PSCI state. */
    cpu->power_state = PSCI_ON;
    cs->halted = 0;
    qemu_cpu_kick(cs);
    info_report("s5m2: CPU%d -> EL1h trampoline (affinity=0x%" PRIx64
                ", MPIDR&3=%d, stack 0x%" PRIx64 ")",
                n, cpu->mp_affinity, (int)(cpu->mp_affinity & 3), sp);
}

/* 定时器在复位之后才启动 RTOS 核：复位期间它们保持 halted，不会跑到
 * PC=0 去执行垃圾；等内核开始跑我们再放行。 */
static void s5m2_rtos_timer(void *opaque)
{
    S5M2RtosCores *r = opaque;
    int n;

    info_report("s5m2: rtos_timer fired");
    s5m2_micon_rtc_handoff(r->rtc);
    for (n = 1; n < r->n_cpus; n++) {
        s5m2_rtos_arm_core(n);
    }
}

static void s5m2_rtos_reset(void *opaque)
{
    S5M2RtosCores *r = opaque;
    int n;

    /* 复位时先压住，等定时器再放 */
    for (n = 1; n < r->n_cpus; n++) {
        CPUState *cs = qemu_get_cpu(n);
        if (cs) {
            ARMCPU *cpu = ARM_CPU(cs);
            cpu->env.pc = S5M2_RTOS_ENTRY;
            cpu->env.xregs[0] = n;
            cs->halted = 1;
        }
    }
}

/* ---- machine ---------------------------------------------------------- */
typedef struct S5M2VmiCompare {
    QEMUTimer event;
    struct S5M2SensorTiming *timing;
    unsigned flag;
    unsigned line, column;
    bool configured, fired;
} S5M2VmiCompare;

typedef struct S5M2SgEdge {
    QEMUTimer event;
    struct S5M2SensorTiming *timing;
    unsigned channel;
    bool falling;
} S5M2SgEdge;

typedef struct S5M2SgSignal {
    QEMUTimer frame;
    S5M2SgEdge edges[2];
    struct S5M2SensorTiming *timing;
    int64_t next_frame_ns;
    unsigned channel;
    unsigned delay_lines;
    bool select_falling;
} S5M2SgSignal;

typedef struct S5M2SensorTiming {
    MemoryRegion mmio;
    qemu_irq irq;
    struct S5M2MachineState *machine;
    int64_t frame_start_ns;
    S5M2VmiCompare vmi[2];
    S5M2SgSignal sg[4];
    bool invert_sg_test;
    uint32_t regs[S5M2_SENTOP_SIZE / sizeof(uint32_t)];
    uint32_t running;
} S5M2SensorTiming;

typedef struct S5M2SensorBank {
    MemoryRegion mmio;
    unsigned stride;
    unsigned trigger;
    S5M2SensorTiming *timing;
    uint32_t regs[S5M2_SSG_MAX_CHANNELS * S5M2_SSG_MAX_STRIDE / sizeof(uint32_t)];
} S5M2SensorBank;

typedef struct S5M2SsgCounter {
    QEMUTimer timer;
    qemu_irq irq;
    uint32_t limit;
    uint32_t enable;
    uint32_t status;
    bool running;
} S5M2SsgCounter;

#define S5M2_SEN_PWCH_BASE    0x16007000
#define S5M2_SEN_PWCH_STRIDE  0x100
#define S5M2_SEN_PWCH_IRQ     0x20

typedef struct S5M2SensorWrite {
    MemoryRegion mmio;
    uint32_t regs[8][S5M2_SEN_PWCH_STRIDE / sizeof(uint32_t)];
    MemoryRegion region_mmio[4];
    uint32_t region[4][0x80 / 4];
    qemu_irq irq;
    uint8_t *frame;
    uint8_t raw_armed;
} S5M2SensorWrite;

#define S5M2_RSZ_CHANNEL_STRIDE 0x100
#define S5M2_RSZ_TRIGGER        0x04
#define S5M2_RSZ_INT_FLAG       0x1c

typedef struct S5M2RszBank {
    struct S5M2MachineState *machine;
    unsigned index, channels;
    MemoryRegion mmio;
    uint32_t regs[5 * S5M2_RSZ_CHANNEL_STRIDE / sizeof(uint32_t)];
} S5M2RszBank;

/* TDNR and LTM expose two individually readable pipes and a broadcast port. */
#define S5M2_ISP_PIPES 2
#define S5M2_ISP_MAX_TRIGGERS 37
#define S5M2_SRO_PG_BASE 0x100
#define S5M2_SRO_AKICK_BASE 0x7800
#define S5M2_SRO_AKICK_TRIGGER (S5M2_SRO_AKICK_BASE + 0x04)
#define S5M2_SRO_AKICK_INT_ENABLE (S5M2_SRO_AKICK_BASE + 0x10)
#define S5M2_SRO_AKICK_INT_FLAG (S5M2_SRO_AKICK_BASE + 0x14)
#define S5M2_SRO_AKICK_LINES (S5M2_SRO_AKICK_BASE + 0x404)
#define S5M2_SRO_AKICK_START BIT(0)
#define S5M2_SRO_AKICK_END BIT(5)
#define S5M2_SRO_P2M_BASE 0x3c00
#define S5M2_SRO_PWCH_BASE 0x3e00
#define S5M2_SRO_PWCH_STRIDE 0x100
#define S5M2_SRO_M2P_BASE 0x4000
#define S5M2_SRO_PRCH_BASE 0x4800
#define S5M2_SRO_PRCH_STRIDE 0x100
#define S5M2_SRO_RAW_CHANNELS 2
#define S5M2_SRO_TOP_INT_ENABLE 0x2c
#define S5M2_SRO_TOP_INT_FLAG 0x30
#define S5M2_SRO_TOP_VDF0 BIT(0)
#define S5M2_SRO_TOP_VDF1 BIT(4)
#define S5M2_SRO_PWCH_INT_ENABLE 0x1c
#define S5M2_SRO_PWCH_INT_FLAG 0x20
#define S5M2_SRO_PRCH_INT_ENABLE 0x10
#define S5M2_SRO_PRCH_INT_FLAG 0x14
#define S5M2_SRO_PRCH_DONE BIT(0)
#define S5M2_SRO_PWCH_DONE BIT(0)
#define S5M2_SRO_OUTPUT_LINES 0x7d4

typedef struct S5M2SroRawWindow {
    const char *output_env;
    unsigned read_x;
    unsigned read_width;
    unsigned write_x;
    unsigned write_width;
} S5M2SroRawWindow;

static const S5M2SroRawWindow s5m2_sro_windows[] = {
    { "S5M2_SRO_RAW_OUTPUT",         0,     0xc3c, 0x08, 0xbf8 },
    { "S5M2_SRO_RAW_OUTPUT_WINDOW2", 0xbc4, 0xbc4, 0x3c, 0xb80 },
};

typedef struct S5M2SroRegisters {
    uint32_t top[0x64 / 4];
    uint32_t pg[0x1c / 4];
    uint32_t akick[0x418 / 4];
    uint32_t p2m[S5M2_SRO_RAW_CHANNELS][0x7c / 4];
    uint32_t pwch[S5M2_SRO_RAW_CHANNELS][0x84 / 4];
    uint32_t prch[S5M2_SRO_RAW_CHANNELS][0x90 / 4];
    GBytes *raw[S5M2_SRO_RAW_CHANNELS];
    unsigned raw_read_x[S5M2_SRO_RAW_CHANNELS];
    unsigned raw_read_width[S5M2_SRO_RAW_CHANNELS];
    uint64_t direct_read_address[S5M2_SRO_RAW_CHANNELS];
    uint64_t output_addresses[ARRAY_SIZE(s5m2_sro_windows)][S5M2_SRO_RAW_CHANNELS];
    bool written;
    bool direct_scan_done;
} S5M2SroRegisters;

#define SRO_AKICK_REG(sro, offset) ((sro)->akick[((offset) - S5M2_SRO_AKICK_BASE) / 4])

typedef struct S5M2IspTriggers {
    MemoryRegion mmio;
    unsigned pipe_stride;
    enum { ISP_TRG_DEFAULT, ISP_TRG_B2R } layout;
    const unsigned *offsets;
    size_t count;
    bool running[S5M2_ISP_PIPES][S5M2_ISP_MAX_TRIGGERS];
    struct S5M2MachineState *sro_machine;
} S5M2IspTriggers;

#define S5M2_R2Y_F_CONTROL 0x0000
#define S5M2_R2Y_F_INT_FLAG 0x000c
#define S5M2_R2Y_AKICK_TRIGGER 0x8004
#define S5M2_R2Y_AKICK_INT_FLAG 0x8014
#define S5M2_R2Y_YY_INT_ENABLE 0x9040
#define S5M2_R2Y_YY_INT_FLAG 0x9044
#define S5M2_R2Y_YY_WRITE_END BIT(5)
#define S5M2_R2Y_READ_TRIGGER 0x9100
#define S5M2_R2Y_WRITE_TRIGGER 0x9200
#define S5M2_R2Y_YY_INT_FLAG2 0x9314

typedef struct S5M2R2yFrame {
    uint64_t offset[2];
    unsigned pitch, width, height;
} S5M2R2yFrame;

typedef struct S5M2R2y {
    MemoryRegion mmio;
    struct S5M2MachineState *machine;
    unsigned pipe;
    S5M2R2yFrame output;
    uint32_t regs[0x9400 / 4];
} S5M2R2y;

#define S5M2_CNR_CHANNELS 4
#define S5M2_CNR_STRIDE 0x1000
#define S5M2_CNR_TRIGGER 0x008
#define S5M2_CNR_INT_ENABLE 0x00c
#define S5M2_CNR_INT_FLAG 0x010
#define S5M2_CNR_DONE BIT(0)
#define S5M2_CNR_OVERLAP 32

typedef struct S5M2Cnr {
    MemoryRegion mmio;
    struct S5M2MachineState *machine;
    uint32_t regs[0x9000 / 4];
} S5M2Cnr;

typedef struct S5M2Stu {
    MemoryRegion mmio;
    struct S5M2MachineState *machine;
    const char *grid_dir;
    uint32_t regs[0x1000 / 4];
} S5M2Stu;

enum {
    STU_DDR_HIGH = 0x098,
    STU_TRANSFER = 0x300,
    STU_LENGTH = 0x310,
    STU_DDR_LOW = 0x314,
    STU_RESET = 0x600,
    LDCHA_RUN = 0x800,
    LDCHA_FORMAT = 0x804,
    LDCHA_WIDTH = 0x914,
    LDCHA_HEIGHT = 0x918,
    LDCHA_INTID = 0x17c,
};

typedef struct S5M2IpuRegisters {
    MemoryRegion mmio;
    struct S5M2Ipu *ipu;
    uint32_t *regs;
    unsigned size;
    unsigned version_offset;
    uint32_t version;
    unsigned reset_offset;
} S5M2IpuRegisters;

typedef struct S5M2Ipu {
    struct S5M2MachineState *machine;
    S5M2IpuRegisters wrapper;
    S5M2IpuRegisters core[4];
    uint32_t busy;
    bool identity;
} S5M2Ipu;

#define S5M2_LTM_STRIDE 0x2000
#define S5M2_LTM_AKICK_TRIGGER 0x008
#define S5M2_LTM_MAP_TRIGGER 0x408
#define S5M2_LTM_MAIN_TRIGGER 0x808
#define S5M2_LTM_INT_ENABLE 0x818
#define S5M2_LTM_INT_FLAG 0x81c
#define S5M2_LTM_FINFL BIT(0)
#define S5M2_LTM_STILL_BASE 0x5f95c4000ULL
#define S5M2_LTM_STILL_PITCH 0x3200
#define S5M2_LTM_STILL_ROWS 4008
#define S5M2_LTM_STILL_PLANE (S5M2_LTM_STILL_PITCH * S5M2_LTM_STILL_ROWS)

typedef struct S5M2LtmWindow {
    uint64_t source;
    unsigned x;
    unsigned width;
    bool finished;
} S5M2LtmWindow;

typedef struct S5M2Ltm {
    MemoryRegion mmio;
    MemoryRegion still_ram;
    struct S5M2MachineState *machine;
    uint8_t *frame;
    unsigned still_row_end;
    S5M2LtmWindow window[S5M2_ISP_PIPES];
    uint32_t regs[S5M2_ISP_PIPES][0x1000 / 4];
} S5M2Ltm;

#define S5M2_TDNR_STRIDE 0x1000
#define S5M2_TDNR_TRIGGER 0x004
#define S5M2_TDNR_INT_ENABLE 0x00c
#define S5M2_TDNR_INT_STATUS 0x010
#define S5M2_TDNR_AUTO_TRIGGER 0x804
#define S5M2_TDNR_DONE BIT(0)
#define S5M2_TDNR_STILL_BASE 0x5ea705000ULL
#define S5M2_TDNR_STILL_MODE 0x122

static const struct {
    const char *name;
    unsigned width, height, pitch;
    uint32_t mode;
} s5m2_tdnr_formats[] = {
    { "3004x1688-p2304.imcomp", 3004, 1688, 2304, 0x111 },
    { "1284x860-p1280.imcomp", 1284, 860, 1280, 0x111 },
    { "1284x724-p1280.imcomp", 1284, 724, 1280, 0x111 },
    { "2008x1344-p3584.yc", 2008, 1344, 3584, S5M2_TDNR_STILL_MODE },
};

typedef struct S5M2TdnrWrite {
    MemoryRegion *ram;
    const uint8_t *data;
    size_t plane_size;
    hwaddr offset[2];
} S5M2TdnrWrite;

typedef struct S5M2Tdnr {
    MemoryRegion mmio;
    MemoryRegion still_ram;
    MemoryRegion *ram;
    bool preview_supplied;
    uint8_t *frames[ARRAY_SIZE(s5m2_tdnr_formats)];
    qemu_irq irq[S5M2_ISP_PIPES];
    /* The firmware can prepare a second request while the first is running. */
    S5M2TdnrWrite requests[S5M2_ISP_PIPES][2];
    unsigned queued[S5M2_ISP_PIPES];
    unsigned written[S5M2_ISP_PIPES];
    uint32_t regs[S5M2_ISP_PIPES][(S5M2_TDNR_AUTO_TRIGGER + 4) / 4];
} S5M2Tdnr;

typedef struct S5M2ZoomWritePorts {
    MemoryRegion mmio;
    uint32_t enabled[3];
} S5M2ZoomWritePorts;

#define S5M2_BR_BUFFERS 20
#define S5M2_BR_STRIDE 0x400
#define S5M2_BR_DESCRIPTOR_OFFSET 0x200
#define S5M2_BR_DESCRIPTOR_SIZE 0x80

typedef struct S5M2BufferReader {
    MemoryRegion mmio[S5M2_BR_BUFFERS];
    uint32_t regs[S5M2_BR_BUFFERS][4];
} S5M2BufferReader;

typedef struct S5M2SroBufferDescriptors {
    MemoryRegion mmio[S5M2_BR_BUFFERS];
    uint32_t regs[S5M2_BR_BUFFERS][S5M2_BR_DESCRIPTOR_SIZE / 4];
} S5M2SroBufferDescriptors;

typedef struct S5M2ReloadTimer {
    MemoryRegion mmio;
    QEMUTimer event;
    qemu_irq irq;
    unsigned intid;
    uint32_t control;
    uint32_t stopped_count;
    uint32_t reload[2];
} S5M2ReloadTimer;

typedef struct S5M2Adc {
    MemoryRegion mmio;
    qemu_irq irq;
    uint32_t regs[0x38 / sizeof(uint32_t)];
    uint16_t battery_sample;
} S5M2Adc;

enum {
    S5M2_I2C_BASE = 0x0e005000,
    S5M2_I2C_STRIDE = 0x400,
    S5M2_I2C_SPI = 0xec,
    S5M2_I2C_CR = 0x00,
    S5M2_I2C_SR = 0x04,
    S5M2_I2C_ADDR = 0x08,
    S5M2_I2C_DATA = 0x0c,
    S5M2_I2C_ISR = 0x10,
    S5M2_I2C_SIZE = 0x14,
    S5M2_I2C_IMR = 0x20,
    S5M2_I2C_IER = 0x24,
    S5M2_I2C_IDR = 0x28,
    S5M2_I2C_RECEIVE = 1 << 0,
    S5M2_I2C_HOLD = 1 << 4,
    S5M2_I2C_CLEAR_FIFO = 1 << 6,
    S5M2_I2C_RX_VALID = 1 << 5,
    S5M2_I2C_TX_VALID = 1 << 6,
    S5M2_I2C_BUS_ACTIVE = 1 << 8,
    S5M2_I2C_COMPLETE = 1 << 0,
    S5M2_I2C_NACK = 1 << 2,
    S5M2_I2C_TX_OVERFLOW = 1 << 6,
    S5M2_I2C_IRQ_MASK = 0x2ff,
};

typedef struct S5M2I2cPeripheral {
    uint8_t address;
    uint8_t reg;
    uint8_t data[256];
    uint8_t device_id;
} S5M2I2cPeripheral;

typedef struct S5M2I2c {
    MemoryRegion mmio;
    qemu_irq irq;
    unsigned channel;
    uint32_t regs[0x38 / sizeof(uint32_t)];
    uint8_t tx[16];
    unsigned tx_count;
    unsigned rx_count;
    bool bus_active;
    bool trace;
    S5M2I2cPeripheral *peripherals;
    unsigned peripheral_count;
    S5M2I2cPeripheral *rx_device;
} S5M2I2c;

typedef struct S5M2Csio {
    MemoryRegion mmio;
    qemu_irq irq_rx, irq_tx;
    uint8_t regs[16];
    uint8_t rx_count;
} S5M2Csio;

typedef struct S5M2BisRing {
    uint8_t slots[S5M2_BIS_SLOTS][8];
    uint32_t producer, consumer;
} S5M2BisRing;

typedef struct S5M2Bis {
    MemoryRegion data, mailbox;
    uint8_t regs[0x30];
    MemoryRegion queue_mmio;
    S5M2BisRing rings[2];
    uint16_t servo_state;
    bool online;
    bool standby;
} S5M2Bis;

typedef struct S5M2BisSpi {
    MemoryRegion mmio;
    uint32_t regs[0x50 / sizeof(uint32_t)];
    uint32_t checksum;
    unsigned upload_length;
    unsigned upload_remaining;
    uint8_t command[5];
    unsigned command_size;
    uint32_t response;
    bool rx_ready;
} S5M2BisSpi;

/*
 * The stock Loader1 prepares a request and polls this block at EL3.
 * The reset inputs, device identity and physical latency still need
 * cold-boot evidence. Keep the inferred register contract opt-in.
 */
#define S5M2_LOADER1_CONTROL_BASE    0x0DFFF000ULL
#define S5M2_LOADER1_CONTROL_SIZE    0xA0
#define S5M2_LOADER1_COMMAND         0x00
#define S5M2_LOADER1_STATUS          0x0C
#define S5M2_LOADER1_ACK             0x10
#define S5M2_LOADER1_STATUS_BITS     0x30
#define S5M2_PMU_POWERED             0x18
#define S5M2_PMU_POWER_UP            0x20
#define S5M2_PMU_POWER_DOWN          0x40

typedef struct S5M2Loader1Control {
    MemoryRegion mmio;
    QEMUTimer completion;
    uint32_t registers[S5M2_LOADER1_CONTROL_SIZE / sizeof(uint32_t)];
    uint32_t pending;
    uint32_t next_powered;
} S5M2Loader1Control;

static void s5m2_loader1_control_reset(void *opaque)
{
    S5M2Loader1Control *control = opaque;

    timer_del(&control->completion);
    memset(control->registers, 0, sizeof(control->registers));
    control->pending = 0;
    control->next_powered = 0;
}

static void s5m2_loader1_control_complete(void *opaque)
{
    S5M2Loader1Control *control = opaque;

    control->registers[S5M2_PMU_POWERED / 4] = control->next_powered;
    control->registers[S5M2_LOADER1_STATUS / 4] |= control->pending;
    info_report("s5m2: Loader1 control completion %#x", control->pending);
    control->pending = 0;
}

static uint64_t s5m2_loader1_control_read(void *opaque, hwaddr off,
                                        unsigned size)
{
    S5M2Loader1Control *control = opaque;

    return control->registers[off / 4];
}

static void s5m2_loader1_control_write(void *opaque, hwaddr off, uint64_t value,
                                      unsigned size)
{
    S5M2Loader1Control *control = opaque;

    switch (off) {
    case S5M2_LOADER1_ACK:
        control->registers[S5M2_LOADER1_STATUS / 4] &=
            ~(value & S5M2_LOADER1_STATUS_BITS);
        break;
    case S5M2_LOADER1_STATUS:
    case S5M2_PMU_POWERED:
        break;
    case S5M2_LOADER1_COMMAND:
        if ((value & ~3ULL) == 0xAA00 && (value & 3)) {
            if (value & BIT(0)) {
                control->next_powered |= control->registers[S5M2_PMU_POWER_UP / 4];
            }
            if (value & BIT(1)) {
                control->next_powered &= ~control->registers[S5M2_PMU_POWER_DOWN / 4];
            }
            control->pending |= (value & 3) << 4;
            timer_mod_ns(&control->completion,
                         qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000);
        }
        break;
    default:
        control->registers[off / 4] = value;
        break;
    }
}

static const MemoryRegionOps s5m2_loader1_control_ops = {
    .read = s5m2_loader1_control_read,
    .write = s5m2_loader1_control_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void s5m2_create_loader1_control(S5M2Loader1Control *control,
                                        Object *owner, MemoryRegion *sysmem)
{
    timer_init_ns(&control->completion, QEMU_CLOCK_VIRTUAL,
                  s5m2_loader1_control_complete, control);
    qemu_register_reset(s5m2_loader1_control_reset, control);
    memory_region_init_io(&control->mmio, owner, &s5m2_loader1_control_ops,
                          control, "s5m2.loader1-control",
                          S5M2_LOADER1_CONTROL_SIZE);
    memory_region_add_subregion_overlap(sysmem, S5M2_LOADER1_CONTROL_BASE,
                                        &control->mmio, 100);
}

/* Loader1 writes these CCU update bits and waits for them to self-clear. */
typedef struct S5M2ClockUpdate {
    MemoryRegion mmio;
    QEMUTimer update;
    uint32_t value;
    uint32_t mask;
    hwaddr address;
} S5M2ClockUpdate;

/* CLKSEL9 field write enables are strobes and read back as zero. */
static void s5m2_clksel9_reset(void *opaque)
{
    uint32_t *reg = opaque;

    *reg = 0;
}

static uint64_t s5m2_clksel9_read(void *opaque, hwaddr off, unsigned size)
{
    return *(uint32_t *)opaque;
}

static void s5m2_clksel9_write(void *opaque, hwaddr off, uint64_t value,
                               unsigned size)
{
    /* PLL clock source, oscillator divider, GPU2D, NETAU and GPU2D HANU. */
    static const uint32_t fields[] = {
        0xf0000000, 0x0f000000, 0x00e00000, 0x001c0000, 0x0000000f,
    };
    uint32_t *reg = opaque;
    uint32_t next = value;

    for (unsigned i = 0; i < ARRAY_SIZE(fields); i++) {
        uint32_t field = fields[i];
        uint32_t enable = BIT(31 - clz32(field));

        next &= ~field;
        next |= (value & enable ? value : *reg) & (field ^ enable);
    }
    *reg = next;
}

static const MemoryRegionOps s5m2_clksel9_ops = {
    .read = s5m2_clksel9_read,
    .write = s5m2_clksel9_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_clock_update_complete(void *opaque)
{
    S5M2ClockUpdate *clock = opaque;

    clock->value &= ~clock->mask;
    info_report("s5m2: Loader1 clock update complete at %#" HWADDR_PRIx,
                clock->address);
}

static void s5m2_clock_update_reset(void *opaque)
{
    S5M2ClockUpdate *clock = opaque;

    timer_del(&clock->update);
    clock->value = 0;
}

static uint64_t s5m2_clock_update_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2ClockUpdate *clock = opaque;

    return clock->value;
}

static void s5m2_clock_update_write(void *opaque, hwaddr off, uint64_t value,
                                    unsigned size)
{
    S5M2ClockUpdate *clock = opaque;

    clock->value = value;
    if (value & clock->mask) {
        timer_mod_ns(&clock->update,
                     qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000);
    }
}

static const MemoryRegionOps s5m2_clock_update_ops = {
    .read = s5m2_clock_update_read,
    .write = s5m2_clock_update_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void s5m2_create_clock_update(S5M2ClockUpdate *clock, Object *owner,
                                     MemoryRegion *sysmem, hwaddr address,
                                     uint32_t mask)
{
    clock->address = address;
    clock->mask = mask;
    timer_init_ns(&clock->update, QEMU_CLOCK_VIRTUAL,
                  s5m2_clock_update_complete, clock);
    qemu_register_reset(s5m2_clock_update_reset, clock);
    memory_region_init_io(&clock->mmio, owner, &s5m2_clock_update_ops,
                          clock, "s5m2.clock-update", 4);
    memory_region_add_subregion_overlap(sysmem, address, &clock->mmio, 100);
}

#include "s5m2-loader1-ddr.h"
#include "s5m2-loader1-dramc.h"
#include "s5m2-loader1-cpu.h"
#include "s5m2-sensor-rx.h"
#include "s5m2-image-spi.h"
#include "s5m2-shutter.h"
#include "s5m2-statistics.h"

typedef struct S5M2SdDmaWindow {
    MemoryRegion mmio;
    MemoryRegion ddr;
    uint64_t bank_register;
} S5M2SdDmaWindow;

typedef struct S5M2SdDiag {
    MemoryRegion mmio;
    MemoryRegion *inner;
    struct S5M2MachineState *machine;
    unsigned slot;
    bool int_clk_stable_seen;
    bool prnsts_read;
    bool warn_clkcon_stable;
    bool warn_halfword_read;
    bool warn_halfword_write;
    bool warn_prnsts;
    bool warn_ctrl_dirty;
} S5M2SdDiag;

typedef struct S5M2MachineState {
    MachineState parent_obj;
    struct arm_boot_info boot;
    QEMUTimer sd_boot_poll;
    QEMUTimer *sd_rtos_start;
    int rtos_delay_ms;
    GICv3State gic;
    MemoryRegion gic_redist[4];
    SDBus *sd_bus[2];
    MemoryRegion sd_dma[2];
    S5M2SdDmaWindow sd_dma_window[2];
    MemoryRegion sd_dma_sram[2];
    S5M2SdDiag sd_diag[2];
    uint32_t sd_ctrl_dirty_mask;
    uint32_t sd_ctrl_clkstop1;
    uint32_t sd_ctrl_clksel1;
    uint32_t sd_ctrl_pinmux;
    MemoryRegion sd_mode_mmio[2];
    uint32_t sd_mode[2];
    S5M2Loader1Control loader1_control;
    S5M2ClockUpdate loader1_clock[3];
    MemoryRegion clksel9_mmio;
    uint32_t clksel9;
    S5M2Loader1DDR loader1_ddr;
    S5M2Loader1Dramc loader1_dramc;
    S5M2Loader1CpuControl loader1_cpu;
    MemoryRegion unknown_mmio;
    MemoryRegion lowram;
    MemoryRegion bootrom;
    MemoryRegion bootrom_alias;
    MemoryRegion rtos_payload;
    MemoryRegion nand_status;
    MemoryRegion nand_layout;
    MemoryRegion nand_id;
    MemoryRegion nand_buffer;
    MemoryRegion nand_dma_window;
    MemoryRegion nand_cmd;
    MemoryRegion update_status;
    bool progress_trace;
    uint64_t progress_reads;
    uint32_t progress_last_read;
    uint64_t programmed_pages;
    uint64_t erased_blocks;
    MemoryRegion lens_gpio;
    uint8_t *nand_raw;
    int nand_fd;
    bool nand_writeback;
    bool nand_from_sd;
    Notifier nand_close;
    uint32_t nand_regs[S5M2_NAND_CMD_SIZE / sizeof(uint32_t)];
    uint32_t nand_status_ptr;
    uint32_t nand_thread[16];
    uint32_t nand_intr;
    uint32_t nand_intr_en;
    uint32_t nand_thread_complete;
    qemu_irq nand_irq;
    S5M2Adc adc;
    S5M2UsioUartState *micon_uart;
    S5M2MiconRtc micon_rtc;
    S5M2I2c i2c[3];
    S5M2I2cPeripheral i2c_peripherals[3];
    S5M2Csio csio;
    S5M2Bis bis;
    S5M2BisSpi bis_spi;
    struct {
        MemoryRegion mmio;
        uint32_t regs[S5M2_DISP_CHANNELS * S5M2_DISP_REGS];
        QEMUTimer vblank_timer;
        qemu_irq irq;
    } disp;
    S5M2SensorRx sensor_rx;
    S5M2ImageSpi image_spi;
    S5M2Shutter shutter;
    S5M2SensorBank sensor_banks[8];
    S5M2SsgCounter ssg_counter;
    S5M2SensorP2M sensor_p2m;
    S5M2SensorWrite sensor_write;
    S5M2Statistics statistics;
    S5M2RszBank rsz[4]; /* input, output, geometry cores, blend */
    qemu_irq rsz_irq;
    S5M2Jpeg jpeg;
    MemoryRegion iefw_sram;
    S5M2ZoomWritePorts zoom_ports;
    S5M2Tdnr tdnr;
    S5M2Ltm ltm;
    S5M2IspTriggers b2r;
    S5M2IspTriggers b2b;
    S5M2IspTriggers sro;
    S5M2SroRegisters sro_registers[S5M2_ISP_PIPES];
    uint8_t *sro_output[ARRAY_SIZE(s5m2_sro_windows)];
    S5M2R2y r2y[S5M2_ISP_PIPES];
    S5M2Cnr cnr;
    S5M2Stu stu;
    S5M2Ipu ipu;
    S5M2IspTriggers sen_filters;
    S5M2BufferReader buffer_reader0;
    S5M2BufferReader buffer_reader1;
    S5M2BufferReader buffer_reader2;
    S5M2SroBufferDescriptors sro_buffer_descriptors;
    S5M2BufferReader buffer_reader9;
    S5M2SensorTiming sensor_timing;
    S5M2ReloadTimer rtos_tick;
    S5M2ReloadTimer app_timer;
    S5M2ReloadTimer imaging_timer[7];
    S5M2ReloadTimer peripheral_timer;
    S5M2ReloadTimer rtos_aux_timer;
    MemoryRegion gpu_host;
    uint32_t gpu_clock;
    bool gpu_vg;
    bool gpu_gc355;
    qemu_irq gpu_irq;
    uint32_t gpu_intr_status;
    uint32_t gpu_intr_enable;
    uint32_t gpu_regs[S5M2_GPU_REGISTER_SIZE / 4];
    S5M2Fb fb;
    QEMUTimer fw_trace_timer;
    QEMUTimer inject_timer;
    QEMUTimer rammap_timer;
    int inject_spi[S5M2_IRQ_INJECT_MAX];
    unsigned inject_rounds;
    int64_t inject_period_ns;
    unsigned fw_trace_rounds;
    uint16_t fw_trace_flags;
    MemoryRegion doorbell_mr;
    QEMUTimer fake_timer;
    qemu_irq fake_irq_gpio;
    int fake_irq;
    QEMUTimer gic_timer;
    int gic_irq;
    bool loader1_board;
    bool camera_key_inputs;
} S5M2MachineState;

static void s5m2_rtos_irq_group1(unsigned intid)
{
    /* Loader1 programs interrupt groups itself while executing at EL3. */
    if (((S5M2MachineState *)qdev_get_machine())->loader1_board) {
        return;
    }
    hwaddr group = S5M2_GICD_BASE + 0x80 + (intid / 32) * 4;
    uint32_t bits = address_space_ldl_le(&address_space_memory, group,
                                         MEMTXATTRS_UNSPECIFIED, NULL);

    /* The T-Kernel CPU interface accepts peripheral IRQs in Group 1. */
    if (!(bits & BIT(intid % 32))) {
        address_space_stl_le(&address_space_memory, group,
                             bits | BIT(intid % 32),
                             MEMTXATTRS_UNSPECIFIED, NULL);
    }
}

static void s5m2_rtos_peripheral_irq(void *opaque, int spi, int level)
{
    S5M2MachineState *s = opaque;

    if (level) {
        s5m2_rtos_irq_group1(spi + S5M2_GIC_INTERNAL);
    }
    qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->gic), spi), level);
}

static uint64_t s5m2_sd_mode_read(void *opaque, hwaddr off, unsigned size)
{
    return *(uint32_t *)opaque;
}

static void s5m2_sd_mode_write(void *opaque, hwaddr off, uint64_t value,
                               unsigned size)
{
    /* The Socionext bus clock selects UHS-I with bit 0 and UHS-II with bit 16. */
    *(uint32_t *)opaque = value & (BIT(0) | BIT(16));
}

static const MemoryRegionOps s5m2_sd_mode_ops = {
    .read = s5m2_sd_mode_read,
    .write = s5m2_sd_mode_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

#define S5M2_SD_DMA_WINDOW_SIZE (2 * GiB)
#define S5M2_SD_DMA_WINDOW_BUS  0x80000000ULL
#define S5M2_SMC_REG_UPDATE    0x8200c001
#define S5M2_SD_DMA_REG_MASK   0xfffffffc0ULL

static const hwaddr s5m2_sd_dma_bank_reg[] = { 0x140fc0d0, 0x140fc0f0 };

static void s5m2_sd_dma_select(S5M2SdDmaWindow *window, uint64_t value)
{
    window->bank_register = value;
    memory_region_set_alias_offset(&window->ddr, S5M2_LOWRAM_BASE +
                                               (value & S5M2_SD_DMA_WINDOW_SIZE));
}

static uint64_t s5m2_sd_dma_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2SdDmaWindow *window = opaque;

    return window->bank_register >> (off * 8);
}

static void s5m2_sd_dma_write(void *opaque, hwaddr off, uint64_t value,
                             unsigned size)
{
    S5M2SdDmaWindow *window = opaque;

    s5m2_sd_dma_select(window, deposit64(window->bank_register, off * 8,
                                         size * 8, value));
}

static const MemoryRegionOps s5m2_sd_dma_ops = {
    .read = s5m2_sd_dma_read,
    .write = s5m2_sd_dma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 8 },
};

static bool s5m2_sd_dma_smc(ARMCPU *cpu, void *opaque)
{
    S5M2MachineState *s = opaque;
    CPUARMState *env = &cpu->env;
    unsigned slot;
    uint64_t bank;

    if (!is_a64(env) || env->xregs[0] != S5M2_SMC_REG_UPDATE) {
        return false;
    }

    /* The firmware's SD driver encodes the low 31 bits in each ADMA
     * descriptor and selects the UHS-I controller's DDR bank through the
     * secure monitor. The two slots have distinct bank registers. */
    if (env->xregs[1] == s5m2_sd_dma_bank_reg[0]) {
        slot = 0;
    } else if (env->xregs[1] == s5m2_sd_dma_bank_reg[1]) {
        slot = 1;
    } else {
        return false;
    }

    bank = env->xregs[2];
    if (!s->sd_bus[slot] || env->xregs[3] ||
        env->xregs[4] != S5M2_SD_DMA_REG_MASK ||
        (bank != 0 && bank != S5M2_SD_DMA_WINDOW_SIZE)) {
        env->xregs[0] = -2; /* Invalid parameters. */
        return true;
    }

    s5m2_sd_dma_select(&s->sd_dma_window[slot], bank);
    env->xregs[0] = 0;
    return true;
}

static void s5m2_sd_dma_reset(void *opaque)
{
    s5m2_sd_dma_select(opaque, 0);
}

static void s5m2_sd_diag_reset(void *opaque)
{
    S5M2SdDiag *d = opaque;

    d->int_clk_stable_seen = false;
    d->prnsts_read = false;
    d->warn_clkcon_stable = false;
    d->warn_halfword_read = false;
    d->warn_halfword_write = false;
    d->warn_prnsts = false;
    d->warn_ctrl_dirty = false;
}

static void s5m2_sd_diag_check_ctrl(S5M2SdDiag *d)
{
    S5M2MachineState *ms = d->machine;

    if ((ms->sd_ctrl_dirty_mask & BIT(d->slot)) && !d->warn_ctrl_dirty) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "s5m2: sd%u accessed after 0x0D15xxxx clock/pinmux write "
                      "(CLKSTOP1=%#x CLKSEL1=%#x PINMUX_01AC=%#x; "
                      "hardware gating/mux coupling not enforced)\n",
                      d->slot + 1, ms->sd_ctrl_clkstop1,
                      ms->sd_ctrl_clksel1, ms->sd_ctrl_pinmux);
        d->warn_ctrl_dirty = true;
        ms->sd_ctrl_dirty_mask &= ~BIT(d->slot);
    }
}

static uint64_t s5m2_sd_diag_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2SdDiag *d = opaque;
    uint64_t val = 0;

    s5m2_sd_diag_check_ctrl(d);
    if (size == 2 && (off == 0x2c || off == 0x30 || off == 0x34) &&
        !d->warn_halfword_read) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "s5m2: sd%u 16-bit read at +%#x (Boot ROM uses 32-bit RMW; "
                      "real M20V bridge width unverified)\n",
                      d->slot + 1, (unsigned)off);
        d->warn_halfword_read = true;
    }
    memory_region_dispatch_read(d->inner, off, &val,
                                size_memop(size) | MO_LE,
                                MEMTXATTRS_UNSPECIFIED);
    if (off == 0x24) {
        d->prnsts_read = true;
    }
    if (off == 0x2c && (val & 0x2)) {
        d->int_clk_stable_seen = true;
    }
    return val;
}

static void s5m2_sd_diag_write(void *opaque, hwaddr off, uint64_t val,
                               unsigned size)
{
    S5M2SdDiag *d = opaque;

    s5m2_sd_diag_check_ctrl(d);
    if (size == 2 && (off == 0x2c || off == 0x30 || off == 0x34) &&
        !d->warn_halfword_write) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "s5m2: sd%u 16-bit write at +%#x (Boot ROM uses 32-bit RMW; "
                      "real M20V bridge width unverified)\n",
                      d->slot + 1, (unsigned)off);
        d->warn_halfword_write = true;
    }
    if (off == 0x2c && (size == 2 || size == 4)) {
        if ((val & 0x5) == 0x5 && !d->int_clk_stable_seen &&
            !d->warn_clkcon_stable) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "s5m2: sd%u CLKCON write %#x sets INT_CLK_EN+SD_CLK_EN "
                          "without polling INT_CLK_STABLE\n",
                          d->slot + 1, (unsigned)val);
            d->warn_clkcon_stable = true;
        }
        if (!(val & 0x1)) {
            d->int_clk_stable_seen = false;
        }
        if (size == 4 && (val & 0x01000000)) {
            d->int_clk_stable_seen = false;
            d->prnsts_read = false;
        }
    } else if (off == 0x2f && size == 1 && (val & 0x1)) {
        d->int_clk_stable_seen = false;
        d->prnsts_read = false;
    }
    if ((off == 0x0c && size == 4 && ((val >> 24) & 0x3f) == 17) ||
        (off == 0x0e && size == 2 && ((val >> 8) & 0x3f) == 17) ||
        (off == 0x0f && size == 1 && (val & 0x3f) == 17)) {
        if (!d->prnsts_read && !d->warn_prnsts) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "s5m2: sd%u CMD17 issued without reading PRNSTS "
                          "inhibit bits\n",
                          d->slot + 1);
            d->warn_prnsts = true;
        }
        d->prnsts_read = false;
    }
    memory_region_dispatch_write(d->inner, off, val,
                                 size_memop(size) | MO_LE,
                                 MEMTXATTRS_UNSPECIFIED);
}

static const MemoryRegionOps s5m2_sd_diag_ops = {
    .read = s5m2_sd_diag_read,
    .write = s5m2_sd_diag_write,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
        .unaligned = false,
    },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void s5m2_create_sd_slots(S5M2MachineState *s, MemoryRegion *sysmem)
{
    static const hwaddr base[] = { 0x19820000, 0x19824000 };
    static const int spi[] = { 189, 194 };

    for (unsigned i = 0; i < ARRAY_SIZE(base); i++) {
        DriveInfo *drive = drive_get_by_index(IF_SD, i);
        DeviceState *host, *card;
        SysBusDevice *sysbus;
        MemoryRegion *inner;
        S5M2SdDmaWindow *window = &s->sd_dma_window[i];

        if (!drive) {
            continue;
        }
        host = qdev_new(TYPE_SYSBUS_SDHCI);
        sysbus = SYS_BUS_DEVICE(host);
        /* Descriptors are in on-chip SRAM. Only the DDR window is banked. */
        memory_region_init(&s->sd_dma[i], OBJECT(s),
                           i ? "sd2-dma" : "sd1-dma", 4 * GiB);
        memory_region_init_alias(&s->sd_dma_sram[i], OBJECT(s),
                                 i ? "sd2-sram" : "sd1-sram", sysmem,
                                 S5M2_NAND_BUFFER_BASE, S5M2_NAND_BUFFER_SIZE);
        memory_region_add_subregion(&s->sd_dma[i], S5M2_NAND_BUFFER_BASE,
                                    &s->sd_dma_sram[i]);
        memory_region_init_alias(&window->ddr, OBJECT(s),
                                 i ? "sd2-ddr" : "sd1-ddr", sysmem,
                                 S5M2_LOWRAM_BASE, S5M2_SD_DMA_WINDOW_SIZE);
        memory_region_add_subregion(&s->sd_dma[i], S5M2_SD_DMA_WINDOW_BUS,
                                    &window->ddr);
        /* Original Loader1 uses a 64-bit read/modify/write at these registers. */
        memory_region_init_io(&window->mmio, OBJECT(s), &s5m2_sd_dma_ops,
                              window, "s5m2.sd-dma-bank", 8);
        memory_region_add_subregion(sysmem, s5m2_sd_dma_bank_reg[i], &window->mmio);
        qemu_register_reset(s5m2_sd_dma_reset, window);
        object_property_set_link(OBJECT(host), "dma", OBJECT(&s->sd_dma[i]),
                                 &error_abort);
        qdev_prop_set_uint8(host, "sd-spec-version", 3);
        qdev_prop_set_uint8(host, "uhs", UHS_I);
        sysbus_realize_and_unref(sysbus, &error_fatal);
        inner = sysbus_mmio_get_region(sysbus, 0);
        s->sd_diag[i].inner = inner;
        s->sd_diag[i].machine = s;
        s->sd_diag[i].slot = i;
        memory_region_init_io(&s->sd_diag[i].mmio, OBJECT(s), &s5m2_sd_diag_ops,
                              &s->sd_diag[i], i ? "sd2-diag" : "sd1-diag",
                              memory_region_size(inner));
        memory_region_add_subregion(sysmem, base[i], &s->sd_diag[i].mmio);
        qemu_register_reset(s5m2_sd_diag_reset, &s->sd_diag[i]);
        memory_region_init_io(&s->sd_mode_mmio[i], OBJECT(s),
                              &s5m2_sd_mode_ops, &s->sd_mode[i],
                              i ? "sd2-mode" : "sd1-mode", sizeof(uint32_t));
        memory_region_add_subregion_overlap(sysmem, base[i] + 0x200,
                                            &s->sd_mode_mmio[i], 1);
        sysbus_connect_irq(sysbus, 0,
                           qemu_allocate_irq(s5m2_rtos_peripheral_irq, s, spi[i]));

        s->sd_bus[i] = SD_BUS(qdev_get_child_bus(host, "sd-bus"));
        card = qdev_new(TYPE_SD_CARD);
        qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(drive),
                                &error_fatal);
        qdev_realize_and_unref(card, BUS(s->sd_bus[i]), &error_fatal);
    }
}

/* Trace this word in place so byte/halfword stores retain RAM semantics. */
static uint8_t *s5m2_update_word(void)
{
    return (uint8_t *)memory_region_get_ram_ptr(&s5m2_lodram3) +
           (S5M2_UPDATE_STATUS - S5M2_RTOS_LODRAM3);
}

static void s5m2_progress_log(S5M2MachineState *s, const char *op,
                              hwaddr off, unsigned size, uint32_t word)
{
    fprintf(stderr, "PROGRESS %s addr=0x%08" PRIx64 " size=%u word=0x%08x"
            " cpu=%d pc=0x%" PRIx64 " reads=%" PRIu64 " pages=%" PRIu64
            " erases=%" PRIu64 "\n", op, S5M2_UPDATE_STATUS + (uint64_t)off,
            size, word, current_cpu ? current_cpu->cpu_index : -1,
            current_cpu ? ARM_CPU(current_cpu)->env.pc : 0, s->progress_reads,
            s->programmed_pages, s->erased_blocks);
}

static uint64_t s5m2_update_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2MachineState *s = opaque;
    uint32_t word = ldl_le_p(s5m2_update_word());

    if (s->bis.standby) {
        word |= S5M2_APU_STANDBY_ACK;
    }
    if (s->progress_trace) {
        s->progress_reads++;
        if (is_power_of_2(s->progress_reads) || word != s->progress_last_read) {
            s5m2_progress_log(s, "read", off, size, word);
        }
        s->progress_last_read = word;
    }
    return extract32(word, off * 8, size * 8);
}

static void s5m2_update_write(void *opaque, hwaddr off, uint64_t val,
                              unsigned size)
{
    S5M2MachineState *s = opaque;
    uint8_t *ptr = s5m2_update_word();
    uint32_t word = deposit32(ldl_le_p(ptr), off * 8, size * 8, val);

    stl_le_p(ptr, word);
    memory_region_set_dirty(&s5m2_lodram3,
                            S5M2_UPDATE_STATUS - S5M2_RTOS_LODRAM3, 4);
    if (s->progress_trace) {
        s5m2_progress_log(s, "write", off, size, word);
    }
}

/* 抓一帧 shared_commem 前 256 字节，用来找出随安装推进的字段。 */
static void s5m2_commem_snapshot(uint64_t tag)
{
    uint8_t snapshot[0x100];

    /* The shared range may be backed by the main DDR or a RAM tail. */
    if (address_space_read(&address_space_memory, S5M2_COMMEM_BASE,
                           MEMTXATTRS_UNSPECIFIED, snapshot,
                           sizeof(snapshot)) != MEMTX_OK) {
        fprintf(stderr, "COMMEM #%" PRIu64 " unavailable\n", tag);
        return;
    }
    fprintf(stderr, "COMMEM #%" PRIu64, tag);
    for (unsigned i = 0; i < sizeof(snapshot); i++) {
        fprintf(stderr, "%s%02x", (i % 16) ? " " : " | ", snapshot[i]);
    }
    fprintf(stderr, "\n");
}

static const MemoryRegionOps s5m2_update_ops = {
    .read = s5m2_update_read,
    .write = s5m2_update_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/* Minimal Cadence HP-NFC command engine, behind S5M2_NAND_CMD. */
static void s5m2_nand_update_irq(S5M2MachineState *s)
{
    bool complete = s->nand_thread_complete & s->nand_regs[0x154 / 4];
    bool controller = s->nand_intr & s->nand_intr_en & ~BIT(31);
    bool error = s->nand_regs[0x128 / 4] & s->nand_regs[0x130 / 4];

    qemu_set_irq(s->nand_irq,
                 (s->nand_intr_en & BIT(31)) && (complete || controller || error));
}

static uint64_t s5m2_nand_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2MachineState *s = opaque;

    switch (off) {
    case 0x10:
        return s->nand_status_ptr;
    case 0x14:
        return s->nand_thread[s->nand_status_ptr & 0xf];
    case 0x110:
        return s->nand_intr;
    case 0x114:
        return s->nand_intr_en;
    case 0x118:
        return S5M2_NAND_INIT_DONE;
    case 0x120:
        return 0;                       /* no thread busy */
    case 0x138:
        return s->nand_thread_complete;
    default:
        return s->nand_regs[off / sizeof(uint32_t)];
    }
}

static void s5m2_nand_trace(S5M2MachineState *s, uint32_t command)
{
    if (getenv("S5M2_NAND_TRACE")) {
        static int n;
        static int limit;

        if (!limit) {
            limit = getenv("S5M2_NAND_TRACE_MAX") ?
                    atoi(getenv("S5M2_NAND_TRACE_MAX")) : 4000;
        }
        if (n++ < limit) {
            fprintf(stderr, "NANDTRACE cmd=0x%08" PRIx32 " page=0x%" PRIx32
                    " dma=0x%" PRIx32 " xfer=0x%" PRIx32
                    " sizes=0x%" PRIx32 " status=0x%" PRIx32 "\n", command,
                    s->nand_regs[0x04 / 4] & 0xffffff,
                    s->nand_regs[0x08 / 4], s->nand_regs[0x400 / 4],
                    s->nand_regs[0x404 / 4],
                    s->nand_thread[(command >> 24) & 0xf]);
        }
    }
}

static bool s5m2_nand_transfer_pages(S5M2MachineState *s, uint32_t command,
                                     bool program)
{
    MemoryRegion *ram = &s->nand_buffer;
    uint64_t destination = s->nand_regs[0x08 / 4];
    uint32_t transfer = s->nand_regs[0x400 / 4];
    uint32_t sizes = s->nand_regs[0x404 / 4];
    unsigned page = s->nand_regs[0x04 / 4] & 0xffffff;
    unsigned pages = (command & 0xff) + 1;
    uint32_t sectors = transfer & 0xff;
    unsigned column = transfer >> 16;
    unsigned page_length, length;
    const unsigned raw_page = S5M2_NAND_RAW_PAGE;
    uint8_t *buffer;

    if (!sectors) {
        return false;
    }
    page_length = (sectors - 1) * (sizes & 0xffff) + (sizes >> 16);
    if (!page_length || page_length > raw_page) {
        return false;
    }
    if (program && (!s->nand_raw || page >= S5M2_NAND_PAGES ||
                    pages > S5M2_NAND_PAGES - page || column >= raw_page)) {
        return false;
    }
    length = page_length * pages;
    if (destination >= S5M2_NAND_DMA_BASE) {
        /* The flash DMA master sees high DRAM through its 32-bit window. */
        uint64_t window = ldq_le_p(memory_region_get_ram_ptr(&s->nand_dma_window));
        destination += S5M2_LOWRAM_BASE - S5M2_NAND_DMA_BASE +
                       (window & 0x380000000ULL);
        if (destination >= S5M2_RAM_BASE) {
            ram = MACHINE(s)->ram;
            destination -= S5M2_RAM_BASE;
        } else {
            ram = &s->lowram;
            destination -= S5M2_LOWRAM_BASE;
        }
    } else if (destination >= S5M2_NAND_BUFFER_BASE) {
        destination -= S5M2_NAND_BUFFER_BASE;
    } else if (destination >= 0x08200000 && destination + length <= 0x08220000 &&
               memory_region_is_mapped(&s5m2_lodram1)) {
        /* Loader1 reads training data directly into its on-chip SRAM. */
        ram = &s5m2_lodram1;
        destination -= S5M2_RTOS_LODRAM1;
    } else {
        return false;
    }
    if (destination + length > memory_region_size(ram)) {
        return false;
    }
    buffer = (uint8_t *)memory_region_get_ram_ptr(ram) + destination;
    if (!program) {
        memset(buffer, 0xff, length);
    }
    if (s->nand_raw && column < raw_page && page < S5M2_NAND_PAGES) {
        uint8_t *raw = s->nand_raw;
        unsigned skip = s->nand_regs[0x100c / 4] & 0xff;
        unsigned skip_column = s->nand_regs[0x1010 / 4] & 0xffffff;
        unsigned before_skip = skip_column > column ?
                               MIN(page_length, skip_column - column) : 0;
        unsigned count = MIN(pages, S5M2_NAND_PAGES - page);

        for (unsigned i = 0; i < count; i++) {
            uint8_t *flash = raw + (page + i) * raw_page;
            uint8_t *dma = buffer + i * page_length;
            unsigned prefix = MIN(before_skip, raw_page - column);
            unsigned tail = column + prefix + skip;
            unsigned suffix = tail < raw_page ?
                              MIN(page_length - prefix, raw_page - tail) : 0;

            if (program) {
                for (unsigned j = 0; j < prefix; j++) {
                    flash[column + j] &= dma[j];
                }
                for (unsigned j = 0; j < suffix; j++) {
                    flash[tail + j] &= dma[prefix + j];
                }
            } else {
                memcpy(dma, flash + column, prefix);
                if (suffix) {
                    memcpy(dma + prefix, flash + tail, suffix);
                }
            }
        }
    }
    if (!program) {
        memory_region_set_dirty(ram, destination, length);
    }
    return true;
}

static bool s5m2_nand_erase_block(S5M2MachineState *s)
{
    unsigned page = s->nand_regs[0x04 / 4] & 0xffffff;
    unsigned start = QEMU_ALIGN_DOWN(page, S5M2_NAND_BLOCK_PAGES);
    uint8_t *raw;

    if (!s->nand_raw || page >= S5M2_NAND_PAGES) {
        return false;
    }
    raw = s->nand_raw;
    memset(raw + start * S5M2_NAND_RAW_PAGE, 0xff,
           S5M2_NAND_BLOCK_PAGES * S5M2_NAND_RAW_PAGE);
    return true;
}

static void s5m2_nand_write(void *opaque, hwaddr off, uint64_t value,
                            unsigned size)
{
    S5M2MachineState *s = opaque;

    switch (off) {
    case 0x10:
        s->nand_status_ptr = value & 0xf;
        return;
    case 0x110:
        s->nand_intr &= ~(uint32_t)value;
        break;
    case 0x114:
        s->nand_intr_en = value;
        break;
    case 0x128: /* Thread error interrupt status */
    case 0x14c: /* V3.7 also acknowledges this thread event bank by writing ones. */
        s->nand_regs[off / 4] &= ~(uint32_t)value;
        break;
    case 0x138:
        s->nand_thread_complete &= ~(uint32_t)value;
        break;
    default:
        s->nand_regs[off / sizeof(uint32_t)] = value;
        break;
    }
    if (off == 0x00) {
        unsigned thread = (value >> 24) & 0xf;
        bool ok = true;

        switch (value & 0xc020ff00) {
        case 0x40202200:
            ok = s5m2_nand_transfer_pages(s, value, false);
            break;
        case 0x40202100:
            ok = s5m2_nand_transfer_pages(s, value, true);
            if (ok && s->progress_trace) {
                s->programmed_pages += (value & 0xff) + 1;
            }
            break;
        case 0x40001000:
            ok = s5m2_nand_erase_block(s);
            if (ok && s->progress_trace) {
                s->erased_blocks++;
                if (is_power_of_2(s->erased_blocks)) {
                    s5m2_progress_log(s, "erase", 0, 4,
                                      ldl_le_p(s5m2_update_word()));
                    s5m2_commem_snapshot(s->erased_blocks);
                }
            }
            break;
        }
        if (!ok) {
            s->nand_regs[0x128 / 4] |= BIT(thread);
        }
        s->nand_thread[thread] = ok ? 0x8000 : 0xc000;
        s5m2_nand_trace(s, value);
        s->nand_thread_complete |= BIT(thread);
        if ((value >> 30) == 0) {
            s->nand_intr |= BIT(16); /* CDMA engine idle */
        }
        if (s->nand_irq) {
            s5m2_rtos_irq_group1(S5M2_NAND_SPI + S5M2_GIC_INTERNAL);
        }
    }
    s5m2_nand_update_irq(s);
}

static void s5m2_adc_complete(S5M2Adc *adc)
{
    uint32_t channels = adc->regs[0] & 0xff;
    const uint16_t input[8] = {
        [0] = 0x206, /* Thermistor, 298 K in the firmware's ADC table. */
        [2] = adc->battery_sample,
        [3] = 0x206, /* Temperature input used by the overheat monitor. */
        [4] = 0x206, /* Temperature input used by the overheat monitor. */
    };

    for (unsigned i = 0; i < ARRAY_SIZE(input); i++) {
        adc->regs[4 + i] = (channels & BIT(i)) ? input[i] : 0;
    }
    adc->regs[0] &= ~S5M2_ADC_START;
    adc->regs[3] |= S5M2_ADC_DONE;
    qemu_irq_raise(adc->irq);
}

static uint64_t s5m2_adc_read(void *opaque, hwaddr offset, unsigned size)
{
    S5M2Adc *adc = opaque;

    return adc->regs[offset / sizeof(uint32_t)];
}

static void s5m2_adc_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    S5M2Adc *adc = opaque;

    adc->regs[offset / sizeof(uint32_t)] = value;
    if (offset == 0 && (value & S5M2_ADC_START)) {
        s5m2_rtos_irq_group1(S5M2_ADC_INTID);
        s5m2_adc_complete(adc);
    } else if (offset == 0xc && !(value & S5M2_ADC_DONE)) {
        qemu_irq_lower(adc->irq);
    }
}

static const MemoryRegionOps s5m2_adc_ops = {
    .read = s5m2_adc_read,
    .write = s5m2_adc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * 显示通路的极简模型（0x16480000，4 个通道 × 0x4000）。
 *
 * Bit 16 drives the LCD vertical blank callback. Bit 24 wakes the native
 * AVIO worker that processes output updates and completes queued flips.
 */
static void s5m2_disp_update_vblank(S5M2MachineState *s)
{
    uint32_t *regs = &s->disp.regs[S5M2_LCD_CHANNEL * S5M2_DISP_REGS];
    uint32_t enabled = regs[S5M2_DISP_IRQ_ENABLE / 4] & S5M2_LCD_TIMING_IRQS;
    bool running = (regs[S5M2_DISP_KICK / 4] & 1) && enabled;

    qemu_set_irq(s->disp.irq, running && (regs[S5M2_DISP_IRQ_STATUS / 4] & enabled));
    if (running && !timer_pending(&s->disp.vblank_timer)) {
        timer_mod(&s->disp.vblank_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  NANOSECONDS_PER_SECOND / S5M2_LCD_REFRESH_HZ);
    } else if (!running) {
        timer_del(&s->disp.vblank_timer);
    }
}

static void s5m2_disp_vblank(void *opaque)
{
    S5M2MachineState *s = opaque;
    uint32_t *regs = &s->disp.regs[S5M2_LCD_CHANNEL * S5M2_DISP_REGS];
    uint32_t events = regs[S5M2_DISP_IRQ_ENABLE / 4] & S5M2_LCD_TIMING_IRQS;

    if (events & ~regs[S5M2_DISP_IRQ_STATUS / 4]) {
        /* The RTOS LCD handler receives this interrupt on its primary core. */
        if (!s->loader1_board) {
            address_space_stq_le(&address_space_memory,
                                 S5M2_GICD_BASE + 0x6000 + S5M2_LCD_INTID * 8,
                                 0, MEMTXATTRS_UNSPECIFIED, NULL);
        }
        s5m2_rtos_irq_group1(S5M2_LCD_INTID);
        regs[S5M2_DISP_IRQ_STATUS / 4] |= events;
    }
    s5m2_disp_update_vblank(s);
}

static uint64_t s5m2_disp_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2MachineState *s = opaque;
    uint32_t *regs = s->disp.regs;

    if (off + size > S5M2_DISP_CHANNELS * S5M2_DISP_STRIDE) {
        return 0;
    }
    if (getenv("S5M2_DISP_STATE") && (off % S5M2_DISP_STRIDE) == S5M2_DISP_STATE) {
        return strtoul(getenv("S5M2_DISP_STATE"), NULL, 0);
    }
    if (getenv("S5M2_DISP_TRACE")) {
        static int n;

        if (n++ < 4000) {
            fprintf(stderr, "DISPTRACE read  off=0x%04" HWADDR_PRIx
                    " -> 0x%" PRIx32 "\n", off, regs[off / 4]);
        }
    }
    return regs[off / 4];
}

static void s5m2_disp_write(void *opaque, hwaddr off, uint64_t value,
                            unsigned size)
{
    S5M2MachineState *s = opaque;
    uint32_t *regs = s->disp.regs;
    unsigned channel = off / S5M2_DISP_STRIDE;
    unsigned reg = off % S5M2_DISP_STRIDE;

    if (off + size > S5M2_DISP_CHANNELS * S5M2_DISP_STRIDE) {
        return;
    }
    if (channel == S5M2_LCD_CHANNEL && reg == S5M2_DISP_IRQ_STATUS) {
        regs[off / 4] &= ~(uint32_t)value;
    } else {
        regs[off / 4] = value;
    }
    if (getenv("S5M2_DISP_TRACE")) {
        static int n;

        /* 地址类写入（0x4xxxxxxxx）单独标记，找帧缓冲基址用。 */
        if ((value >> 32) == 4 || value >= 0x40000000ULL) {
            fprintf(stderr, "DISPTRACE addr-like off=0x%04" HWADDR_PRIx
                    " val=0x%" PRIx64 "\n", off, value);
        } else if (n++ < 4000) {
            fprintf(stderr, "DISPTRACE write off=0x%04" HWADDR_PRIx
                    " val=0x%" PRIx64 "\n", off, value);
        }
    }
    if (reg == S5M2_DISP_KICK && (value & 1)) {
        uint32_t *state = &regs[channel * S5M2_DISP_REGS + S5M2_DISP_STATE / 4];

        *state = (*state & ~0x3u) | 0x2u;
    }
    if (channel == S5M2_LCD_CHANNEL &&
        (reg == S5M2_DISP_KICK || reg == S5M2_DISP_IRQ_ENABLE ||
         reg == S5M2_DISP_IRQ_STATUS)) {
        s5m2_disp_update_vblank(s);
    }
}

static const MemoryRegionOps s5m2_disp_ops = {
    .read = s5m2_disp_read,
    .write = s5m2_disp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    /* IM_DISP_Set_Addr uses 64-bit stores for the Y and C bank addresses. */
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_create_disp(S5M2MachineState *s, MemoryRegion *sysmem)
{
    /* 实验模型：默认不启用，避免掩盖真实行为；S5M2_DISP=1 打开。 */
    if (!getenv("S5M2_DISP")) {
        return;
    }
    s->disp.irq = qdev_get_gpio_in(DEVICE(&s->gic),
                                  S5M2_LCD_INTID - S5M2_GIC_INTERNAL);
    s->fb.lcd_regs = &s->disp.regs[S5M2_LCD_CHANNEL * S5M2_DISP_REGS];
    timer_init_ns(&s->disp.vblank_timer, QEMU_CLOCK_VIRTUAL, s5m2_disp_vblank, s);
    memory_region_init_io(&s->disp.mmio, OBJECT(s), &s5m2_disp_ops, s,
                          "s5m2.disp", sizeof(s->disp.regs));
    memory_region_add_subregion_overlap(sysmem, S5M2_DISP_BASE, &s->disp.mmio, 1);
    info_report("s5m2: 显示通路实验模型 @0x%llx（4 通道 × 0x4000）",
                (unsigned long long)S5M2_DISP_BASE);
}

static void s5m2_create_adc(S5M2MachineState *s, MemoryRegion *sysmem)
{
    S5M2Adc *adc = &s->adc;

    adc->irq = qdev_get_gpio_in(DEVICE(&s->gic),
                                S5M2_ADC_INTID - S5M2_GIC_INTERNAL);
    memory_region_init_io(&adc->mmio, OBJECT(s), &s5m2_adc_ops, adc,
                          "s5m2.adc", sizeof(adc->regs));
    memory_region_add_subregion_overlap(sysmem, S5M2_ADC_BASE, &adc->mmio, 1);
}

static void s5m2_i2c_update_irq(S5M2I2c *bus)
{
    bool pending = bus->regs[S5M2_I2C_ISR / 4] &
                   ~bus->regs[S5M2_I2C_IMR / 4];

    if (pending) {
        s5m2_rtos_irq_group1(S5M2_I2C_SPI + bus->channel + S5M2_GIC_INTERNAL);
    }
    qemu_set_irq(bus->irq, pending);
}

static void s5m2_i2c_transfer(S5M2I2c *bus, unsigned address)
{
    uint32_t *regs = bus->regs;
    bool receive = regs[S5M2_I2C_CR / 4] & S5M2_I2C_RECEIVE;
    S5M2I2cPeripheral *peripheral = NULL;

    for (unsigned i = 0; i < bus->peripheral_count; i++) {
        if (bus->peripherals[i].address == address) {
            peripheral = &bus->peripherals[i];
            break;
        }
    }

    if (bus->trace) {
        fprintf(stderr, "S5M2_I2C ch=%u address=0x%02x %s %s",
                bus->channel, address, peripheral ? "ACK" : "NACK",
                receive ? "read" : "write");
        if (receive) {
            fprintf(stderr, " %u bytes", regs[S5M2_I2C_SIZE / 4]);
        } else {
            for (unsigned i = 0; i < bus->tx_count; i++) {
                fprintf(stderr, " %02x", bus->tx[i]);
            }
        }
        fputc('\n', stderr);
    }

    bus->rx_count = 0;
    bus->rx_device = peripheral;
    if (peripheral && receive) {
        bus->rx_count = regs[S5M2_I2C_SIZE / 4];
    } else if (peripheral && bus->tx_count) {
        /* The first byte selects a register. Remaining bytes auto-increment. */
        peripheral->reg = bus->tx[0];
        for (unsigned i = 1; i < bus->tx_count; i++) {
            uint8_t reg = peripheral->reg++;

            if (reg || !peripheral->device_id) {
                peripheral->data[reg] = bus->tx[i];
            }
        }
    }
    bus->tx_count = 0;
    regs[S5M2_I2C_SIZE / 4] = 0;
    bus->bus_active = peripheral && (regs[S5M2_I2C_CR / 4] & S5M2_I2C_HOLD);
    regs[S5M2_I2C_ISR / 4] |= peripheral ? S5M2_I2C_COMPLETE : S5M2_I2C_NACK;
}

static uint64_t s5m2_i2c_read(void *opaque, hwaddr offset, unsigned size)
{
    S5M2I2c *bus = opaque;

    switch (offset) {
    case S5M2_I2C_SR:
        return (bus->bus_active ? S5M2_I2C_BUS_ACTIVE : 0) |
               (bus->rx_count ? S5M2_I2C_RX_VALID : 0) |
               (bus->tx_count ? S5M2_I2C_TX_VALID : 0);
    case S5M2_I2C_DATA:
        if (bus->rx_count) {
            bus->rx_count--;
            return bus->rx_device->data[bus->rx_device->reg++];
        }
        return 0;
    case S5M2_I2C_SIZE:
        return bus->regs[S5M2_I2C_CR / 4] & S5M2_I2C_RECEIVE
               ? bus->regs[S5M2_I2C_SIZE / 4] : bus->tx_count;
    default:
        return offset / 4 < ARRAY_SIZE(bus->regs) ? bus->regs[offset / 4] : 0;
    }
}

static void s5m2_i2c_write(void *opaque, hwaddr offset, uint64_t value,
                          unsigned size)
{
    S5M2I2c *bus = opaque;
    uint32_t *regs = bus->regs;

    switch (offset) {
    case S5M2_I2C_CR:
        regs[offset / 4] = value & ~S5M2_I2C_CLEAR_FIFO;
        if (value & S5M2_I2C_CLEAR_FIFO) {
            bus->tx_count = 0;
            bus->rx_count = 0;
            regs[S5M2_I2C_SIZE / 4] = 0;
        }
        if (!(value & S5M2_I2C_HOLD)) {
            bus->bus_active = false;
        }
        break;
    case S5M2_I2C_ADDR:
        regs[offset / 4] = value & 0x3ff;
        /* The RTOS starts its transfers with HOLD set. */
        s5m2_i2c_transfer(bus, regs[offset / 4]);
        break;
    case S5M2_I2C_DATA:
        if (bus->tx_count < ARRAY_SIZE(bus->tx)) {
            bus->tx[bus->tx_count++] = value;
        } else {
            regs[S5M2_I2C_ISR / 4] |= S5M2_I2C_TX_OVERFLOW;
        }
        break;
    case S5M2_I2C_SIZE:
        regs[offset / 4] = value & 0xff;
        break;
    case S5M2_I2C_ISR:
        regs[offset / 4] &= ~value;
        break;
    case S5M2_I2C_IER:
        regs[S5M2_I2C_IMR / 4] &= ~(value & S5M2_I2C_IRQ_MASK);
        break;
    case S5M2_I2C_IDR:
        regs[S5M2_I2C_IMR / 4] |= value & S5M2_I2C_IRQ_MASK;
        break;
    case S5M2_I2C_IMR:
    case S5M2_I2C_SR:
        break;
    default:
        if (offset / 4 < ARRAY_SIZE(bus->regs)) {
            regs[offset / 4] = value;
        }
        break;
    }
    s5m2_i2c_update_irq(bus);
}

static const MemoryRegionOps s5m2_i2c_ops = {
    .read = s5m2_i2c_read,
    .write = s5m2_i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_i2c_reset(void *opaque)
{
    S5M2I2c *bus = opaque;

    memset(bus->regs, 0, sizeof(bus->regs));
    bus->regs[S5M2_I2C_IMR / 4] = S5M2_I2C_IRQ_MASK;
    bus->tx_count = 0;
    bus->rx_count = 0;
    bus->rx_device = NULL;
    bus->bus_active = false;
    for (unsigned i = 0; i < bus->peripheral_count; i++) {
        S5M2I2cPeripheral *peripheral = &bus->peripherals[i];

        peripheral->reg = 0;
        memset(peripheral->data, 0, sizeof(peripheral->data));
        peripheral->data[0] = peripheral->device_id;
    }
    qemu_irq_lower(bus->irq);
}

static void s5m2_create_i2c(S5M2MachineState *s, MemoryRegion *sysmem)
{
    if (!getenv("S5M2_I2C")) {
        return;
    }
    /* Startup register emulation for the peripherals observed on the bus. */
    s->i2c_peripherals[0].address = 0x38;
    s->i2c_peripherals[1].address = 0x53;
    s->i2c_peripherals[1].device_id = 0xe5; /* ADXL345-compatible DEVID. */
    s->i2c_peripherals[2].address = 0x6b;
    s->i2c[0].peripherals = &s->i2c_peripherals[0];
    s->i2c[0].peripheral_count = 2;
    s->i2c[1].peripherals = &s->i2c_peripherals[2];
    s->i2c[1].peripheral_count = 1;
    for (unsigned i = 0; i < ARRAY_SIZE(s->i2c); i++) {
        S5M2I2c *bus = &s->i2c[i];

        bus->channel = i;
        bus->irq = qdev_get_gpio_in(DEVICE(&s->gic), S5M2_I2C_SPI + i);
        bus->trace = getenv("S5M2_I2C_TRACE") != NULL;
        memory_region_init_io(&bus->mmio, OBJECT(s), &s5m2_i2c_ops, bus,
                              "s5m2.i2c", S5M2_I2C_STRIDE);
        memory_region_add_subregion_overlap(sysmem,
            S5M2_I2C_BASE + i * S5M2_I2C_STRIDE, &bus->mmio, 1);
        qemu_register_reset(s5m2_i2c_reset, bus);
    }
}

static void s5m2_csio_update_irqs(S5M2Csio *csio)
{
    uint8_t control = csio->regs[MLB_USIO_REG_SCR];
    bool rx = (control & MLB_USIO_SCR_RIE) && csio->rx_count;
    bool tx = control & (MLB_USIO_SCR_TIE | MLB_USIO_SCR_TBIE);

    if (rx) {
        s5m2_rtos_irq_group1(S5M2_CSIO8_RX_INTID);
    }
    if (tx) {
        s5m2_rtos_irq_group1(S5M2_CSIO8_TX_INTID);
    }
    qemu_set_irq(csio->irq_rx, rx);
    qemu_set_irq(csio->irq_tx, tx);
}

static uint64_t s5m2_csio_read(void *opaque, hwaddr offset, unsigned size)
{
    S5M2Csio *csio = opaque;
    uint8_t ssr = MLB_USIO_SSR_TBI | MLB_USIO_SSR_TDRE;

    switch (offset) {
    case MLB_USIO_REG_SSR:
        return ssr | (csio->rx_count ? MLB_USIO_SSR_RDRF : 0);
    case MLB_USIO_REG_DR:
        if (csio->rx_count) {
            csio->rx_count--;
            s5m2_csio_update_irqs(csio);
        }
        /* The unconnected synchronous input is pulled high. */
        return size == 1 ? UINT8_MAX : UINT16_MAX;
    case MLB_USIO_REG_FCR + 1:
        return csio->regs[offset] | BIT(2);
    case MLB_USIO_REG_FBYTE:
        return csio->rx_count << 8;
    default:
        return size == 1 ? csio->regs[offset] : lduw_le_p(csio->regs + offset);
    }
}

static void s5m2_csio_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    S5M2Csio *csio = opaque;

    if (offset == MLB_USIO_REG_DR) {
        if ((csio->regs[MLB_USIO_REG_SCR] & MLB_USIO_SCR_RXE) &&
            csio->rx_count < UINT8_MAX) {
            csio->rx_count++;
        }
        s5m2_csio_update_irqs(csio);
        return;
    }
    if ((offset == MLB_USIO_REG_SCR && (value & MLB_USIO_SCR_UPCL)) ||
        (offset == MLB_USIO_REG_FCR &&
         (value & (MLB_USIO_FCR_FCL1 | MLB_USIO_FCR_FCL2)))) {
        csio->rx_count = 0;
    }
    if (offset == MLB_USIO_REG_SCR) {
        value &= ~MLB_USIO_SCR_UPCL;
    }
    if (size == 1) {
        csio->regs[offset] = value;
    } else {
        stw_le_p(csio->regs + offset, value);
    }
    s5m2_csio_update_irqs(csio);
}

static const MemoryRegionOps s5m2_csio_ops = {
    .read = s5m2_csio_read,
    .write = s5m2_csio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 2 },
};

static void s5m2_create_csio(S5M2MachineState *s, MemoryRegion *sysmem)
{
    s->csio.irq_rx = qdev_get_gpio_in(DEVICE(&s->gic),
                                     S5M2_CSIO8_RX_INTID - S5M2_GIC_INTERNAL);
    s->csio.irq_tx = qdev_get_gpio_in(DEVICE(&s->gic),
                                     S5M2_CSIO8_TX_INTID - S5M2_GIC_INTERNAL);
    memory_region_init_io(&s->csio.mmio, OBJECT(s), &s5m2_csio_ops, &s->csio,
                          "s5m2.csio8", sizeof(s->csio.regs));
    memory_region_add_subregion_overlap(sysmem, S5M2_CSIO8_BASE, &s->csio.mmio, 1);
}

static uint64_t s5m2_bis_read(void *opaque, hwaddr offset, unsigned size)
{
    S5M2Bis *bis = opaque;

    return size == 8 ? ldq_le_p(bis->regs + offset) : ldl_le_p(bis->regs + offset);
}

/* The APU and the RTOS exchange four little-endian halfwords per slot.
 * Indices count publications across wraps. One slot remains free. */
static void s5m2_bis_process(S5M2Bis *bis)
{
    S5M2BisRing *tx = &bis->rings[0], *rx = &bis->rings[1];
    uint32_t count = ldl_le_p(&tx->producer), consumed = ldl_le_p(&tx->consumer);
    uint32_t produced = ldl_le_p(&rx->producer);
    uint32_t mask = S5M2_BIS_SLOTS - 1;

    if (!bis->online || count - consumed > mask) {
        return;
    }
    while (consumed != count) {
        uint8_t *slot = tx->slots[consumed & mask];
        uint16_t op = lduw_le_p(slot);

        if (op == 0xa2) {
            /* The stock driver follows a servo mode change with GET_STATUS. */
            bis->servo_state = lduw_le_p(slot + 2) == 1 ? 3 : 0;
        } else if (op == 0x21 || op == 0x22 || op == 0x23 || op == 0x26) {
            uint8_t *reply = rx->slots[produced & mask];

            if (((produced + 1) & mask) == (ldl_le_p(&rx->consumer) & mask)) {
                break;
            }
            /* Idle diagnostics (21), servo status (22), raw gyro temperature
             * (23) and gyro type (26). In the V3.7 type 0x200 calibration,
             * a zero raw temperature represents 25 degrees Celsius. */
            stq_le_p(reply, op);
            if (op == 0x22) {
                stw_le_p(reply + 2, bis->servo_state);
            } else if (op == 0x26) {
                stw_le_p(reply + 2, 0x200);
            } else if (op == 0x23 && bis->servo_state) {
                /* V3.7's shutter worker waits for the first APU output.
                 * Advertise an available sample only after it is produced. */
                uint8_t *data = memory_region_get_ram_ptr(&bis->data);

                stw_le_p(data + S5M2_BIS_OUTPUT_HEADER, 1);
                memory_region_set_dirty(&bis->data, S5M2_BIS_OUTPUT_HEADER, 2);
            }
            stl_le_p(&rx->producer, ++produced);
        }
        stl_le_p(&tx->consumer, ++consumed);
    }
}

static uint64_t s5m2_bis_queue_read(void *opaque, hwaddr offset, unsigned size)
{
    S5M2Bis *bis = opaque;

    return ldn_le_p((uint8_t *)bis->rings + offset, size);
}

static void s5m2_bis_queue_write(void *opaque, hwaddr offset, uint64_t value,
                                 unsigned size)
{
    S5M2Bis *bis = opaque;
    size_t publish = offsetof(S5M2BisRing, producer);
    size_t release = sizeof(S5M2BisRing) + offsetof(S5M2BisRing, consumer);

    stn_le_p((uint8_t *)bis->rings + offset, size, value);
    if ((offset <= publish && offset + size >= publish + 4) ||
        (offset <= release && offset + size >= release + 4)) {
        s5m2_bis_process(bis);
    }
}

static const MemoryRegionOps s5m2_bis_queue_ops = {
    .read = s5m2_bis_queue_read,
    .write = s5m2_bis_queue_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 8 },
};

static void s5m2_bis_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    S5M2Bis *bis = opaque;

    if (size == 8) {
        stq_le_p(bis->regs + offset, value);
    } else {
        stl_le_p(bis->regs + offset, value);
    }
    if (offset == 4 && (value & 1)) {
        /* Once configuration is submitted, the mailbox carries a pointer. */
        stq_le_p(bis->regs + 8, S5M2_BIS_DATA_BASE + S5M2_BIS_REPLY);
        bis->online = true;
        s5m2_bis_process(bis);
    }
    if (offset == S5M2_BIS_STANDBY) {
        /* The stabilizer APU is idle once its commands have been serviced. */
        s5m2_bis_process(bis);
        bis->standby = value & BIT(0);
    }
}

static const MemoryRegionOps s5m2_bis_ops = {
    .read = s5m2_bis_read,
    .write = s5m2_bis_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 8 },
};

static void s5m2_bis_reset(void *opaque)
{
    S5M2Bis *bis = opaque;

    memset(bis->regs, 0, sizeof(bis->regs));
    memset(bis->rings, 0, sizeof(bis->rings));
    bis->online = false;
    bis->standby = false;
    bis->servo_state = 0;
    stw_le_p((uint8_t *)memory_region_get_ram_ptr(&bis->data) + S5M2_BIS_OUTPUT_HEADER, 0);
    stl_le_p(bis->regs, 1);
    stl_le_p(bis->regs + 0xc, S5M2_BIS_CONFIG / 2);
    stl_le_p(bis->regs + 0x10, S5M2_BIS_WORK / 2);
}

static void s5m2_create_bis(S5M2MachineState *s, MemoryRegion *sysmem)
{
    S5M2Bis *bis = &s->bis;
    uint8_t *data;

    /* Provide the idle APU's shared-memory handshake without motion input. */
    memory_region_init_ram(&bis->data, NULL, "s5m2.bis-data",
                           S5M2_BIS_DATA_SIZE, &error_fatal);
    data = memory_region_get_ram_ptr(&bis->data);
    stl_le_p(data + S5M2_BIS_REPLY + 0x60, S5M2_BIS_OUTPUT / 2);
    if (getenv("S5M2_BIS_SPI")) {
        /*
         * Initialization markers provided by the idle APU. The RTOS checks
         * the config header and the boundaries of the shared work buffers.
         */
        stw_le_p(data + S5M2_BIS_CONFIG + 0x70, 0x1234);
        stl_le_p(data + S5M2_BIS_WORK + 0x160, 0x1234);
        stl_le_p(data + S5M2_BIS_WORK + 0x164c, 0x5678);
        stl_le_p(data + S5M2_BIS_WORK + 0x2528, 0x9012);
        stl_le_p(data + S5M2_BIS_WORK + 0x27b0, 0x3456);
        stl_le_p(data + S5M2_BIS_WORK + 0x297c, 0x7890);
        stl_le_p(data + S5M2_BIS_WORK + 0x6964, 0x5678);
        QEMU_BUILD_BUG_ON(sizeof(S5M2BisRing) != 0x208);
        memory_region_init_io(&bis->queue_mmio, OBJECT(s), &s5m2_bis_queue_ops,
                              bis, "s5m2.bis-queues", sizeof(bis->rings));
        memory_region_add_subregion_overlap(&bis->data, S5M2_BIS_COMMANDS,
                                            &bis->queue_mmio, 1);
    }
    memory_region_add_subregion(sysmem, S5M2_BIS_DATA_BASE, &bis->data);

    qemu_register_reset(s5m2_bis_reset, bis);
    memory_region_init_io(&bis->mailbox, OBJECT(s), &s5m2_bis_ops, bis,
                          "s5m2.bis-mailbox", sizeof(bis->regs));
    memory_region_add_subregion_overlap(sysmem, S5M2_BIS_DATA_BASE + S5M2_BIS_MAILBOX,
                                        &bis->mailbox, 1);
}

/* SPI1 connects to the SambaZ controller in the image stabilizer. */
static void s5m2_bis_spi_exchange(S5M2BisSpi *spi, uint32_t data)
{
    const unsigned width_field = extract32(spi->regs[0x10 / 4], 8, 5);
    unsigned pos = spi->command_size;

    spi->response = 0;
    spi->rx_ready = true;
    if (width_field > 15) {
        if (spi->upload_remaining >= 4) {
            /* The driver sends the uploaded image as big-endian words. */
            spi->checksum += data;
            spi->upload_remaining -= 4;
        }
        return;
    }

    spi->command[pos] = data;
    if (pos == 2 || pos == 3) {
        if (spi->command[0] == 0x66) {
            spi->response = extract32(spi->checksum, (pos - 2) * 8, 8);
        } else if (spi->command[0] == 0x67) {
            spi->response = extract32(spi->checksum, (pos - 2) * 8 + 16, 8);
        }
    }
    if (++spi->command_size < sizeof(spi->command)) {
        return;
    }
    spi->command_size = 0;

    switch (spi->command[0]) {
    case 0xe4: /* Set upload byte count. */
        spi->upload_length = spi->command[1] |
                             (spi->command[2] << 8) |
                             (spi->command[3] << 16);
        break;
    case 0xe1: /* Start a new upload. */
        spi->checksum = 0;
        spi->upload_remaining = spi->upload_length;
        break;
    }
}

static uint64_t s5m2_bis_spi_read(void *opaque, hwaddr offset, unsigned size)
{
    S5M2BisSpi *spi = opaque;

    switch (offset) {
    case 0x04:
        spi->rx_ready = false;
        return spi->response;
    case 0x14:
        return spi->rx_ready ? 0 : BIT(5); /* RX FIFO empty. */
    case 0x4c:
        return spi->rx_ready ? BIT(8) : 0; /* FIFO fill levels. */
    default:
        return spi->regs[offset / 4];
    }
}

static void s5m2_bis_spi_write(void *opaque, hwaddr offset, uint64_t data,
                              unsigned size)
{
    S5M2BisSpi *spi = opaque;

    if (offset == 0x00) {
        s5m2_bis_spi_exchange(spi, data);
    } else {
        spi->regs[offset / 4] = data;
    }
}

static const MemoryRegionOps s5m2_bis_spi_ops = {
    .read = s5m2_bis_spi_read,
    .write = s5m2_bis_spi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_bis_spi_reset(void *opaque)
{
    S5M2BisSpi *spi = opaque;

    memset(spi->regs, 0, sizeof(spi->regs));
    spi->checksum = 0;
    spi->upload_length = 0;
    spi->upload_remaining = 0;
    spi->command_size = 0;
    spi->response = 0;
    spi->rx_ready = false;
}

static void s5m2_create_bis_spi(S5M2MachineState *s, MemoryRegion *sysmem)
{
    if (!getenv("S5M2_BIS_SPI")) {
        return;
    }
    memory_region_init_io(&s->bis_spi.mmio, OBJECT(s), &s5m2_bis_spi_ops,
                          &s->bis_spi, "s5m2.bis-spi", sizeof(s->bis_spi.regs));
    memory_region_add_subregion_overlap(sysmem, S5M2_BIS_SPI_BASE,
                                        &s->bis_spi.mmio, 1);
    qemu_register_reset(s5m2_bis_spi_reset, &s->bis_spi);
}

static const MemoryRegionOps s5m2_nand_ops = {
    .read = s5m2_nand_read,
    .write = s5m2_nand_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_export_settings(const char *kind, const char *path,
                                 const char *data, size_t size)
{
    g_autoptr(GError) error = NULL;

    if (!g_file_set_contents_full(path, data, size,
                                  G_FILE_SET_CONTENTS_CONSISTENT |
                                  G_FILE_SET_CONTENTS_DURABLE, 0600, &error)) {
        error_report("s5m2: cannot export %s: %s", kind, error->message);
    }
}

static void s5m2_close_nand(Notifier *notifier, void *opaque)
{
    S5M2MachineState *s = container_of(notifier, S5M2MachineState, nand_close);
    const char *settings_output = getenv("S5M2_EEPROM_OW_OUT");
    const char *rtc_output = getenv("S5M2_RTC_OUT");

    if (settings_output) {
        /* The firmware keeps the 128 KiB overwrite EEPROM in this RAM
         * window. Closing QEMU can precede the camera's own save to NAND. */
        g_autofree uint8_t *settings = g_malloc(128 * KiB);

        cpu_physical_memory_read(0x40f810000ULL, settings, 128 * KiB);
        s5m2_export_settings("EEPROM settings", settings_output,
                             (const char *)settings, 128 * KiB);
    }
    if (rtc_output) {
        char offset[32] = "";

        if (s->micon_rtc.valid) {
            g_snprintf(offset, sizeof(offset), "%" PRId64 "\n", s->micon_rtc.offset);
        }
        s5m2_export_settings("Micon RTC", rtc_output, offset, strlen(offset));
    }

    if (s->nand_writeback &&
        qemu_msync(s->nand_raw, S5M2_NAND_RAW_SIZE, s->nand_fd) < 0) {
        error_report("s5m2: cannot flush raw NAND: %s", strerror(errno));
    }
    if (s->nand_from_sd) {
        g_free(s->nand_raw);
    } else {
        munmap(s->nand_raw, S5M2_NAND_RAW_SIZE);
        close(s->nand_fd);
    }
    s->nand_raw = NULL;
}

static void s5m2_open_nand(S5M2MachineState *s, const char *path)
{
    struct stat st;
    int ret;

    s->nand_writeback = getenv("S5M2_NAND_WRITEBACK") != NULL;
    s->nand_fd = qemu_open_old(path, s->nand_writeback ? O_RDWR : O_RDONLY);
    if (s->nand_fd < 0 || fstat(s->nand_fd, &st) < 0) {
        error_report("s5m2: cannot open raw NAND %s: %s", path, strerror(errno));
        exit(EXIT_FAILURE);
    }
    if (!S_ISREG(st.st_mode) || st.st_size != (off_t)S5M2_NAND_RAW_SIZE) {
        error_report("s5m2: raw NAND must be a file with %u pages of %u+%u bytes",
                     S5M2_NAND_PAGES, S5M2_NAND_PAGE_SIZE, S5M2_NAND_SPARE_SIZE);
        exit(EXIT_FAILURE);
    }
    ret = qemu_lock_fd(s->nand_fd, 0, S5M2_NAND_RAW_SIZE, s->nand_writeback);
    if (ret < 0) {
        error_report("s5m2: cannot lock raw NAND %s: %s", path, strerror(-ret));
        exit(EXIT_FAILURE);
    }

    s->nand_raw = mmap(NULL, S5M2_NAND_RAW_SIZE, PROT_READ | PROT_WRITE,
                      s->nand_writeback ? MAP_SHARED : MAP_PRIVATE,
                      s->nand_fd, 0);
    if (s->nand_raw == MAP_FAILED) {
        error_report("s5m2: cannot map raw NAND %s: %s", path, strerror(errno));
        exit(EXIT_FAILURE);
    }
    s->nand_close.notify = s5m2_close_nand;
    qemu_add_exit_notifier(&s->nand_close);
}

static void s5m2_nand_reset_window(void *opaque)
{
    S5M2MachineState *s = opaque;
    stq_le_p(memory_region_get_ram_ptr(&s->nand_dma_window), 0);
}

static void s5m2_create_nand_geometry(S5M2MachineState *s, MemoryRegion *sysmem)
{
    uint8_t *layout;
    uint8_t *id;

    /* Report a virtual 8-bit SLC device. The firmware reads these values
     * before issuing its first request for data from the NAND media. */
    if (getenv("S5M2_NAND_CMD")) {
        const char *raw_path = getenv("S5M2_NAND_RAW");

        if (raw_path) {
            s5m2_open_nand(s, raw_path);
        }
        /* Loader1 selects the physical 2 GiB window for NAND DMA master 0x1d. */
        memory_region_init_ram(&s->nand_dma_window, NULL, "s5m2.nand-dma-window",
                               8, &error_fatal);
        memory_region_add_subregion(sysmem, 0x140400b0, &s->nand_dma_window);
        qemu_register_reset(s5m2_nand_reset_window, s);
        memory_region_init_io(&s->nand_cmd, OBJECT(s), &s5m2_nand_ops, s,
                              "s5m2.nand-cmd", S5M2_NAND_CMD_SIZE);
        memory_region_add_subregion(sysmem, S5M2_NAND_BASE, &s->nand_cmd);
        memory_region_init_ram(&s->nand_buffer, NULL, "s5m2.nand-buffer",
                               S5M2_NAND_BUFFER_SIZE, &error_fatal);
        memory_region_add_subregion(sysmem, S5M2_NAND_BUFFER_BASE,
                                    &s->nand_buffer);
        info_report("s5m2: NAND 命令引擎已启用（命令立即完成）");
    } else {
        /* Null owner: memory_region_init_rom() only accepts NULL or a DeviceState. */
        memory_region_init_rom(&s->nand_status, NULL, "s5m2.nand-status",
                               4, &error_fatal);
        stl_le_p(memory_region_get_ram_ptr(&s->nand_status), S5M2_NAND_INIT_DONE);
        memory_region_add_subregion(sysmem,
                                    S5M2_NAND_BASE + S5M2_NAND_CTRL_STATUS,
                                    &s->nand_status);
    }
    memory_region_init_rom(&s->nand_layout, NULL, "s5m2.nand-layout",
                           8, &error_fatal);
    layout = memory_region_get_ram_ptr(&s->nand_layout);
    stl_le_p(layout, S5M2_NAND_SPARE_SIZE);
    stl_le_p(layout + 4, (S5M2_NAND_BLOCK_PAGES << 16) | S5M2_NAND_PAGE_SIZE);
    memory_region_add_subregion(sysmem, S5M2_NAND_BASE + S5M2_NAND_LAYOUT,
                                &s->nand_layout);
    memory_region_init_rom(&s->nand_id, NULL, "s5m2.nand-id",
                           8, &error_fatal);
    id = memory_region_get_ram_ptr(&s->nand_id);
    stl_le_p(id, 0x00dc002c);
    stl_le_p(id + 4, 0);
    memory_region_add_subregion(sysmem, S5M2_NAND_BASE + S5M2_NAND_DEVICE_ID,
                                &s->nand_id);
}

static void s5m2_tick_update_irq(S5M2ReloadTimer *tick)
{
    qemu_set_irq(tick->irq, (tick->control & S5M2_TICK_IRQ_EN) &&
                            (tick->control & S5M2_TICK_UNDERFLOW));
}

/* The 54 MHz peripheral clock is divided by 2, 8 or 32.
 * The fourth clock selection has no connected input on this model. */
static unsigned s5m2_tick_frequency(uint32_t control)
{
    static const unsigned divisors[] = { 2, 8, 32 };
    unsigned select = extract32(control, 10, 2);

    return select < ARRAY_SIZE(divisors) ? 54000000U / divisors[select] : 0;
}

static void s5m2_tick_schedule(S5M2ReloadTimer *tick)
{
    unsigned frequency = s5m2_tick_frequency(tick->control);
    uint64_t cycles = (uint64_t)tick->reload[0] + 1;

    tick->stopped_count = tick->reload[0];
    if (frequency) {
        timer_mod(&tick->event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  DIV_ROUND_UP(cycles * NANOSECONDS_PER_SECOND, frequency));
    } else {
        timer_del(&tick->event);
    }
}

static void s5m2_tick_expired(void *opaque)
{
    S5M2ReloadTimer *tick = opaque;

    tick->control |= S5M2_TICK_UNDERFLOW;
    if (tick->control & S5M2_TICK_RELOAD) {
        s5m2_tick_schedule(tick);
    } else {
        /* Firmware polls the wrapped countdown value after a one-shot. */
        tick->stopped_count = UINT32_MAX;
    }
    s5m2_tick_update_irq(tick);
}

static uint32_t s5m2_tick_count(S5M2ReloadTimer *tick)
{
    int64_t remaining;

    if (!timer_pending(&tick->event)) {
        return tick->stopped_count;
    }
    remaining = timer_expire_time_ns(&tick->event) -
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    return remaining > 0 ? muldiv64(remaining - 1, s5m2_tick_frequency(tick->control),
                                    NANOSECONDS_PER_SECOND) : 0;
}

static uint64_t s5m2_tick_read(void *opaque, hwaddr offset, unsigned size)
{
    S5M2ReloadTimer *tick = opaque;

    switch (offset) {
    case 0:
        return tick->control;
    case 4:
        return s5m2_tick_count(tick);
    default:
        return tick->reload[(offset - 8) / sizeof(uint32_t)];
    }
}

static void s5m2_tick_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    S5M2ReloadTimer *tick = opaque;

    if (offset == 0) {
        bool was_enabled = tick->control & S5M2_TICK_COUNT_EN;
        uint32_t count = s5m2_tick_count(tick);
        uint32_t underflow = tick->control & value & S5M2_TICK_UNDERFLOW;

        tick->control = (value & ~(S5M2_TICK_TRIGGER | S5M2_TICK_UNDERFLOW)) |
                        underflow;
        if (!(tick->control & S5M2_TICK_COUNT_EN)) {
            tick->stopped_count = count;
            timer_del(&tick->event);
        } else if ((value & S5M2_TICK_TRIGGER) || !was_enabled) {
            if (tick->irq) {
                s5m2_rtos_irq_group1(tick->intid);
            }
            s5m2_tick_schedule(tick);
        }
        s5m2_tick_update_irq(tick);
    } else if (offset >= 8) {
        tick->reload[(offset - 8) / sizeof(uint32_t)] = value;
    }
}

static const MemoryRegionOps s5m2_tick_ops = {
    .read = s5m2_tick_read,
    .write = s5m2_tick_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_tick_reset(void *opaque)
{
    S5M2ReloadTimer *tick = opaque;

    timer_del(&tick->event);
    tick->control = 0;
    tick->stopped_count = 0;
    memset(tick->reload, 0, sizeof(tick->reload));
    s5m2_tick_update_irq(tick);
}

static void s5m2_create_reload_timer(S5M2MachineState *s, MemoryRegion *sysmem,
                                     S5M2ReloadTimer *tick, hwaddr base,
                                     const char *name, int spi)
{
    if (spi >= 0) {
        tick->irq = qdev_get_gpio_in(DEVICE(&s->gic), spi);
        tick->intid = spi + S5M2_GIC_INTERNAL;
    }
    timer_init_ns(&tick->event, QEMU_CLOCK_VIRTUAL, s5m2_tick_expired, tick);
    memory_region_init_io(&tick->mmio, OBJECT(s), &s5m2_tick_ops, tick, name, 0x10);
    memory_region_add_subregion(sysmem, base, &tick->mmio);
    qemu_register_reset(s5m2_tick_reset, tick);
}

static void s5m2_gpu_update_irq(S5M2MachineState *s)
{
    qemu_set_irq(s->gpu_irq, (s->gpu_intr_status & s->gpu_intr_enable) != 0);
}

static uint8_t *s5m2_gpu_ram(S5M2MachineState *s, uint32_t dma_address,
                            uint64_t length)
{
    MemoryRegion *ram = MACHINE(s)->ram;
    uint64_t address = dma_address;
    uint64_t offset;

    /* The VG system-memory aperture encodes the low 31 bits of high DRAM. */
    if (!(address & BIT(31))) {
        return NULL;
    }
    address = (address & ~BIT(31)) | 0x400000000ULL;
    if (address < S5M2_RAM_BASE) {
        return NULL;
    }
    offset = address - S5M2_RAM_BASE;
    if (offset + length > memory_region_size(ram)) {
        return NULL;
    }
    return (uint8_t *)memory_region_get_ram_ptr(ram) + offset;
}

typedef struct S5M2VgPoint {
    float x;
    float y;
} S5M2VgPoint;

typedef struct S5M2VgEdge {
    S5M2VgPoint a, b;
} S5M2VgEdge;

typedef struct S5M2VgCrossing {
    float x;
    int direction;
} S5M2VgCrossing;

typedef struct S5M2VgPath {
    GArray *edges;
    S5M2VgPoint first, current;
    bool open;
    bool continued;
} S5M2VgPath;

typedef enum S5M2VgPathResult {
    S5M2_VG_PATH_INVALID,
    S5M2_VG_PATH_COMPLETE,
    S5M2_VG_PATH_CONTINUES,
} S5M2VgPathResult;

static float s5m2_vg_float(uint32_t bits)
{
    float value;

    memcpy(&value, &bits, sizeof(value));
    return value;
}

static S5M2VgPoint s5m2_vg_point(const uint8_t *data, const float matrix[6])
{
    float x = s5m2_vg_float(ldl_le_p(data));
    float y = s5m2_vg_float(ldl_le_p(data + 4));

    return (S5M2VgPoint){matrix[0] * x + matrix[1] * y,
                        matrix[3] * x + matrix[4] * y};
}

static void s5m2_vg_close_contour(S5M2VgPath *path)
{
    if (path->open) {
        S5M2VgEdge edge = {path->current, path->first};

        g_array_append_val(path->edges, edge);
        path->open = false;
    }
}

static S5M2VgPathResult s5m2_vg_edges(S5M2VgPath *path, const uint8_t *data,
                                     unsigned length, const float matrix[6])
{
    for (unsigned pos = 0; pos < length && path->edges->len < 8192;) {
        unsigned op = data[pos++] & 0x1f;
        bool relative;
        unsigned points;
        S5M2VgPoint curve[3];
        S5M2VgPoint next;

        if (op == 0) {
            s5m2_vg_close_contour(path);
            return S5M2_VG_PATH_COMPLETE;
        }
        if (op == 1) {
            if (path->open) {
                s5m2_vg_close_contour(path);
                path->current = path->first;
            }
            continue;
        }
        if (op == 10) {
            /* BREAK terminates the DATA packet, leaving the contour open. */
            return S5M2_VG_PATH_CONTINUES;
        }
        relative = op & 1;
        op &= ~1u;
        if (op != 2 && op != 4 && op != 6 && op != 8) {
            return S5M2_VG_PATH_INVALID;
        }
        if (op == 2) {
            s5m2_vg_close_contour(path);
        }
        points = op < 6 ? 1 : op / 2 - 1;
        /* Segment opcodes are bytes. Only the float coordinates are aligned. */
        pos = ROUND_UP(pos, sizeof(uint32_t));
        if (pos + points * 8 > length) {
            return S5M2_VG_PATH_INVALID;
        }
        for (unsigned i = 0; i < points; i++, pos += 8) {
            curve[i] = s5m2_vg_point(data + pos, matrix);
            if (relative) {
                /* All deltas in a segment are relative to its start point. */
                curve[i].x += path->current.x;
                curve[i].y += path->current.y;
            }
            if (!isfinite(curve[i].x) || !isfinite(curve[i].y)) {
                return S5M2_VG_PATH_INVALID;
            }
        }
        next = curve[points - 1];
        if (op == 2) {
            path->current = path->first = next;
            path->open = true;
        } else if (!path->open) {
            return S5M2_VG_PATH_INVALID;
        } else if (op == 4) {
            S5M2VgEdge edge = {path->current, next};

            g_array_append_val(path->edges, edge);
            path->current = next;
        } else {
            S5M2VgPoint start = path->current;

            for (unsigned i = 1; i <= 8; i++) {
                float t = i / 8.0f;
                float u = 1.0f - t;
                S5M2VgPoint point;

                if (op == 6) {
                    point.x = u * u * start.x + 2 * u * t * curve[0].x +
                              t * t * next.x;
                    point.y = u * u * start.y + 2 * u * t * curve[0].y +
                              t * t * next.y;
                } else {
                    point.x = u * u * u * start.x + 3 * u * u * t * curve[0].x +
                              3 * u * t * t * curve[1].x + t * t * t * next.x;
                    point.y = u * u * u * start.y + 3 * u * u * t * curve[0].y +
                              3 * u * t * t * curve[1].y + t * t * t * next.y;
                }
                S5M2VgEdge edge = {path->current, point};

                g_array_append_val(path->edges, edge);
                path->current = point;
            }
        }
    }
    return S5M2_VG_PATH_INVALID;
}

static int s5m2_vg_compare_crossings(const void *a, const void *b)
{
    float x = ((const S5M2VgCrossing *)a)->x;
    float y = ((const S5M2VgCrossing *)b)->x;

    return (x > y) - (x < y);
}

/* Return the scanline's span boundaries in pairs, from left to right. */
static unsigned s5m2_vg_scanline(const GArray *edges, float py, float origin,
                                bool non_zero, S5M2VgCrossing *crossings)
{
    unsigned count = 0, spans = 0;
    int winding = 0;
    float start = 0;

    for (unsigned i = 0; i < edges->len; i++) {
        S5M2VgEdge e = g_array_index(edges, S5M2VgEdge, i);

        if ((e.a.y > py) != (e.b.y > py)) {
            crossings[count++] = (S5M2VgCrossing) {
                .x = origin + e.a.x + (e.b.x - e.a.x) * (py - e.a.y) /
                     (e.b.y - e.a.y),
                .direction = e.a.y < e.b.y ? 1 : -1,
            };
        }
    }
    qsort(crossings, count, sizeof(*crossings), s5m2_vg_compare_crossings);
    if (!non_zero) {
        return count & ~1U;
    }

    /* Same-direction overlaps stay filled. Opposite winding can open a hole. */
    for (unsigned i = 0; i < count; i++) {
        float x = crossings[i].x;

        if (!winding) {
            start = x;
        }
        winding += crossings[i].direction;
        if (!winding && x > start) {
            crossings[spans++].x = start;
            crossings[spans++].x = x;
        }
    }
    return spans;
}

static void s5m2_vg_store_pixel(uint8_t *dest, uint32_t pixel,
                                bool alpha_first, bool blend)
{
    if (blend) {
        uint32_t background = ldl_le_p(dest);

        pixel = s5m2_argb_over(pixel, alpha_first ? bswap32(background) : background);
    }
    stl_le_p(dest, alpha_first ? bswap32(pixel) : pixel);
}

static void s5m2_vg_fill_coverage(const GArray *edges, const float matrix[6],
                                 S5M2VgCrossing *crossings,
                                 uint8_t *target, unsigned stride, unsigned width,
                                 unsigned first, unsigned last, uint32_t color,
                                 bool alpha_first)
{
    const unsigned samples = 8;
    unsigned alpha = color >> 24;
    g_autofree float *coverage = g_new(float, width);

    /* Sample each row at subpixel heights and integrate the horizontal spans. */
    for (unsigned y = first; y < last; y++) {
        unsigned leftmost = width, rightmost = 0;

        memset(coverage, 0, width * sizeof(*coverage));
        for (unsigned sample = 0; sample < samples; sample++) {
            float py = y + (sample + 0.5f) / samples - matrix[5];
            unsigned count = s5m2_vg_scanline(edges, py, matrix[2], true, crossings);

            for (unsigned i = 0; i < count; i += 2) {
                float left = CLAMP(crossings[i].x, 0, width);
                float right = CLAMP(crossings[i + 1].x, 0, width);
                unsigned start = floorf(left), end = ceilf(right);

                leftmost = MIN(leftmost, start);
                rightmost = MAX(rightmost, end);
                for (unsigned x = start; x < end; x++) {
                    coverage[x] += MIN(right, x + 1.0f) - MAX(left, x);
                }
            }
        }
        for (unsigned x = leftmost; x < rightmost; x++) {
            unsigned opacity = lroundf(MIN(coverage[x], samples) * alpha / samples);

            if (opacity) {
                uint32_t pixel = s5m2_argb_premultiply(deposit32(color, 24, 8, opacity));

                s5m2_vg_store_pixel(target + y * stride + x * 4, pixel,
                                    alpha_first, opacity != 255);
            }
        }
    }
}

static bool s5m2_vg_copy_lcd(S5M2MachineState *s, uint8_t *target,
                             unsigned width, unsigned height, unsigned stride,
                             const uint8_t *data, unsigned length)
{
    const uint32_t *regs = s->gpu_regs;
    unsigned source_stride = regs[S5M2_VG_IMAGE1_STRIDE];
    const uint8_t *source;

    /*
     * The firmware copies the previous LCD viewport before drawing changes
     * into its other VG surface. Both surfaces store the viewport bottom-up.
     */
    if (length != 56 || width != 1280 ||
        height != S5M2_LCD_SOURCE_Y + S5M2_LCD_HEIGHT ||
        regs[S5M2_VG_IMAGE1_SIZE] != (S5M2_LCD_HEIGHT << 16 | S5M2_LCD_WIDTH) ||
        source_stride < S5M2_LCD_WIDTH * 4 || source_stride > 16384 ||
        s5m2_vg_float(ldl_le_p(data + 4)) != 0 ||
        s5m2_vg_float(ldl_le_p(data + 8)) != height ||
        s5m2_vg_float(ldl_le_p(data + 20)) != S5M2_LCD_SOURCE_Y ||
        s5m2_vg_float(ldl_le_p(data + 28)) != S5M2_LCD_WIDTH) {
        return false;
    }
    source = s5m2_gpu_ram(s, regs[S5M2_VG_IMAGE1_BASE],
                          (uint64_t)source_stride * height);
    if (!source) {
        return false;
    }
    for (unsigned y = S5M2_LCD_SOURCE_Y; y < height; y++) {
        memmove(target + y * stride, source + y * source_stride,
                S5M2_LCD_WIDTH * 4);
    }
    return true;
}

static bool s5m2_vg_draw_path(S5M2MachineState *s, S5M2VgPath *path,
                             const uint8_t *data, unsigned length)
{
    const uint32_t *regs = s->gpu_regs;
    unsigned width = extract32(regs[S5M2_VG_TARGET_SIZE], 0, 16);
    unsigned height = extract32(regs[S5M2_VG_TARGET_SIZE], 16, 16);
    unsigned stride = regs[S5M2_VG_TARGET_STRIDE];
    uint32_t color = regs[S5M2_VG_SOLID_COLOR];
    uint32_t control = regs[S5M2_VG_CONTROL];
    bool texture = (control == 0x1103 || control == 0x1113) &&
                   regs[S5M2_VG_IMAGE1_FORMAT] == 0x2b;
    bool non_zero = control & S5M2_VG_NON_ZERO;
    bool target_alpha_first = regs[S5M2_VG_TARGET_FORMAT] == 0x10023;
    GArray *edges = path->edges;
    S5M2VgPathResult result;
    g_autofree S5M2VgCrossing *crossings = NULL;
    float matrix[6];
    float top = INFINITY, bottom = -INFINITY;
    unsigned first, last;
    uint8_t *target;
    const uint8_t *image = NULL;
    unsigned image_w = 0, image_h = 0, image_stride = 0;
    float tex[9] = {0};
    bool blend;

    if (!width || width > 4096 || !height || height > 4096 ||
        stride < width * 4 || stride > 16384) {
        return false;
    }
    target = s5m2_gpu_ram(s, regs[S5M2_VG_TARGET], (uint64_t)stride * height);
    if (!target) {
        return false;
    }
    if (control == 0x10000001 && length == 8) {
        uint32_t origin = ldl_le_p(data);
        uint32_t extent = ldl_le_p(data + 4);
        unsigned x = MIN(extract32(origin, 0, 16), width);
        unsigned y = MIN(extract32(origin, 16, 16), height);
        unsigned x_end = MIN(x + extract32(extent, 0, 16), width);
        unsigned y_end = MIN(y + extract32(extent, 16, 16), height);

        path->continued = false;
        for (unsigned row = y; row < y_end; row++) {
            for (unsigned col = x; col < x_end; col++) {
                stl_le_p(target + row * stride + col * 4,
                         target_alpha_first ? bswap32(color) : color);
            }
        }
        return true;
    }
    if (control == 0x1003) {
        path->continued = false;
        return s5m2_vg_copy_lcd(s, target, width, height, stride, data, length);
    }
    if (regs[S5M2_VG_PATH_FORMAT] != 5 && regs[S5M2_VG_PATH_FORMAT] != 2 &&
        regs[S5M2_VG_PATH_FORMAT] != 1) {
        return false;
    }
    if (texture || control == 0x01001003) {
        image_w = extract32(regs[S5M2_VG_IMAGE1_SIZE], 0, 16);
        image_h = extract32(regs[S5M2_VG_IMAGE1_SIZE], 16, 16);
        image_stride = regs[S5M2_VG_IMAGE1_STRIDE];
        if (!image_w || !image_h || image_stride < image_w * 4 ||
            image_stride > 16384) {
            return false;
        }
        image = s5m2_gpu_ram(s, regs[S5M2_VG_IMAGE1_BASE],
                             (uint64_t)image_stride * image_h);
        if (!image) {
            return false;
        }
        for (unsigned i = 0; i < 3; i++) {
            tex[i] = s5m2_vg_float(regs[S5M2_VG_IMAGE1_ORIGIN + i]);
            tex[3 + i] = s5m2_vg_float(regs[S5M2_VG_IMAGE1_STEP_X + i]);
            tex[6 + i] = s5m2_vg_float(regs[S5M2_VG_IMAGE1_STEP_Y + i]);
        }
    } else if ((control & ~BIT(12)) != 0x103 &&
               (control & ~BIT(12)) != 0x113) {
        return false;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(matrix); i++) {
        matrix[i] = s5m2_vg_float(regs[S5M2_VG_PATH_MATRIX + i]);
    }
    if (!path->continued) {
        g_array_set_size(edges, 0);
        path->current = (S5M2VgPoint){0};
        path->open = false;
    }
    result = s5m2_vg_edges(path, data, length, matrix);
    path->continued = result == S5M2_VG_PATH_CONTINUES;
    if (path->continued) {
        return true;
    }
    if (result == S5M2_VG_PATH_INVALID || edges->len < 3) {
        return false;
    }
    for (unsigned i = 0; i < edges->len; i++) {
        S5M2VgEdge e = g_array_index(edges, S5M2VgEdge, i);

        top = MIN(top, MIN(e.a.y, e.b.y));
        bottom = MAX(bottom, MAX(e.a.y, e.b.y));
    }
    if (!isfinite(matrix[2]) || !isfinite(matrix[5])) {
        return false;
    }
    /*
     * The current LCD profile sees VG glyph translations with a signed
     * 16-bit origin bias applied before scaling. Rebase the off-screen
     * origins consistently so separate runs keep their relative positions.
     */
    if (control == 0x113 && width == 1280 && height == 960) {
        if (fabsf(matrix[2]) > 16384) {
            matrix[2] -= copysignf(32768 * fabsf(matrix[0]), matrix[2]);
            matrix[2] += 480;
        }
        if (fabsf(matrix[5]) > 16384) {
            matrix[5] -= copysignf(32768 * fabsf(matrix[4]), matrix[5]);
            matrix[5] -= 320;
        }
    }
    crossings = g_new(S5M2VgCrossing, edges->len);
    first = floorf(CLAMP(top + matrix[5], 0, height));
    last = ceilf(CLAMP(bottom + matrix[5], 0, height));
    if (!image && non_zero) {
        s5m2_vg_fill_coverage(edges, matrix, crossings, target, stride, width,
                              first, last, color, target_alpha_first);
        return true;
    }

    /*
     * The solid paint register holds straight ARGB. The image cache and LCD
     * surface store premultiplied pixels for these source-over draws.
     */
    blend = texture || (!image && (color >> 24) != 255);
    if (blend && !image) {
        color = s5m2_argb_premultiply(color);
    }

    for (unsigned y = first; y < last; y++) {
        float py = y + 0.5f - matrix[5];
        unsigned count = s5m2_vg_scanline(edges, py, matrix[2], non_zero, crossings);

        for (unsigned i = 0; i < count; i += 2) {
            unsigned start = ceilf(CLAMP(crossings[i].x - 0.5f, 0, width));
            unsigned end = ceilf(CLAMP(crossings[i + 1].x - 0.5f, 0, width));

            for (unsigned x = start; x < end; x++) {
                uint8_t *dest = target + y * stride + x * 4;
                uint32_t pixel = color;

                if (image) {
                    float w = tex[2] + tex[5] * x + tex[8] * y;
                    float u = (tex[0] + tex[3] * x + tex[6] * y) / w;
                    float v = (tex[1] + tex[4] * x + tex[7] * y) / w;

                    if (!isfinite(u) || !isfinite(v) ||
                        u < 0 || u >= 1 || v < 0 || v >= 1) {
                        continue;
                    }
                    pixel = ldl_le_p(image + MIN((unsigned)(v * image_h), image_h - 1) *
                                     image_stride + MIN((unsigned)(u * image_w), image_w - 1) * 4);
                    if (texture) {
                        pixel = bswap32(pixel);
                    }
                }
                s5m2_vg_store_pixel(dest, pixel, target_alpha_first, blend);
            }
        }
    }
    return true;
}

static bool s5m2_gpu_vg_stream(S5M2MachineState *s, uint32_t address,
                               unsigned units, unsigned depth,
                               unsigned *budget, uint32_t *events,
                               S5M2VgPath *path)
{
    uint32_t length;
    const uint8_t *commands;

load_buffer:
    if ((address & 7) || !units || depth > 4 || units > *budget) {
        return false;
    }
    length = units * 8;
    commands = s5m2_gpu_ram(s, address, length);
    if (!commands) {
        return false;
    }
    *budget -= units;

    for (unsigned pos = 0; pos + 8 <= length;) {
        uint32_t header = ldl_le_p(commands + pos);
        uint32_t argument = ldl_le_p(commands + pos + 4);
        unsigned opcode = header >> 28;
        unsigned count;
        unsigned reg;
        unsigned next;

        switch (opcode) {
        case 0:                         /* END and command completion event */
            if (header > 31 || depth) {
                return false;
            }
            *events |= BIT(header);
            return true;
        case 1:                         /* SEMAPHORE */
        case 2:                         /* STALL, work is executed in order */
        case 8:                         /* NOP */
        case 9:                         /* RESTART marker */
            pos += 8;
            continue;
        case 3:                         /* LOAD_STATE */
            count = extract32(header, 16, 12);
            reg = extract32(header, 0, 12);
            next = pos + ROUND_UP(4 + count * 4, 8);
            if (!count || next > length ||
                reg + count > ARRAY_SIZE(s->gpu_regs)) {
                return false;
            }
            for (unsigned i = 0; i < count; i++) {
                uint32_t value = ldl_le_p(commands + pos + 4 * (i + 1));

                s->gpu_regs[reg + i] = value;
                if (reg + i == S5M2_VG_EVENT) {
                    *events |= BIT(value & 31);
                }
            }
            pos = next;
            continue;
        case 4:                         /* DATA, path coordinates */
            count = extract32(header, 0, 16) * 8;
            if (count > length - pos - 8) {
                return false;
            }
            if (!s5m2_vg_draw_path(s, path, commands + pos + 8, count)) {
                path->continued = false;
                qemu_log_mask(LOG_UNIMP,
                              "s5m2: unsupported VG path control %#x format %#x"
                              " length %u at %#x\n",
                              s->gpu_regs[S5M2_VG_CONTROL],
                              s->gpu_regs[S5M2_VG_PATH_FORMAT], count,
                              address + pos + 8);
            }
            pos += 8 + count;
            continue;
        case 5:                         /* LINK, keep the current return address */
            address = argument;
            units = header & 0xffff;
            goto load_buffer;
        case 6:                         /* CALL */
            if (!s5m2_gpu_vg_stream(s, argument, header & 0xffff, depth + 1,
                                     budget, events, path)) {
                return false;
            }
            pos += 8;
            continue;
        case 7:                         /* RETURN */
            return depth != 0;
        default:
            qemu_log_mask(LOG_UNIMP, "s5m2: unsupported VG command %#x\n",
                          header);
            return false;
        }
    }
    return false;
}

static void s5m2_gpu_vg_execute(S5M2MachineState *s, uint32_t units)
{
    uint32_t address = s->gpu_regs[S5M2_GPU_VG_FE_ADDR / 4];
    unsigned budget = 8 * UINT16_MAX;
    uint32_t events = 0;
    g_autoptr(GArray) edges = g_array_new(false, false, sizeof(S5M2VgEdge));
    S5M2VgPath path = { .edges = edges };

    if (units <= UINT16_MAX &&
        s5m2_gpu_vg_stream(s, address, units, 0, &budget, &events, &path)) {
        s->gpu_intr_status |= events;
        s5m2_rtos_irq_group1(S5M2_GPU_VG_INTID);
        s5m2_gpu_update_irq(s);
    }
}

static uint64_t s5m2_gpu_host_read(void *opaque, hwaddr offset, unsigned size)
{
    S5M2MachineState *s = opaque;
    uint32_t status;

    switch (offset) {
    case 0:
        return s->gpu_clock | S5M2_GPU_CLOCK_IDLE;
    case 4:
        /* With no submitted work, the engines and AXI interface are idle. */
        return S5M2_GPU_IDLE;
    case S5M2_GPU_INTR_STATUS:
        status = s->gpu_intr_status;
        s->gpu_intr_status = 0;
        s5m2_gpu_update_irq(s);
        return status;
    case S5M2_GPU_INTR_ENABLE:
        return s->gpu_intr_enable;
    case S5M2_GPU_CHIP_FEATURES:
        return s->gpu_gc355 ? 0x1e2c7cc8 :
               (s->gpu_vg ? S5M2_GPU_FEATURE_VG : 0);
    /* Experimental virtual GC355 profile. The IDs and feature words come
     * from the first GC355 entry in the firmware's own capabilities table. */
    case S5M2_GPU_CHIP_MODEL:
        return s->gpu_gc355 ? 0x355 : 0;
    case S5M2_GPU_CHIP_REV:
        return s->gpu_gc355 ? 0x1215 : 0;
    case S5M2_GPU_MINOR_FEATURES:
        return s->gpu_gc355 ? 0x0024207f : 0;
    case S5M2_GPU_MINOR_FEATURES_1:
        return s->gpu_gc355 ? 0x00010104 : 0;
    default:
        return s->gpu_regs[offset / 4];
    }
}

static void s5m2_gpu_host_write(void *opaque, hwaddr offset, uint64_t value,
                               unsigned size)
{
    S5M2MachineState *s = opaque;

    switch (offset) {
    case 0:
        s->gpu_clock = value & ~S5M2_GPU_CLOCK_IDLE;
        break;
    case S5M2_GPU_INTR_ENABLE:
        s->gpu_intr_enable = value;
        s5m2_gpu_update_irq(s);
        break;
    default:
        s->gpu_regs[offset / 4] = value;
        if (s->gpu_gc355 && offset == S5M2_GPU_VG_FE_COUNT) {
            s5m2_gpu_vg_execute(s, value);
        }
    }
}

static const MemoryRegionOps s5m2_gpu_host_ops = {
    .read = s5m2_gpu_host_read,
    .write = s5m2_gpu_host_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_sensor_update_irq(S5M2SensorTiming *timing)
{
    uint32_t active = timing->regs[S5M2_SGVHD_STATUS / 4] &
                      timing->regs[S5M2_SGVHD_ENABLE / 4] & S5M2_SG_VD_MASK;

    active |= timing->regs[S5M2_SEN_VD_STATUS / 4] &
              timing->regs[S5M2_SEN_VD_ENABLE / 4] & S5M2_VMI0_MASK;
    if (active) {
        s5m2_rtos_irq_group1(S5M2_SG_VD_INTID);
    }
    qemu_set_irq(timing->irq, active != 0);
}

/* V3.7 sets two VMI comparisons on sensor input 0 and acknowledges
 * bits 0 and 4 on INTID 181. */
static void s5m2_vmi_match(void *opaque)
{
    S5M2VmiCompare *cmp = opaque;
    S5M2SensorTiming *timing = cmp->timing;

    cmp->fired = true;
    timing->regs[S5M2_SEN_VD_STATUS / 4] |= cmp->flag;
    s5m2_sensor_update_irq(timing);
}

/* V3.7 uses the 96 MHz scan clock. In P/single it programs terminal
 * line 3519 and 455 clocks per line, giving 60000/1001 frames per second. */
static int64_t s5m2_scan_time_ns(uint64_t clocks)
{
    return muldiv64(clocks, NANOSECONDS_PER_SECOND, 96000000);
}

static int64_t s5m2_sensor_period_ns(const S5M2SensorBank *bank,
                                    unsigned channel)
{
    const uint32_t *regs = &bank->regs[channel * bank->stride / 4];
    uint64_t lines = (regs[S5M2_SG_VDOCYC / 4] & 0xffffff) + 1;
    uint32_t columns = regs[S5M2_SG_HDOCYC / 4] & 0x3fff;

    return columns ? s5m2_scan_time_ns(lines * columns) : S5M2_SG_PERIOD_NS;
}

static uint64_t s5m2_config_words_read(void *opaque, hwaddr off, unsigned size)
{
    const uint32_t *regs = opaque;

    return regs[off / 4];
}

static void s5m2_config_words_write(void *opaque, hwaddr off, uint64_t val,
                                    unsigned size)
{
    uint32_t *regs = opaque;

    regs[off / 4] = val;
}

static const MemoryRegionOps s5m2_config_words_ops = {
    .read = s5m2_config_words_read,
    .write = s5m2_config_words_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

#include "s5m2-sen-raw.h"

/* An active sensor link supplies line and frame timing even when no
 * host TDNR buffer was provided. Pixel DMA is checked separately. */
static bool s5m2_sensor_input_timing(S5M2MachineState *s)
{
    return s->tdnr.preview_supplied || s5m2_slvs0_receiving(&s->sensor_rx);
}

static void s5m2_vmi_schedule(S5M2VmiCompare *cmp, int64_t now)
{
    S5M2SensorTiming *timing = cmp->timing;
    S5M2SensorBank *sg = &timing->machine->sensor_banks[0];
    unsigned lines = (sg->regs[S5M2_SG_VDOCYC / 4] & 0xffffff) + 1;
    uint64_t columns = sg->regs[S5M2_SG_HDOCYC / 4] & 0x3fff;
    int64_t when;

    timer_del(&cmp->event);
    if (!s5m2_sensor_input_timing(timing->machine) || !(timing->running & 1) ||
        !(timing->regs[S5M2_SEN_VD_ENABLE / 4] & cmp->flag) ||
        !cmp->configured || cmp->fired || timing->frame_start_ns < 0 ||
        cmp->line >= lines || cmp->column >= columns) {
        return;
    }
    when = timing->frame_start_ns + s5m2_scan_time_ns(cmp->line * columns + cmp->column);
    if (when >= now) {
        timer_mod(&cmp->event, when);
    }
}

static void s5m2_sensor_link_changed(void *opaque)
{
    S5M2SensorTiming *timing = opaque;

    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    /* Link START can follow the SG edge, before this scan reaches VMI.
     * Re-arm future compares against the current raster. Link STOP cancels
     * pending compares without resetting the independent SG oscillator. */
    for (unsigned i = 0; i < ARRAY_SIZE(timing->vmi); i++) {
        s5m2_vmi_schedule(&timing->vmi[i], now);
    }
}

static void s5m2_tdnr_frame(S5M2Tdnr *tdnr, bool sensor_receiving);

static void s5m2_sg_edge(void *opaque)
{
    S5M2SgEdge *edge = opaque;
    S5M2SensorTiming *timing = edge->timing;
    uint32_t flag = BIT(8 * edge->channel);

    if (timing->sg[edge->channel].select_falling == edge->falling &&
        (timing->running & timing->regs[S5M2_SGVHD_ENABLE / 4] & flag)) {
        timing->regs[S5M2_SGVHD_STATUS / 4] |= flag;
        s5m2_sensor_update_irq(timing);
    }
}

static void s5m2_sg_pulse(S5M2SensorTiming *timing, unsigned channel,
                          int64_t origin)
{
    S5M2SensorBank *bank = &timing->machine->sensor_banks[0];
    uint32_t *regs = &bank->regs[channel * bank->stride / 4];
    S5M2SgSignal *sg = &timing->sg[channel];
    uint64_t lines = (regs[S5M2_SG_VDOCYC / 4] & 0xffffff) + 1;
    unsigned columns = regs[S5M2_SG_HDOCYC / 4] & 0x3fff;
    uint64_t period = lines * columns;
    uint64_t width = (regs[S5M2_SG_VDOW / 4] & 0x1ff) * columns;
    uint64_t position = sg->delay_lines * columns;
    bool first_falls = !!(regs[S5M2_SG_CTL1 / 4] & BIT(16)) ^ timing->invert_sg_test;

    if (regs[S5M2_SG_CTL4 / 4] & BIT(8)) {
        width = regs[S5M2_SG_VDOWCYC / 4] & 0x1ff;
    }
    if (!period || !width || width >= period) {
        return;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(sg->edges); i++) {
        S5M2SgEdge *edge = &sg->edges[i];

        edge->falling = i ? !first_falls : first_falls;
        timer_mod(&edge->event,
                  origin + s5m2_scan_time_ns(position % period));
        position += width;
    }
}

/* The firmware can restart SG0 while SG1 continues. VMI observes input 0. */
static void s5m2_sensor_frame(void *opaque)
{
    S5M2SgSignal *sg = opaque;
    S5M2SensorTiming *timing = sg->timing;
    S5M2MachineState *s = timing->machine;
    unsigned channel = sg->channel;
    S5M2SensorBank *bank = &s->sensor_banks[0];
    const uint32_t *regs = &bank->regs[channel * bank->stride / 4];
    uint32_t flag = BIT(8 * channel);
    uint32_t active = timing->running & timing->regs[S5M2_SGVHD_ENABLE / 4];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t period = s5m2_sensor_period_ns(bank, channel);
    int64_t origin = sg->next_frame_ns;

    /* Keep the scan oscillator phase even when TCG services a timer late. */
    if (now - origin >= period) {
        origin += ((now - origin) / period) * period;
    }
    if (regs[S5M2_SG_HDOCYC / 4]) {
        s5m2_sg_pulse(timing, channel, origin);
    } else if (!s->tdnr.preview_supplied) {
        timing->regs[S5M2_SGVHD_STATUS / 4] |= active & flag;
    }
    if (channel == 0) {
        timing->frame_start_ns = origin;
        for (unsigned i = 0; i < ARRAY_SIZE(timing->vmi); i++) {
            timing->vmi[i].fired = false;
            s5m2_vmi_schedule(&timing->vmi[i], origin);
        }
        if (s5m2_slvs0_receiving(&s->sensor_rx)) {
            s5m2_sen_raw_frame(s);
        }
        if (s->statistics.supplied[0] || s->statistics.supplied[1]) {
            s5m2_stat_frame(&s->statistics);
        }
    }
    /* Developer TDNR replay falls back to the first enabled auxiliary SG. */
    if (s->tdnr.ram &&
        (channel == 0 || (!(timing->running & 1) && active &&
                          channel == ctz32(active) / 8))) {
        s5m2_tdnr_frame(&s->tdnr, channel == 0 &&
                         s5m2_slvs0_receiving(&s->sensor_rx));
    }
    s5m2_sensor_update_irq(timing);
    sg->next_frame_ns = origin + period;
    timer_mod(&sg->frame, sg->next_frame_ns);
}

static uint64_t s5m2_sensor_top_read(void *opaque, hwaddr offset, unsigned size)
{
    S5M2SensorTiming *timing = opaque;

    return timing->regs[offset / 4];
}

static void s5m2_sensor_top_write(void *opaque, hwaddr offset, uint64_t value,
                                  unsigned size)
{
    S5M2SensorTiming *timing = opaque;

    switch (offset) {
    case S5M2_SEN_VD_STATUS:
    case S5M2_SEN_HD_STATUS:
    case S5M2_SGVHD_STATUS:
    case S5M2_SEN_G_STATUS:
        timing->regs[offset / 4] &= ~value;
        s5m2_sensor_update_irq(timing);
        return;
    default:
        break;
    }
    timing->regs[offset / 4] = value;
    if (offset >= S5M2_SG_SET && offset < S5M2_SG_SET + 16 && (value & 1)) {
        unsigned channel = (offset - S5M2_SG_SET) / 4;
        unsigned shift = (channel % 2) * 16;
        unsigned word = channel / 2;
        S5M2SgSignal *sg = &timing->sg[channel];

        sg->select_falling = extract32(timing->regs[S5M2_VHDSGCTL / 4 + word],
                                       shift, 1);
        sg->delay_lines = extract32(timing->regs[S5M2_SG_VADDR / 4 + word],
                                    shift, 14);
    }
    if (offset == S5M2_VMI0_SET || offset == S5M2_VMI0_SET + 4) {
        if (value & 1) {
            unsigned index = (offset - S5M2_VMI0_SET) / 4;
            S5M2VmiCompare *cmp = &timing->vmi[index];

            cmp->configured = true;
            cmp->line = extract32(timing->regs[S5M2_VMI0_VADDR / 4],
                                  16 * index, 14);
            cmp->column = extract32(timing->regs[S5M2_VMI0_HADDR / 4],
                                    16 * index, 14);
            s5m2_vmi_schedule(cmp, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        }
    }
    if (offset == S5M2_SEN_VD_ENABLE) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        for (unsigned i = 0; i < ARRAY_SIZE(timing->vmi); i++) {
            s5m2_vmi_schedule(&timing->vmi[i], now);
        }
        s5m2_sensor_update_irq(timing);
    }
    if (offset == S5M2_SGVHD_ENABLE) {
        s5m2_sensor_update_irq(timing);
    }
}

static const MemoryRegionOps s5m2_sensor_top_ops = {
    .read = s5m2_sensor_top_read,
    .write = s5m2_sensor_top_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_sensor_reset(void *opaque)
{
    S5M2MachineState *s = opaque;
    S5M2SensorTiming *timing = &s->sensor_timing;

    timing->frame_start_ns = -1;
    for (unsigned i = 0; i < ARRAY_SIZE(timing->sg); i++) {
        S5M2SgSignal *sg = &timing->sg[i];

        sg->select_falling = false;
        sg->delay_lines = 0;
        timer_del(&sg->frame);
        timer_del(&sg->edges[0].event);
        timer_del(&sg->edges[1].event);
    }
    for (unsigned i = 0; i < ARRAY_SIZE(timing->vmi); i++) {
        timer_del(&timing->vmi[i].event);
        timing->vmi[i].configured = false;
        timing->vmi[i].fired = false;
    }
    qemu_irq_lower(timing->irq);
    memset(timing->regs, 0, sizeof(timing->regs));
    memset(s->sensor_banks[0].regs, 0, sizeof(s->sensor_banks[0].regs));
    timing->running = 0;
}

static uint32_t s5m2_ssg_trigger_state(uint32_t command)
{
    /* S5M2_SSG_READY=1 reports every trigger as ready instead of idle. */
    if (getenv("S5M2_SSG_READY")) {
        return 1;
    }
    /* With no sensor frames in flight, a stop completes immediately. */
    return (command & 3) == 1 ? 1 : 2;
}

static void s5m2_ssg_counter_set_irq(S5M2SsgCounter *counter)
{
    qemu_set_irq(counter->irq, (counter->status & counter->enable & 1) != 0);
}

static void s5m2_ssg_counter_expire(void *opaque)
{
    S5M2SsgCounter *counter = opaque;

    counter->running = false;
    counter->status |= 1;
    s5m2_ssg_counter_set_irq(counter);
}

static void s5m2_ssg_counter_arm(S5M2SsgCounter *counter)
{
    uint64_t cycles = MAX(counter->limit, 1);
    int64_t delay = DIV_ROUND_UP(cycles * NANOSECONDS_PER_SECOND,
                                 S5M2_SSG_COUNTER_HZ);

    counter->running = true;
    timer_mod(&counter->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + delay);
}

static void s5m2_ssg_counter_reset(void *opaque)
{
    S5M2SsgCounter *counter = opaque;

    timer_del(&counter->timer);
    counter->limit = 0;
    counter->enable = 0;
    counter->status = 0;
    counter->running = false;
    s5m2_ssg_counter_set_irq(counter);
}

/* V3.7 writes a 27 MHz compare count to 0x0d156904. The general-counter
 * ISR reads and acknowledges bit 0 at 0x0d156280 before calling the SG driver. */
static bool s5m2_ssg_counter_write(S5M2SsgCounter *counter, hwaddr off,
                                  uint32_t value)
{
    switch (off) {
    case S5M2_SSG_COUNTER_ENABLE:
        counter->enable = value;
        s5m2_ssg_counter_set_irq(counter);
        return true;
    case S5M2_SSG_COUNTER_STATUS:
        counter->status &= ~value;
        s5m2_ssg_counter_set_irq(counter);
        return true;
    case S5M2_SSG_COUNTER_LIMIT:
        counter->limit = value;
        return true;
    case S5M2_SSG_COUNTER_TRIGGER:
        if (value & 1) {
            if (!counter->running) {
                s5m2_ssg_counter_arm(counter);
            }
        } else {
            timer_del(&counter->timer);
            counter->running = false;
        }
        return true;
    case S5M2_SSG_COUNTER_CLEAR:
        if ((value & 1) && counter->running) {
            s5m2_ssg_counter_arm(counter);
        }
        return true;
    default:
        return false;
    }
}

static uint64_t s5m2_ssg_read(void *opaque, hwaddr offset, unsigned size)
{
    S5M2SensorBank *bank = opaque;
    uint32_t value = bank->regs[offset / sizeof(value)];

    if (offset % bank->stride == bank->trigger) {
        return s5m2_ssg_trigger_state(value);
    }
    return value;
}

static void s5m2_ssg_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    S5M2SensorBank *bank = opaque;
    S5M2SensorTiming *timing = bank->timing;

    bank->regs[offset / sizeof(uint32_t)] = value;
    if (timing && offset % bank->stride == bank->trigger) {
        unsigned channel = offset / bank->stride;
        S5M2SgSignal *sg = &timing->sg[channel];
        uint32_t vd = BIT(8 * channel);

        if ((value & 3) == 1) {
            if (!(timing->running & vd)) {
                sg->next_frame_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                    s5m2_sensor_period_ns(bank, channel);
                timer_mod(&sg->frame, sg->next_frame_ns);
            }
            timing->running |= vd;
        } else {
            timing->running &= ~vd;
            timer_del(&sg->frame);
            timer_del(&sg->edges[0].event);
            timer_del(&sg->edges[1].event);
            if (channel == 0) {
                timing->frame_start_ns = -1;
                for (unsigned i = 0; i < ARRAY_SIZE(timing->vmi); i++) {
                    timer_del(&timing->vmi[i].event);
                }
            }
        }
    }
}

static const MemoryRegionOps s5m2_ssg_ops = {
    .read = s5m2_ssg_read,
    .write = s5m2_ssg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* V3.7 checks all eight PWCH triggers before enabling sensor RAM. A start
 * writes 1 to one channel. Stopped channels report 2. DMA buffers are
 * programmed with 64-bit writes to the A/B address banks. */
static uint64_t s5m2_sensor_write_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2SensorWrite *s = opaque;
    return s->regs[off / S5M2_SEN_PWCH_STRIDE][off % S5M2_SEN_PWCH_STRIDE / 4];
}

static void s5m2_sensor_write_reg(void *opaque, hwaddr off,
                                  uint64_t value, unsigned size)
{
    S5M2SensorWrite *s = opaque;
    unsigned channel = off / S5M2_SEN_PWCH_STRIDE;
    unsigned reg = off % S5M2_SEN_PWCH_STRIDE;
    uint32_t *dest = &s->regs[channel][reg / 4];

    if (reg == 0) {
        bool start = (value & 3) == 1;

        if (channel < ARRAY_SIZE(s5m2_raw_strips)) {
            if (!start) {
                s->raw_armed &= ~BIT(channel);
            } else if (*dest != 1) {
                s->raw_armed |= BIT(channel);
            }
        }
        *dest = start ? 1 : 2;
    } else if (reg == S5M2_SEN_PWCH_IRQ) {
        *dest &= ~value;
    } else {
        *dest = value;
    }
    if (reg == 0x1c || reg == S5M2_SEN_PWCH_IRQ) {
        s5m2_sen_pw_irq(s);
    }
}

static const MemoryRegionOps s5m2_sensor_write_ops = {
    .read = s5m2_sensor_write_read,
    .write = s5m2_sensor_write_reg,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_sensor_write_reset(void *opaque)
{
    S5M2SensorWrite *s = opaque;

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->region, 0, sizeof(s->region));
    s->raw_armed = 0;
    qemu_set_irq(s->irq, 0);
    for (unsigned i = 0; i < ARRAY_SIZE(s->regs); i++) {
        s->regs[i][0] = 2;
    }
}

static void s5m2_create_sensor_write(S5M2MachineState *s, MemoryRegion *sysmem)
{
    S5M2SensorWrite *writer = &s->sensor_write;

    memory_region_init_io(&writer->mmio, OBJECT(s), &s5m2_sensor_write_ops,
                          writer, "s5m2.sensor-pwch", sizeof(writer->regs));
    memory_region_add_subregion(sysmem, S5M2_SEN_PWCH_BASE, &writer->mmio);
    s5m2_sen_raw_init(s, sysmem);
    qemu_register_reset(s5m2_sensor_write_reset, writer);
}

enum {
    RSZ_CONTROL = 0x0c, RSZ_INT_ENABLE = 0x18, RSZ_Y_ADDRESS = 0x20,
    RSZ_C_ADDRESS = 0x28, RSZ_Y_PITCH = 0x38, RSZ_C_PITCH = 0x3c,
    RSZ_PIC_WIDTH = 0x4c, RSZ_PIC_HEIGHT = 0x50,
    RSZ_CORE_INPUT = 0, RSZ_PHASE_X = 0x08, RSZ_PHASE_Y = 0x0c,
    RSZ_STEP_X = 0x10, RSZ_STEP_Y = 0x14, RSZ_INPUT_WIDTH = 0x18,
    RSZ_INPUT_HEIGHT = 0x1c, RSZ_REDUCTION = 0x20,
    RSZ_TRIM_X = 0x24, RSZ_TRIM_Y = 0x28, RSZ_OUTPUT_WIDTH = 0x2c,
    RSZ_OUTPUT_HEIGHT = 0x30,
    RSZ_BLEND_BANK = 3, RSZ_BLEND_STATUS = 0x04, RSZ_BLEND_TRIGGER = 0x08,
    RSZ_BLEND_CTRL = 0x0c,
    RSZ_BLEND_INT_ENABLE = 0x14, RSZ_BLEND_INT_FLAG = 0x18,
    RSZ_BLEND_SOURCE = 0x24,
};

#define RSZ_REG(regs, off) ((regs)[(off) / 4])
#define RSZ_INPUT_DONE BIT(4)
#define RSZ_OUTPUT_DONE BIT(0)
#define RSZ_BLEND_DONE BIT(0)

typedef struct S5M2RszPlane {
    uint8_t *data;
    hwaddr offset;
    size_t length;
    unsigned pitch;
} S5M2RszPlane;

static uint32_t *s5m2_rsz_channel(S5M2RszBank *bank, unsigned channel)
{
    return &bank->regs[channel * (S5M2_RSZ_CHANNEL_STRIDE / 4)];
}

static void s5m2_rsz_irq(S5M2MachineState *s)
{
    uint32_t *blend = s->rsz[RSZ_BLEND_BANK].regs;
    uint32_t pending = RSZ_REG(blend, RSZ_BLEND_INT_FLAG) &
                       RSZ_REG(blend, RSZ_BLEND_INT_ENABLE);

    for (unsigned bank = 0; bank < 2; bank++) {
        for (unsigned i = 0; i < s->rsz[bank].channels; i++) {
            uint32_t *regs = s5m2_rsz_channel(&s->rsz[bank], i);
            pending |= RSZ_REG(regs, S5M2_RSZ_INT_FLAG) &
                       RSZ_REG(regs, RSZ_INT_ENABLE);
        }
    }
    qemu_set_irq(s->rsz_irq, !!pending);
}

static bool s5m2_rsz_plane(MemoryRegion *ram, uint32_t *regs, bool chroma,
                           unsigned row_bytes, unsigned height, S5M2RszPlane *p)
{
    unsigned reg = chroma ? RSZ_C_ADDRESS : RSZ_Y_ADDRESS;
    hwaddr address = RSZ_REG(regs, reg) | (uint64_t)RSZ_REG(regs, reg + 4) << 32;
    uint64_t ram_size = memory_region_size(ram);
    uint64_t length;

    p->pitch = RSZ_REG(regs, chroma ? RSZ_C_PITCH : RSZ_Y_PITCH);
    length = (uint64_t)p->pitch * (height - 1) + row_bytes;
    if (address < S5M2_RAM_BASE || p->pitch < row_bytes ||
        length > 128 * MiB || length > ram_size ||
        address - S5M2_RAM_BASE > ram_size - length) {
        return false;
    }
    p->offset = address - S5M2_RAM_BASE;
    p->data = (uint8_t *)memory_region_get_ram_ptr(ram) + p->offset;
    p->length = length;
    return true;
}

static unsigned s5m2_packed10_sample(const uint8_t *line, unsigned col)
{
    return ldl_le_p(line + (col / 3) * 4) >> ((col % 3) * 10) & 0x3ff;
}

static bool s5m2_rsz_convert(S5M2MachineState *s, unsigned input, unsigned output,
                            bool packed)
{
    uint32_t *in = s5m2_rsz_channel(&s->rsz[0], input);
    uint32_t *out = s5m2_rsz_channel(&s->rsz[1], output);
    uint32_t *core = s5m2_rsz_channel(&s->rsz[2], output);
    const unsigned iw = RSZ_REG(core, RSZ_INPUT_WIDTH), ih = RSZ_REG(core, RSZ_INPUT_HEIGHT);
    const unsigned ow = RSZ_REG(core, RSZ_OUTPUT_WIDTH), oh = RSZ_REG(core, RSZ_OUTPUT_HEIGHT);
    const unsigned source_format = extract32(RSZ_REG(in, RSZ_CONTROL), 4, 3);
    const unsigned target_format = extract32(RSZ_REG(out, RSZ_CONTROL), 4, 3);
    const unsigned dma_width = RSZ_REG(in, RSZ_PIC_WIDTH);
    const unsigned dma_height = RSZ_REG(in, RSZ_PIC_HEIGHT);
    const unsigned route = RSZ_REG(core, RSZ_CORE_INPUT) & 0x17;
    const bool still_tile = input == 2 && route == (packed ? 0 : 0x10 | input);
    unsigned reduce = RSZ_REG(core, RSZ_REDUCTION);
    unsigned in_vsub = source_format == 0 ? 2 : 1;
    unsigned out_vsub = target_format == 0 ? 2 : 1;
    unsigned shift_x = RSZ_REG(core, RSZ_PHASE_X), shift_y = RSZ_REG(core, RSZ_PHASE_Y);
    unsigned step_x = RSZ_REG(core, RSZ_STEP_X), step_y = RSZ_REG(core, RSZ_STEP_Y);
    unsigned src_width = iw, src_height = ih, src_row_bytes = iw;
    MemoryRegion *ram = MACHINE(s)->ram;
    S5M2RszPlane sy, sc, dy, dc;
    g_autofree uint8_t *luma = NULL;
    g_autofree uint8_t *chroma = NULL;

    /* The core pitches have 14 fractional bits, after its power-of-two
     * reduction. Both modes use separate Y and interleaved CbCr planes. */
    if (!iw || !ih || !ow || !oh || iw > 0x3fff || ih > 0x3fff ||
        ow > 0x3fff || oh > 0x3fff || ((iw | ow) & 1) ||
        source_format > 1 || target_format > 1 || reduce > (still_tile ? 3 : 1) ||
        !step_x || !step_y || step_x > 0xffff || step_y > 0xffff ||
        RSZ_REG(core, RSZ_TRIM_X) || RSZ_REG(core, RSZ_TRIM_Y)) {
        return false;
    }
    step_x <<= reduce;
    step_y <<= reduce;
    if (still_tile) {
        /* The still memory port selects its core in the input trigger.
         * The DMA image is wider than the tile programmed in that core. */
        if (dma_width < iw || dma_width > 0x3fff ||
            dma_height < ih || dma_height > 0x3fff || (dma_width & 1) ||
            extract32(RSZ_REG(out, RSZ_CONTROL), 8, 3) != 0) {
            return false;
        }
        src_width = MIN(dma_width, 1 + ((uint64_t)(ow - 1) * step_x + shift_x) / 0x4000);
        src_height = MIN(dma_height, 1 + ((uint64_t)(oh - 1) * step_y + shift_y) / 0x4000);
        src_row_bytes = ROUND_UP(src_width, 2);
        if (packed) {
            src_row_bytes = DIV_ROUND_UP(src_row_bytes, 3) * 4;
        }
    } else if (packed || (route & 7) != input + 1 ||
               dma_width != iw || dma_height != ih) {
        return false;
    }
    if (!s5m2_rsz_plane(ram, in, false, src_row_bytes, src_height, &sy) ||
        !s5m2_rsz_plane(ram, in, true, src_row_bytes,
                        DIV_ROUND_UP(src_height, in_vsub), &sc) ||
        !s5m2_rsz_plane(ram, out, false, ow, oh, &dy) ||
        !s5m2_rsz_plane(ram, out, true, ow, DIV_ROUND_UP(oh, out_vsub), &dc)) {
        return false;
    }

    /* Snapshot both planes before a possibly overlapping in-place conversion. */
    luma = g_try_malloc(sy.length);
    chroma = g_try_malloc(sc.length);
    if (!luma || !chroma) {
        return false;
    }
    memcpy(luma, sy.data, sy.length);
    memcpy(chroma, sc.data, sc.length);
    for (unsigned y = 0; y < oh; y++) {
        size_t source_y = MIN(src_height - 1, ((uint64_t)y * step_y + shift_y) >> 14);
        const uint8_t *src_y = luma + source_y * sy.pitch;
        uint8_t *dest_y = dy.data + (size_t)y * dy.pitch;
        const uint8_t *src_c = chroma + (source_y / in_vsub) * sc.pitch;
        uint8_t *dest_c = dc.data + (size_t)(y / out_vsub) * dc.pitch;
        bool copy_chroma = y % out_vsub == 0;

        for (unsigned x = 0; x < ow; x++) {
            unsigned source_x = MIN(src_width - 1, ((uint64_t)x * step_x + shift_x) >> 14);

            dest_y[x] = packed ? s5m2_packed10_sample(src_y, source_x) >> 2 :
                                src_y[source_x];
            if (copy_chroma && !(x & 1)) {
                unsigned pair = source_x & ~1u;

                if (packed) {
                    dest_c[x] = s5m2_packed10_sample(src_c, pair) >> 2;
                    dest_c[x + 1] = s5m2_packed10_sample(src_c, pair + 1) >> 2;
                } else {
                    memcpy(dest_c + x, src_c + pair, 2);
                }
            }
        }
    }
    memory_region_set_dirty(ram, dy.offset, dy.length);
    memory_region_set_dirty(ram, dc.offset, dc.length);
    return true;
}

static void s5m2_rsz_start(S5M2RszBank *bank, unsigned input, uint32_t trigger)
{
    S5M2MachineState *s = bank->machine;
    unsigned mask = extract32(trigger, 8, 5);
    uint32_t *in = s5m2_rsz_channel(bank, input);
    uint32_t *blend = s->rsz[RSZ_BLEND_BANK].regs;
    uint32_t *out;
    unsigned output;
    bool packed = extract32(RSZ_REG(in, RSZ_CONTROL), 8, 3) == 2;

    /* The observed memory-to-memory commands select one core. */
    if (!is_power_of_2(mask)) {
        return;
    }
    output = ctz32(mask);
    if (!s5m2_rsz_convert(s, input, output, packed)) {
        return;
    }
    out = s5m2_rsz_channel(&s->rsz[1], output);
    RSZ_REG(in, S5M2_RSZ_INT_FLAG) |= RSZ_INPUT_DONE;
    RSZ_REG(out, S5M2_RSZ_INT_FLAG) |= RSZ_OUTPUT_DONE;
    RSZ_REG(in, S5M2_RSZ_TRIGGER) = (trigger & ~3u) | 2;
    RSZ_REG(out, S5M2_RSZ_TRIGGER) = (RSZ_REG(out, S5M2_RSZ_TRIGGER) & ~3u) | 2;
    /* V3.7 arms the blend channel before requesting the still tile. */
    if (input == 2 && output == 3 && RSZ_REG(blend, RSZ_BLEND_TRIGGER) == 1 &&
        RSZ_REG(blend, RSZ_BLEND_CTRL) == 2 && RSZ_REG(blend, RSZ_BLEND_SOURCE) == 0) {
        RSZ_REG(blend, RSZ_BLEND_TRIGGER) = 2;
        RSZ_REG(blend, RSZ_BLEND_INT_FLAG) |= RSZ_BLEND_DONE;
    }
    s5m2_rsz_irq(s);
}

static uint64_t s5m2_rsz_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2RszBank *bank = opaque;
    uint32_t value = bank->regs[off / 4];

    if (bank->index < 2 && off % S5M2_RSZ_CHANNEL_STRIDE == S5M2_RSZ_TRIGGER) {
        /* IM_RSZ_{In,Out}_Get_Trg recognizes state 2 as stopped. */
        return (value & ~3U) | ((value & 3) == 1 ? 1 : 2);
    }
    if (bank->index == RSZ_BLEND_BANK && off == RSZ_BLEND_STATUS) {
        return (RSZ_REG(bank->regs, RSZ_BLEND_TRIGGER) & 3) == 1 ? 1 : 2;
    }
    return value;
}

static void s5m2_rsz_write(void *opaque, hwaddr off, uint64_t value,
                           unsigned size)
{
    S5M2RszBank *bank = opaque;
    uint32_t *reg = &bank->regs[off / 4];

    unsigned offset = off % S5M2_RSZ_CHANNEL_STRIDE;

    bool blend = bank->index == RSZ_BLEND_BANK;

    if (blend && offset == RSZ_BLEND_STATUS) {
        return;
    }
    if ((bank->index < 2 && offset == S5M2_RSZ_INT_FLAG) ||
        (blend && offset == RSZ_BLEND_INT_FLAG)) {
        *reg &= ~value;
        s5m2_rsz_irq(bank->machine);
        return;
    }
    *reg = value;
    if ((bank->index < 2 && offset == RSZ_INT_ENABLE) ||
        (blend && offset == RSZ_BLEND_INT_ENABLE)) {
        s5m2_rsz_irq(bank->machine);
    }
    if (bank->index == 0 && offset == S5M2_RSZ_TRIGGER && (value & 3) == 1) {
        s5m2_rsz_start(bank, off / S5M2_RSZ_CHANNEL_STRIDE, value);
    }
}

static const MemoryRegionOps s5m2_rsz_ops = {
    .read = s5m2_rsz_read,
    .write = s5m2_rsz_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_rsz_reset(void *opaque)
{
    S5M2RszBank *bank = opaque;

    memset(bank->regs, 0, sizeof(bank->regs));
    s5m2_rsz_irq(bank->machine);
}

/* The F_B2R sub-engine places its start/stop field at bits 9:8. */
static unsigned s5m2_isp_trigger_shift(const S5M2IspTriggers *block, unsigned reg)
{
    return block->layout == ISP_TRG_B2R && reg == 0x800 ? 8 : 0;
}

static uint32_t *s5m2_sro_register(S5M2SroRegisters *sro, unsigned offset)
{
    switch (offset) {
    case 0x10 ... 0x1c:
    case 0x28 ... S5M2_SRO_TOP_INT_FLAG:
    case 0x4c:
    case 0x50:
    case 0x60:
        return &sro->top[offset / 4];
    case S5M2_SRO_PG_BASE + 0x04 ... S5M2_SRO_PG_BASE + 0x18:
        return &sro->pg[(offset - S5M2_SRO_PG_BASE) / 4];
    case S5M2_SRO_AKICK_TRIGGER ... S5M2_SRO_AKICK_INT_FLAG:
    case S5M2_SRO_AKICK_BASE + 0xa0 ... S5M2_SRO_AKICK_BASE + 0xc8:
    case S5M2_SRO_AKICK_BASE + 0x100 ... S5M2_SRO_AKICK_BASE + 0x2bc:
    case S5M2_SRO_AKICK_BASE + 0x400 ... S5M2_SRO_AKICK_BASE + 0x414:
        return &sro->akick[(offset - S5M2_SRO_AKICK_BASE) / 4];
    }
    if (offset >= S5M2_SRO_P2M_BASE && offset < S5M2_SRO_PWCH_BASE) {
        unsigned channel_offset = offset - S5M2_SRO_P2M_BASE;
        unsigned channel = channel_offset / S5M2_SRO_PWCH_STRIDE;
        unsigned reg = channel_offset % S5M2_SRO_PWCH_STRIDE;

        if (reg < sizeof(sro->p2m[channel])) {
            return &sro->p2m[channel][reg / 4];
        }
        return NULL;
    }
    if (offset >= S5M2_SRO_PRCH_BASE &&
        offset < S5M2_SRO_PRCH_BASE +
                 S5M2_SRO_RAW_CHANNELS * S5M2_SRO_PRCH_STRIDE) {
        unsigned channel_offset = offset - S5M2_SRO_PRCH_BASE;
        unsigned channel = channel_offset / S5M2_SRO_PRCH_STRIDE;
        unsigned reg = channel_offset % S5M2_SRO_PRCH_STRIDE;

        if (reg < sizeof(sro->prch[channel])) {
            return &sro->prch[channel][reg / 4];
        }
        return NULL;
    }

    unsigned channel_offset = offset - S5M2_SRO_PWCH_BASE;
    unsigned channel = channel_offset / S5M2_SRO_PWCH_STRIDE;
    unsigned reg = channel_offset % S5M2_SRO_PWCH_STRIDE;

    if (channel >= ARRAY_SIZE(sro->pwch)) {
        return NULL;
    }
    switch (reg) {
    case 0x04 ... 0x0c:
    case 0x14 ... S5M2_SRO_PWCH_INT_FLAG:
    case 0x40 ... 0x80:
        return &sro->pwch[channel][reg / 4];
    default:
        return NULL;
    }
}

static uint64_t s5m2_isp_trigger_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2IspTriggers *block = opaque;
    unsigned pipe = off / block->pipe_stride;
    unsigned reg = off % block->pipe_stride;

    if (pipe < S5M2_ISP_PIPES) {
        for (size_t i = 0; i < block->count; i++) {
            if (reg == block->offsets[i]) {
                return (block->running[pipe][i] ? 1u : 2u) <<
                       s5m2_isp_trigger_shift(block, reg);
            }
        }
        if (block->sro_machine) {
            S5M2SroRegisters *sro = &block->sro_machine->sro_registers[pipe];
            uint32_t *value = s5m2_sro_register(sro, reg);

            return value ? *value : 0;
        }
    }
    return 0;
}

static void s5m2_sro_irq(S5M2MachineState *s, unsigned pipe)
{
    static const unsigned intids[] = { 187, 190 };
    S5M2SroRegisters *sro = &s->sro_registers[pipe];
    uint32_t pending = SRO_AKICK_REG(sro, S5M2_SRO_AKICK_INT_ENABLE) &
                       SRO_AKICK_REG(sro, S5M2_SRO_AKICK_INT_FLAG);

    for (unsigned channel = 0; channel < ARRAY_SIZE(sro->prch); channel++) {
        const uint32_t *prch = sro->prch[channel];
        const uint32_t *pwch = sro->pwch[channel];

        pending |= prch[S5M2_SRO_PRCH_INT_ENABLE / 4] &
                   prch[S5M2_SRO_PRCH_INT_FLAG / 4];
        pending |= pwch[S5M2_SRO_PWCH_INT_ENABLE / 4] &
                   pwch[S5M2_SRO_PWCH_INT_FLAG / 4];
    }
    s5m2_rtos_peripheral_irq(s, intids[pipe] - S5M2_GIC_INTERNAL, !!pending);
}

static void s5m2_sro_top_irq(S5M2MachineState *s, unsigned pipe)
{
    static const unsigned intids[] = { 188, 191 };
    const uint32_t *top = s->sro_registers[pipe].top;
    uint32_t pending = top[S5M2_SRO_TOP_INT_ENABLE / 4] &
                       top[S5M2_SRO_TOP_INT_FLAG / 4] &
                       (S5M2_SRO_TOP_VDF0 | S5M2_SRO_TOP_VDF1);

    s5m2_rtos_peripheral_irq(s, intids[pipe] - S5M2_GIC_INTERNAL, !!pending);
}

static void s5m2_sro_end_scan(S5M2MachineState *s, unsigned pipe, bool frame_end)
{
    S5M2SroRegisters *sro = &s->sro_registers[pipe];

    SRO_AKICK_REG(sro, S5M2_SRO_AKICK_INT_FLAG) |=
        S5M2_SRO_AKICK_START | S5M2_SRO_AKICK_END;
    s5m2_sro_irq(s, pipe);
    if (frame_end) {
        sro->top[S5M2_SRO_TOP_INT_FLAG / 4] |= S5M2_SRO_TOP_VDF0;
        s5m2_sro_top_irq(s, pipe);
    }
}

static bool s5m2_sro_direct_ready(const S5M2SroRegisters *sro, unsigned channel)
{
    const uint32_t *r = sro->prch[channel];
    uint64_t address = sro->direct_read_address[channel];
    uint32_t row_bytes = r[0x88 / 4];

    return address && sro->raw[channel] && row_bytes && r[0x0c / 4] == 0x203 &&
           s5m2_sen_u64(&r[0x40 / 4]) == address &&
           r[0x80 / 4] == SEN_RAW_BUS_PITCH && r[0x84 / 4] == S5M2_SRO_OUTPUT_LINES &&
           g_bytes_get_size(sro->raw[channel]) == (uint64_t)row_bytes * S5M2_SRO_OUTPUT_LINES;
}

static uint64_t s5m2_sro_direct_pair(const S5M2SroRegisters *sro)
{
    uint64_t first = sro->direct_read_address[0];

    return s5m2_sro_direct_ready(sro, 0) && s5m2_sro_direct_ready(sro, 1) &&
           sro->direct_read_address[1] == first + SEN_RAW_BUS_PITCH / 2 ? first : 0;
}

/* On the output-side scan, SRO feeds LTM from PRCH with no PWCH write. */
static void s5m2_sro_finish_direct(S5M2MachineState *s, unsigned pipe)
{
    S5M2SroRegisters *sro = &s->sro_registers[pipe];

    if (sro->direct_scan_done ||
        (SRO_AKICK_REG(sro, S5M2_SRO_AKICK_TRIGGER) & 3) != 1 ||
        SRO_AKICK_REG(sro, S5M2_SRO_AKICK_LINES) != S5M2_SRO_OUTPUT_LINES ||
        !s5m2_sro_direct_pair(sro)) {
        return;
    }
    sro->direct_scan_done = true;
    s5m2_sro_end_scan(s, pipe, true);
}

static bool s5m2_sro_output_contains(const S5M2SroRegisters *sro, unsigned window,
                                    unsigned channel, uint64_t address, uint32_t bytes)
{
    uint64_t start = sro->output_addresses[window][channel];
    uint32_t width = s5m2_sro_windows[window].write_width * 4;

    return start && address >= start && bytes <= width &&
           address - start <= width - bytes;
}

/* PRCH can also read a window within the rows written by a preceding pass. */
static bool s5m2_sro_read_output(S5M2SroRegisters *sro, unsigned channel,
                                 const uint8_t *ddr, uint64_t address,
                                 uint64_t capacity)
{
    const uint32_t *prch = sro->prch[channel];
    uint32_t row_bytes = prch[0x88 / 4];
    uint64_t span = (uint64_t)(S5M2_SRO_OUTPUT_LINES - 1) * SEN_RAW_BUS_PITCH +
                    row_bytes;

    if (prch[0x80 / 4] != SEN_RAW_BUS_PITCH || prch[0x84 / 4] != S5M2_SRO_OUTPUT_LINES ||
        !row_bytes || address < S5M2_RAM_BASE || span > capacity ||
        address - S5M2_RAM_BASE > capacity - span) {
        return false;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(s5m2_sro_windows); i++) {
        if (s5m2_sro_output_contains(sro, i, channel, address, row_bytes)) {
            const uint8_t *src = ddr + (address - S5M2_RAM_BASE);
            size_t length = (size_t)row_bytes * S5M2_SRO_OUTPUT_LINES;
            uint8_t *rows = g_malloc(length);

            for (unsigned row = 0; row < S5M2_SRO_OUTPUT_LINES; row++) {
                memcpy(rows + row * row_bytes, src + row * SEN_RAW_BUS_PITCH, row_bytes);
            }
            sro->raw[channel] = g_bytes_new_take(rows, length);
            sro->raw_read_width[channel] = 0;
            sro->direct_read_address[channel] = address;
            return true;
        }
    }
    return false;
}

static void s5m2_ltm_complete(S5M2MachineState *s, unsigned pipe);

/* Encoded input uses the category 2 bus descriptor. The two views share one
 * DDR allocation, so each captures the whole encoded frame for matching. */
static void s5m2_sro_read_raw(S5M2MachineState *s, unsigned pipe, unsigned channel)
{
    S5M2SroRegisters *sro = &s->sro_registers[pipe];
    const uint32_t *prch = sro->prch[channel];
    MemoryRegion *ram = MACHINE(s)->ram;
    uint64_t address = s5m2_sen_u64(&prch[0x40 / 4]);
    uint32_t pitch = prch[0x80 / 4];
    uint32_t lines = prch[0x84 / 4];
    uint64_t bus_bytes = (uint64_t)pitch * lines;
    uint64_t capacity = memory_region_size(ram);
    const uint8_t *ddr = memory_region_get_ram_ptr(ram);

    if (sro->raw[channel] &&
        (!sro->direct_read_address[channel] || s5m2_sro_direct_ready(sro, channel))) {
        return;
    }
    /* The driver can update a direct window and strobe START again. */
    g_clear_pointer(&sro->raw[channel], g_bytes_unref);
    sro->direct_read_address[channel] = 0;
    if (prch[0x0c / 4] != 0x203 || !address || !pitch || !lines) {
        return;
    }
    if (s5m2_sro_read_output(sro, channel, ddr, address, capacity)) {
        sro->prch[channel][S5M2_SRO_PRCH_INT_FLAG / 4] |= S5M2_SRO_PRCH_DONE;
        s5m2_sro_irq(s, pipe);
        s5m2_ltm_complete(s, pipe);
        s5m2_sro_finish_direct(s, pipe);
        return;
    }
    for (unsigned slot = 0; slot < S5M2_BR_BUFFERS; slot++) {
        const uint32_t *br = s->buffer_reader2.regs[slot];
        const uint32_t *desc = s->sro_buffer_descriptors.regs[slot];
        uint64_t bus = s5m2_sen_u64(&desc[0x10 / 4]);
        uint64_t source = s5m2_sen_u64(&desc[0x20 / 4]);
        uint32_t length = desc[0x28 / 4];
        uint32_t ddr_pitch = desc[0x2c / 4];
        uint32_t region_x = desc[0x4c / 4];
        uint32_t width = extract32(desc[0x44 / 4], 0, 16);
        uint32_t lane_x = channel * 0x17c0;
        uint32_t lane_bytes = pitch / S5M2_SRO_RAW_CHANNELS;
        uint64_t read_x = region_x - lane_x;

        if (!(br[0] & 1) || br[2] != (0x2100 | channel) || br[3] != 1 ||
            desc[0] != 0x2004 || region_x < lane_x || !width ||
            (read_x + width) * 2 > lane_bytes || prch[0x88 / 4] != width * 2 ||
            address < bus || address - bus != channel * lane_bytes + read_x * 2 ||
            desc[0x18 / 4] != bus_bytes || desc[0x1c / 4] != pitch ||
            desc[0x44 / 4] >> 16 != lines || !ddr_pitch ||
            (uint64_t)ddr_pitch * lines != length || length > SEN_RAW_SIZE ||
            length > capacity || source < S5M2_RAM_BASE ||
            source - S5M2_RAM_BASE > capacity - length) {
            continue;
        }

        sro->raw[channel] = g_bytes_new(ddr + (source - S5M2_RAM_BASE), length);
        sro->raw_read_x[channel] = read_x;
        sro->raw_read_width[channel] = width;
        sro->prch[channel][S5M2_SRO_PRCH_INT_FLAG / 4] |= S5M2_SRO_PRCH_DONE;
        s5m2_sro_irq(s, pipe);
        return;
    }
}

static void s5m2_sro_update_reader(S5M2IspTriggers *block, unsigned pipe,
                                   unsigned reg, bool running)
{
    S5M2MachineState *s = block->sro_machine;
    unsigned base = pipe * block->pipe_stride;
    bool read_port = reg >= S5M2_SRO_PRCH_BASE;
    unsigned port_base = read_port ? S5M2_SRO_PRCH_BASE : S5M2_SRO_M2P_BASE;

    if (reg < port_base ||
        reg >= port_base + S5M2_SRO_RAW_CHANNELS * S5M2_SRO_PRCH_STRIDE) {
        return;
    }
    unsigned channel_offset = reg - port_base;
    unsigned channel = channel_offset / S5M2_SRO_PRCH_STRIDE;

    if (!running && read_port) {
        g_clear_pointer(&s->sro_registers[pipe].raw[channel], g_bytes_unref);
        s->sro_registers[pipe].direct_read_address[channel] = 0;
    } else if (running &&
               s5m2_isp_trigger_read(block, base + S5M2_SRO_PRCH_BASE +
                                     channel_offset, 4) == 1 &&
               s5m2_isp_trigger_read(block, base + S5M2_SRO_M2P_BASE +
                                     channel_offset, 4) == 1) {
        s5m2_sro_read_raw(s, pipe, channel);
    }
}

/* Replay a paired frame at the pixel writer boundary. The test input stores
 * cropped channel rows after RAW decoding and SRO processing. */
static void s5m2_sro_write_raw(S5M2IspTriggers *block, unsigned pipe)
{
    S5M2MachineState *s = block->sro_machine;
    S5M2SroRegisters *sro = &s->sro_registers[pipe];
    MemoryRegion *ram = MACHINE(s)->ram;
    uint64_t capacity = memory_region_size(ram);
    uint64_t offsets[S5M2_SRO_RAW_CHANNELS];
    unsigned base = pipe * block->pipe_stride;
    const unsigned pitch = SEN_RAW_BUS_PITCH;
    const S5M2SroRawWindow *window = NULL;
    const uint8_t *src = NULL;
    bool akick_running = (SRO_AKICK_REG(sro, S5M2_SRO_AKICK_TRIGGER) & 3) == 1;
    uint32_t akick_lines = SRO_AKICK_REG(sro, S5M2_SRO_AKICK_LINES);

    if (sro->written ||
        (akick_lines && (!akick_running || akick_lines != SEN_RAW_LINES))) {
        return;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(s5m2_sro_windows); i++) {
        const S5M2SroRawWindow *candidate = &s5m2_sro_windows[i];

        if (s->sro_output[i] && sro->p2m[0][0x54 / 4] == candidate->write_x &&
            sro->p2m[0][0x5c / 4] == candidate->write_width) {
            window = candidate;
            src = s->sro_output[i];
            break;
        }
    }
    if (!window) {
        return;
    }
    const unsigned row_bytes = window->write_width * 4;
    const uint64_t span = (uint64_t)(S5M2_SRO_OUTPUT_LINES - 1) * pitch + row_bytes;

    for (unsigned channel = 0; channel < S5M2_SRO_RAW_CHANNELS; channel++) {
        unsigned delta = channel * S5M2_SRO_PWCH_STRIDE;
        const uint32_t *p2m = sro->p2m[channel];
        const uint32_t *pwch = sro->pwch[channel];
        uint64_t dest = s5m2_sen_u64(&pwch[0x40 / 4]);

        if (!sro->raw[channel] || sro->raw_read_x[channel] != window->read_x ||
            sro->raw_read_width[channel] != window->read_width ||
            s5m2_isp_trigger_read(block, base + S5M2_SRO_P2M_BASE + delta, 4) != 1 ||
            s5m2_isp_trigger_read(block, base + S5M2_SRO_PWCH_BASE + delta, 4) != 1 ||
            p2m[0x04 / 4] != 1 || p2m[0x08 / 4] != 0x300 ||
            p2m[0x0c / 4] != 0x800 || p2m[0x10 / 4] ||
            p2m[0x14 / 4] != 0xffff || p2m[0x18 / 4] != 0xce ||
            p2m[0x50 / 4] != 4 || p2m[0x54 / 4] != window->write_x ||
            p2m[0x58 / 4] != S5M2_SRO_OUTPUT_LINES ||
            p2m[0x5c / 4] != window->write_width || p2m[0x78 / 4] ||
            pwch[0x04 / 4] != 1 || pwch[0x0c / 4] != 0x203 ||
            pwch[0x80 / 4] != pitch || dest < S5M2_RAM_BASE ||
            span > capacity || dest - S5M2_RAM_BASE > capacity - span) {
            return;
        }
        offsets[channel] = dest - S5M2_RAM_BASE;
    }
    if (offsets[1] != offsets[0] + pitch / 2) {
        return;
    }
    for (unsigned channel = 0; channel < S5M2_SRO_RAW_CHANNELS; channel++) {
        size_t length;
        const void *encoded = g_bytes_get_data(sro->raw[channel], &length);

        if (length != SEN_RAW_SIZE || memcmp(encoded, s->sensor_write.frame, length)) {
            return;
        }
    }

    uint8_t *ddr = memory_region_get_ram_ptr(ram);

    for (unsigned row = 0; row < S5M2_SRO_OUTPUT_LINES; row++) {
        for (unsigned channel = 0; channel < S5M2_SRO_RAW_CHANNELS; channel++) {
            memcpy(ddr + offsets[channel] + row * pitch, src, row_bytes);
            src += row_bytes;
        }
    }
    memory_region_set_dirty(ram, offsets[0], offsets[1] - offsets[0] + span);
    sro->written = true;
    for (unsigned channel = 0; channel < S5M2_SRO_RAW_CHANNELS; channel++) {
        sro->output_addresses[window - s5m2_sro_windows][channel] =
            S5M2_RAM_BASE + offsets[channel];
        sro->pwch[channel][S5M2_SRO_PWCH_INT_FLAG / 4] |= S5M2_SRO_PWCH_DONE;
    }
    if (akick_running) {
        s5m2_sro_end_scan(s, pipe, akick_lines != 0);
    } else {
        s5m2_sro_irq(s, pipe);
    }
}

static void s5m2_isp_trigger_write(void *opaque, hwaddr off, uint64_t value,
                                   unsigned size)
{
    S5M2IspTriggers *block = opaque;
    unsigned pipe = off / block->pipe_stride;
    unsigned reg = off % block->pipe_stride;

    for (size_t i = 0; i < block->count; i++) {
        if (reg == block->offsets[i]) {
            for (unsigned j = 0; j < S5M2_ISP_PIPES; j++) {
                if (pipe == j || pipe == S5M2_ISP_PIPES) {
                    block->running[j][i] =
                        extract32(value, s5m2_isp_trigger_shift(block, reg), 2) == 1;
                    if (block->sro_machine) {
                        s5m2_sro_update_reader(block, j, reg, block->running[j][i]);
                        if (block->running[j][i]) {
                            s5m2_sro_write_raw(block, j);
                        } else if (!block->sro_machine->sro_registers[j].raw[0] &&
                                   !block->sro_machine->sro_registers[j].raw[1]) {
                            block->sro_machine->sro_registers[j].written = false;
                        }
                    }
                }
            }
            return;
        }
    }

    if (block->sro_machine) {
        bool prch = reg >= S5M2_SRO_PRCH_BASE &&
                    reg < S5M2_SRO_PRCH_BASE +
                          S5M2_SRO_RAW_CHANNELS * S5M2_SRO_PRCH_STRIDE;
        unsigned prch_reg = (reg - S5M2_SRO_PRCH_BASE) % S5M2_SRO_PRCH_STRIDE;
        bool pwch = reg >= S5M2_SRO_PWCH_BASE && reg < S5M2_SRO_M2P_BASE;
        unsigned pwch_reg = (reg - S5M2_SRO_PWCH_BASE) % S5M2_SRO_PWCH_STRIDE;
        bool clear = reg == S5M2_SRO_TOP_INT_FLAG || reg == S5M2_SRO_AKICK_INT_FLAG ||
                     (pwch && pwch_reg == S5M2_SRO_PWCH_INT_FLAG) ||
                     (prch && prch_reg == S5M2_SRO_PRCH_INT_FLAG);

        if (reg == S5M2_SRO_AKICK_TRIGGER) {
            value = deposit32(value, 0, 2, (value & 3) == 1 ? 1 : 2);
        }
        for (unsigned j = 0; j < S5M2_ISP_PIPES; j++) {
            if (pipe == j || pipe == S5M2_ISP_PIPES) {
                S5M2SroRegisters *sro = &block->sro_machine->sro_registers[j];
                uint32_t *slot = s5m2_sro_register(sro, reg);

                if (slot) {
                    *slot = clear ? *slot & ~(uint32_t)value : value;
                    if ((prch && (clear || prch_reg == S5M2_SRO_PRCH_INT_ENABLE)) ||
                        (pwch && (clear || pwch_reg == S5M2_SRO_PWCH_INT_ENABLE)) ||
                        reg == S5M2_SRO_AKICK_INT_ENABLE ||
                        reg == S5M2_SRO_AKICK_INT_FLAG) {
                        s5m2_sro_irq(block->sro_machine, j);
                    }
                    if (reg == S5M2_SRO_AKICK_TRIGGER) {
                        if ((value & 3) == 1) {
                            s5m2_sro_write_raw(block, j);
                            s5m2_sro_finish_direct(block->sro_machine, j);
                        } else {
                            sro->direct_scan_done = false;
                        }
                    }
                    if (reg == S5M2_SRO_TOP_INT_ENABLE || reg == S5M2_SRO_TOP_INT_FLAG) {
                        s5m2_sro_top_irq(block->sro_machine, j);
                    }
                }
            }
        }
    }
}

static const MemoryRegionOps s5m2_isp_trigger_ops = {
    .read = s5m2_isp_trigger_read,
    .write = s5m2_isp_trigger_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* SRO TOP control and PWCH destination addresses also use 64-bit accesses. */
static const MemoryRegionOps s5m2_sro_ops = {
    .read = s5m2_isp_trigger_read,
    .write = s5m2_isp_trigger_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_isp_trigger_reset(void *opaque)
{
    S5M2IspTriggers *block = opaque;

    memset(block->running, 0, sizeof(block->running));
    if (block->sro_machine) {
        for (unsigned pipe = 0; pipe < S5M2_ISP_PIPES; pipe++) {
            S5M2SroRegisters *sro = &block->sro_machine->sro_registers[pipe];

            for (unsigned ch = 0; ch < ARRAY_SIZE(sro->raw); ch++) {
                g_clear_pointer(&sro->raw[ch], g_bytes_unref);
            }
            memset(sro, 0, sizeof(*sro));
            sro->akick[0x04 / 4] = 2;
            s5m2_sro_irq(block->sro_machine, pipe);
            s5m2_sro_top_irq(block->sro_machine, pipe);
        }
    }
}

static void s5m2_r2y_irq(S5M2R2y *r2y)
{
    const uint32_t *r = r2y->regs;
    bool pending = r[S5M2_R2Y_YY_INT_ENABLE / 4] & r[S5M2_R2Y_YY_INT_FLAG / 4];

    s5m2_rtos_peripheral_irq(r2y->machine, 177 + r2y->pipe - S5M2_GIC_INTERNAL,
                            pending);
}

static void s5m2_r2y_still_output(S5M2R2y *r2y, const uint64_t out[2],
                                  unsigned pitch, unsigned x, unsigned y,
                                  unsigned width, unsigned height)
{
    S5M2R2yFrame *frame = &r2y->output;

    if (y) {
        return;
    }
    if (!x) {
        *frame = (S5M2R2yFrame) {
            .offset = { out[0], out[1] },
            .pitch = pitch,
            .width = width,
            .height = height,
        };
    } else if (x == frame->width && x % 3 == 0 &&
               pitch == frame->pitch && height == frame->height &&
               out[0] == frame->offset[0] + x / 3 * 4 &&
               out[1] == frame->offset[1] + x / 3 * 4) {
        frame->width += width;
    }
}

/* The still replay supplies two 12-bit planes in little-endian words.
 * R2Y clips at 0x3ff in this mode, and the 3072-sample first window
 * occupies 4096 output bytes. Pack three 10-bit samples into each word. */
static void s5m2_r2y_write_still(S5M2R2y *r2y)
{
    S5M2MachineState *s = r2y->machine;
    uint32_t *r = r2y->regs;
    S5M2Ltm *ltm = &s->ltm;
    uint64_t capacity = memory_region_size(MACHINE(s)->ram);
    uint64_t in = s5m2_sen_u64(&r[0x9120 / 4]);
    uint64_t x = in - S5M2_LTM_STILL_BASE;
    uint64_t out[2] = {
        s5m2_sen_u64(&r[0x9210 / 4]) - S5M2_RAM_BASE,
        s5m2_sen_u64(&r[0x9218 / 4]) - S5M2_RAM_BASE,
    };
    uint32_t width = r[0x9234 / 4] >> 16;
    uint32_t height = r[0x9238 / 4] >> 16;
    uint32_t trim_x = r[0x9234 / 4] & 0x3fff;
    uint32_t trim_y = r[0x9238 / 4] & 0x3fff;
    uint32_t pitch = r[0x9220 / 4] & 0x7ffff;
    uint32_t row_bytes = DIV_ROUND_UP(width, 3) * 4;
    uint64_t span;
    const uint8_t *source;
    uint8_t *dest;

    if (!ltm->still_row_end || ((r[S5M2_R2Y_F_CONTROL / 4] >> 8) & 3) != 1 ||
        (r[S5M2_R2Y_READ_TRIGGER / 4] & 3) != 1 ||
        (r[S5M2_R2Y_WRITE_TRIGGER / 4] & 3) != 1 ||
        (r[0x9104 / 4] & 3) != 3 || r[0x9204 / 4] != 0x400078 ||
        r[0x9140 / 4] != S5M2_LTM_STILL_PITCH ||
        r[0x9144 / 4] != S5M2_LTM_STILL_PITCH ||
        x >= ltm->still_row_end || (x & 1) ||
        s5m2_sen_u64(&r[0x9128 / 4]) != in + S5M2_LTM_STILL_PLANE ||
        !width || (width & 1) || row_bytes > pitch || !height ||
        width + trim_x > r[0x9150 / 4] ||
        height + trim_y > MIN(r[0x9154 / 4], S5M2_LTM_STILL_ROWS) ||
        (width + trim_x) * 2 > ltm->still_row_end - x) {
        return;
    }
    span = (uint64_t)(height - 1) * pitch + row_bytes;
    if (span > capacity || out[0] > capacity - span || out[1] > capacity - span ||
        ((out[0] | out[1]) & 3) || MAX(out[0], out[1]) - MIN(out[0], out[1]) < span) {
        return;
    }

    source = memory_region_get_ram_ptr(&ltm->still_ram);
    dest = memory_region_get_ram_ptr(MACHINE(s)->ram);
    for (unsigned plane = 0; plane < 2; plane++) {
        uint64_t input = plane * S5M2_LTM_STILL_PLANE + x + 2 * trim_x;

        for (unsigned row = 0; row < height; row++) {
            const uint8_t *samples = source + input +
                (row + trim_y) * S5M2_LTM_STILL_PITCH;
            uint8_t *line = dest + out[plane] + row * pitch;

            for (unsigned col = 0; col < width; col += 3) {
                uint32_t packed = 0;

                for (unsigned sample = 0; sample < MIN(3u, width - col); sample++) {
                    uint32_t value = lduw_le_p(samples + 2 * (col + sample)) >> 2;

                    packed |= MIN(value, 0x3ffu) << (sample * 10);
                }
                stl_le_p(line + (col / 3) * 4, packed);
            }
        }
        memory_region_set_dirty(MACHINE(s)->ram, out[plane], span);
    }
    s5m2_r2y_still_output(r2y, out, pitch, x / 2 + trim_x, trim_y, width, height);
    r[S5M2_R2Y_F_CONTROL / 4] = deposit32(r[S5M2_R2Y_F_CONTROL / 4], 8, 2, 2);
    r[S5M2_R2Y_READ_TRIGGER / 4] = deposit32(r[S5M2_R2Y_READ_TRIGGER / 4], 0, 2, 2);
    r[S5M2_R2Y_WRITE_TRIGGER / 4] = deposit32(r[S5M2_R2Y_WRITE_TRIGGER / 4], 0, 2, 2);
    r[S5M2_R2Y_YY_INT_FLAG / 4] |= S5M2_R2Y_YY_WRITE_END;
    s5m2_r2y_irq(r2y);
}

static uint64_t s5m2_r2y_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2R2y *r2y = opaque;

    return r2y->regs[off / 4];
}

static void s5m2_r2y_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    S5M2R2y *r2y = opaque;
    uint32_t *reg = &r2y->regs[off / 4];

    switch (off) {
    case S5M2_R2Y_F_CONTROL:
        /* F_R2Y uses bits 9:8 for the same start/stop handshake. */
        *reg = deposit32(value, 8, 2, extract32(value, 8, 2) == 1 ? 1 : 2);
        s5m2_r2y_write_still(r2y);
        break;
    case S5M2_R2Y_READ_TRIGGER:
    case S5M2_R2Y_WRITE_TRIGGER:
        *reg = deposit32(value, 0, 2, (value & 3) == 1 ? 1 : 2);
        s5m2_r2y_write_still(r2y);
        break;
    case S5M2_R2Y_AKICK_TRIGGER:
        *reg = deposit32(value, 0, 2, (value & 3) == 1 ? 1 : 2);
        break;
    case S5M2_R2Y_F_INT_FLAG:
    case S5M2_R2Y_AKICK_INT_FLAG:
    case S5M2_R2Y_YY_INT_FLAG2:
        *reg &= ~(uint32_t)value;
        break;
    case S5M2_R2Y_YY_INT_FLAG:
        *reg &= ~(uint32_t)value;
        s5m2_r2y_irq(r2y);
        break;
    case S5M2_R2Y_YY_INT_ENABLE:
        *reg = value;
        s5m2_r2y_irq(r2y);
        break;
    default:
        *reg = value;
        break;
    }
}

static const MemoryRegionOps s5m2_r2y_ops = {
    .read = s5m2_r2y_read,
    .write = s5m2_r2y_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_r2y_reset(void *opaque)
{
    S5M2R2y *r2y = opaque;

    memset(r2y->regs, 0, sizeof(r2y->regs));
    r2y->output = (S5M2R2yFrame) { 0 };
    r2y->regs[S5M2_R2Y_F_CONTROL / 4] = 0x200;
    r2y->regs[S5M2_R2Y_AKICK_TRIGGER / 4] = 2;
    r2y->regs[S5M2_R2Y_READ_TRIGGER / 4] = 2;
    r2y->regs[S5M2_R2Y_WRITE_TRIGGER / 4] = 2;
    s5m2_r2y_irq(r2y);
}

static void s5m2_cnr_irq(S5M2Cnr *cnr)
{
    uint32_t pending = 0;

    for (unsigned channel = 0; channel < S5M2_CNR_CHANNELS; channel++) {
        const uint32_t *r = &cnr->regs[channel * (S5M2_CNR_STRIDE / 4)];

        pending |= r[S5M2_CNR_INT_ENABLE / 4] & r[S5M2_CNR_INT_FLAG / 4];
    }
    s5m2_rtos_peripheral_irq(cnr->machine, 172 - S5M2_GIC_INTERNAL, !!pending);
}

/* Copy the valid rows of the still replay's overlapping offline stripes.
 * The packed samples remain unchanged at this stage. */
static void s5m2_cnr_write_stripe(S5M2Cnr *cnr, uint32_t *r)
{
    S5M2MachineState *s = cnr->machine;
    MemoryRegion *ddr = MACHINE(s)->ram;
    uint64_t capacity = memory_region_size(ddr);
    uint32_t mode = r[0x14 / 4];
    unsigned trim_start = (mode & BIT(0)) ? S5M2_CNR_OVERLAP : 0;
    unsigned trim_end = (mode & BIT(4)) ? S5M2_CNR_OVERLAP : 0;
    unsigned width = r[0x84 / 4];
    unsigned height = r[0x88 / 4];
    uint64_t source[2] = {
        s5m2_sen_u64(&r[0xa0 / 4]) - S5M2_RAM_BASE,
        s5m2_sen_u64(&r[0xb0 / 4]) - S5M2_RAM_BASE,
    };
    uint64_t dest[2] = {
        s5m2_sen_u64(&r[0xc8 / 4]) - S5M2_RAM_BASE,
        s5m2_sen_u64(&r[0xd8 / 4]) - S5M2_RAM_BASE,
    };
    unsigned out_pitch[2] = { r[0xd0 / 4], r[0xe8 / 4] };
    const S5M2R2yFrame *frame = NULL;
    unsigned rows, row_bytes;
    uint64_t span[2], input_span;
    uint8_t *ram;

    if (!s->ltm.still_row_end || !(r[0x04 / 4] & 1) || r[0x80 / 4] != 0x42 ||
        height <= trim_start + trim_end) {
        return;
    }
    for (unsigned pipe = 0; pipe < S5M2_ISP_PIPES; pipe++) {
        const S5M2R2yFrame *candidate = &s->r2y[pipe].output;
        uint64_t offset = source[0] - candidate->offset[0];

        if (candidate->width && width == ROUND_UP(candidate->width, 16) &&
            offset % candidate->pitch == 0 &&
            offset / candidate->pitch + height <= candidate->height &&
            r[0xa8 / 4] == candidate->pitch && r[0xc0 / 4] == candidate->pitch &&
            source[1] == candidate->offset[1] + offset) {
            frame = candidate;
            break;
        }
    }
    if (!frame) {
        return;
    }

    rows = height - trim_start - trim_end;
    row_bytes = DIV_ROUND_UP(frame->width, 3) * 4;
    input_span = (uint64_t)(frame->height - 1) * frame->pitch + row_bytes;

    for (unsigned plane = 0; plane < 2; plane++) {
        span[plane] = (uint64_t)(rows - 1) * out_pitch[plane] + row_bytes;
        if (row_bytes > out_pitch[plane] || span[plane] > capacity ||
            dest[plane] > capacity - span[plane]) {
            return;
        }
        for (unsigned input = 0; input < 2; input++) {
            if (dest[plane] < frame->offset[input] + input_span &&
                frame->offset[input] < dest[plane] + span[plane]) {
                return;
            }
        }
    }
    if (dest[0] < dest[1] + span[1] && dest[1] < dest[0] + span[0]) {
        return;
    }

    ram = memory_region_get_ram_ptr(ddr);
    for (unsigned plane = 0; plane < 2; plane++) {
        uint64_t input = source[plane] + (uint64_t)trim_start * frame->pitch;

        for (unsigned row = 0; row < rows; row++) {
            memcpy(ram + dest[plane] + (uint64_t)row * out_pitch[plane],
                   ram + input + (uint64_t)row * frame->pitch, row_bytes);
        }
        memory_region_set_dirty(ddr, dest[plane], span[plane]);
    }
    r[S5M2_CNR_TRIGGER / 4] = 0;
    r[S5M2_CNR_INT_FLAG / 4] |= S5M2_CNR_DONE;
    s5m2_cnr_irq(cnr);
}

static uint64_t s5m2_cnr_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2Cnr *cnr = opaque;

    return cnr->regs[off / 4];
}

static void s5m2_cnr_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    S5M2Cnr *cnr = opaque;
    unsigned channel = off / S5M2_CNR_STRIDE;
    unsigned reg = off % S5M2_CNR_STRIDE;
    uint32_t *slot = &cnr->regs[off / 4];

    if (channel >= S5M2_CNR_CHANNELS) {
        *slot = value;
        return;
    }
    if (reg == S5M2_CNR_INT_FLAG) {
        *slot &= ~(uint32_t)value;
        s5m2_cnr_irq(cnr);
    } else {
        *slot = value;
        if (reg == S5M2_CNR_TRIGGER && (value & 1)) {
            s5m2_cnr_write_stripe(cnr, &cnr->regs[channel * (S5M2_CNR_STRIDE / 4)]);
        } else if (reg == S5M2_CNR_INT_ENABLE) {
            s5m2_cnr_irq(cnr);
        }
    }
}

static const MemoryRegionOps s5m2_cnr_ops = {
    .read = s5m2_cnr_read,
    .write = s5m2_cnr_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_cnr_reset(void *opaque)
{
    S5M2Cnr *cnr = opaque;

    memset(cnr->regs, 0, sizeof(cnr->regs));
    s5m2_cnr_irq(cnr);
}

static void s5m2_ltm_irq(S5M2Ltm *ltm, unsigned pipe)
{
    const uint32_t *r = ltm->regs[pipe];
    bool pending = r[S5M2_LTM_INT_FLAG / 4] & r[S5M2_LTM_INT_ENABLE / 4];

    s5m2_rtos_peripheral_irq(ltm->machine, 173 + pipe - S5M2_GIC_INTERNAL,
                           pending);
}

/* The observed still layout takes the paired SRO output as its input.
 * A host frame supplies the bytes at the end of LTM processing. */
static void s5m2_ltm_complete(S5M2MachineState *s, unsigned pipe)
{
    S5M2Ltm *ltm = &s->ltm;
    S5M2SroRegisters *sro = &s->sro_registers[pipe];
    S5M2LtmWindow *request = &ltm->window[pipe];
    uint32_t *r = ltm->regs[pipe];
    uint64_t reader = s5m2_sro_direct_pair(sro);
    bool same_window = false;
    size_t row_bytes;
    uint8_t *ram;

    if (!request->width || request->finished || !reader) {
        return;
    }
    for (unsigned window = 0; window < ARRAY_SIZE(s5m2_sro_windows); window++) {
        if (s5m2_sro_output_contains(sro, window, 0, reader, 1) &&
            s5m2_sro_output_contains(sro, window, 0, request->source, 1)) {
            same_window = true;
            break;
        }
    }
    if (!same_window) {
        return;
    }

    row_bytes = request->width * 2;
    ram = memory_region_get_ram_ptr(&ltm->still_ram);
    for (unsigned plane = 0; plane < 2; plane++) {
        size_t offset = plane * S5M2_LTM_STILL_PLANE + request->x;
        size_t span = (S5M2_LTM_STILL_ROWS - 1) * S5M2_LTM_STILL_PITCH + row_bytes;

        for (unsigned row = 0; row < S5M2_LTM_STILL_ROWS; row++) {
            size_t start = offset + row * S5M2_LTM_STILL_PITCH;

            memcpy(ram + start, ltm->frame + start, row_bytes);
        }
        memory_region_set_dirty(&ltm->still_ram, offset, span);
    }
    request->finished = true;
    if (request->x == 0 || request->x == ltm->still_row_end) {
        ltm->still_row_end = request->x + row_bytes;
    }
    r[S5M2_LTM_INT_FLAG / 4] |= S5M2_LTM_FINFL;
    s5m2_ltm_irq(ltm, pipe);
}

static void s5m2_ltm_start(S5M2Ltm *ltm, unsigned pipe)
{
    const uint32_t *r = ltm->regs[pipe];
    S5M2LtmWindow *request = &ltm->window[pipe];
    uint64_t source = s5m2_sen_u64(&r[0x860 / 4]);
    uint64_t output = s5m2_sen_u64(&r[0x870 / 4]);
    uint64_t x = output - S5M2_LTM_STILL_BASE;
    uint32_t width = r[0x880 / 4];

    /* The second horizontal window uses START while the first is still
     * marked running. Latch its geometry at the new trigger. */
    if (!ltm->frame || !source || s5m2_sen_u64(&r[0x868 / 4]) != source ||
        x >= S5M2_LTM_STILL_PITCH || (x & 1) || !width ||
        width > (S5M2_LTM_STILL_PITCH - x) / 2 ||
        s5m2_sen_u64(&r[0x878 / 4]) != output + S5M2_LTM_STILL_PLANE ||
        r[0x888 / 4] != S5M2_LTM_STILL_ROWS ||
        r[0x8c0 / 4] != S5M2_LTM_STILL_PITCH ||
        r[0x8c8 / 4] != S5M2_LTM_STILL_PITCH) {
        *request = (S5M2LtmWindow) { 0 };
        return;
    }
    if (request->source != source || request->x != x || request->width != width) {
        *request = (S5M2LtmWindow) { .source = source, .x = x, .width = width };
    }
    s5m2_ltm_complete(ltm->machine, pipe);
}

static uint64_t s5m2_ltm_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2Ltm *ltm = opaque;
    unsigned pipe = off / S5M2_LTM_STRIDE;
    unsigned reg = off % S5M2_LTM_STRIDE;

    return pipe < S5M2_ISP_PIPES && reg < sizeof(ltm->regs[0]) ?
           ltm->regs[pipe][reg / 4] : 0;
}

static void s5m2_ltm_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    S5M2Ltm *ltm = opaque;
    unsigned pipe = off / S5M2_LTM_STRIDE;
    unsigned reg = off % S5M2_LTM_STRIDE;

    if (reg >= sizeof(ltm->regs[0])) {
        return;
    }
    if (reg == S5M2_LTM_AKICK_TRIGGER || reg == S5M2_LTM_MAP_TRIGGER ||
        reg == S5M2_LTM_MAIN_TRIGGER) {
        value = deposit32(value, 0, 2, (value & 3) == 1 ? 1 : 2);
    }
    for (unsigned i = 0; i < S5M2_ISP_PIPES; i++) {
        if (pipe == i || pipe == S5M2_ISP_PIPES) {
            uint32_t *slot = &ltm->regs[i][reg / 4];

            *slot = reg == S5M2_LTM_INT_FLAG ? *slot & ~(uint32_t)value : value;
            if (reg == S5M2_LTM_MAIN_TRIGGER) {
                if ((value & 3) == 1) {
                    s5m2_ltm_start(ltm, i);
                } else {
                    ltm->window[i] = (S5M2LtmWindow) { 0 };
                }
            } else if (reg == S5M2_LTM_INT_ENABLE || reg == S5M2_LTM_INT_FLAG) {
                s5m2_ltm_irq(ltm, i);
            }
        }
    }
}

static const MemoryRegionOps s5m2_ltm_ops = {
    .read = s5m2_ltm_read,
    .write = s5m2_ltm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_ltm_reset(void *opaque)
{
    S5M2Ltm *ltm = opaque;

    memset(ltm->regs, 0, sizeof(ltm->regs));
    memset(ltm->window, 0, sizeof(ltm->window));
    ltm->still_row_end = 0;
    for (unsigned i = 0; i < S5M2_ISP_PIPES; i++) {
        ltm->regs[i][S5M2_LTM_AKICK_TRIGGER / 4] = 2;
        ltm->regs[i][S5M2_LTM_MAP_TRIGGER / 4] = 2;
        ltm->regs[i][S5M2_LTM_MAIN_TRIGGER / 4] = 2;
        s5m2_ltm_irq(ltm, i);
    }
}

static void s5m2_ltm_load_frame(S5M2MachineState *s, MemoryRegion *sysmem)
{
    const char *path = getenv("S5M2_LTM_YC_FRAME");
    size_t expected_size = 2 * S5M2_LTM_STILL_PLANE;
    g_autofree char *pixels = NULL;
    gsize size;
    struct stat st;

    if (!path) {
        return;
    }
    if (stat(path, &st) < 0 || !S_ISREG(st.st_mode) ||
        st.st_size != expected_size ||
        !g_file_get_contents(path, &pixels, &size, NULL) || size != expected_size) {
        error_report("s5m2: S5M2_LTM_YC_FRAME must be a regular file of %zu bytes: %s",
                     expected_size, path);
        exit(EXIT_FAILURE);
    }
    s->ltm.frame = (uint8_t *)g_steal_pointer(&pixels);
    memory_region_init_ram_nomigrate(&s->ltm.still_ram, OBJECT(s),
                                     "s5m2.ltm-still", size, &error_fatal);
    memory_region_add_subregion(sysmem, S5M2_LTM_STILL_BASE, &s->ltm.still_ram);
}

static void s5m2_tdnr_irq(S5M2Tdnr *tdnr, unsigned pipe)
{
    uint32_t *r = tdnr->regs[pipe];

    qemu_set_irq(tdnr->irq[pipe], !!(r[S5M2_TDNR_INT_STATUS / 4] &
                                     r[S5M2_TDNR_INT_ENABLE / 4]));
}

/* IM_COMP mode 9 doubles the DDR address and line pitch on the bus.
 * The captured still layout bypasses that converter. Its two high addresses
 * have experimental backing only when a matching host frame is supplied. */
static void s5m2_tdnr_submit(S5M2Tdnr *tdnr, unsigned pipe)
{
    const uint32_t *r = tdnr->regs[pipe];
    S5M2TdnrWrite request = { 0 };
    bool still = r[0x040 / 4] == S5M2_TDNR_STILL_MODE;
    uint64_t base = still ? S5M2_TDNR_STILL_BASE : S5M2_RAM_BASE;
    unsigned address_shift = still ? 0 : 1;
    uint64_t ram_size;
    unsigned slot;

    if (!tdnr->ram || r[0x044 / 4] != 0x10011 ||
        r[0x170 / 4] || r[0x174 / 4] || r[0x184 / 4]) {
        return;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(s5m2_tdnr_formats); i++) {
        unsigned stride = s5m2_tdnr_formats[i].pitch << address_shift;
        unsigned size = s5m2_tdnr_formats[i].width |
                        s5m2_tdnr_formats[i].height << 16;

        if (r[0x040 / 4] == s5m2_tdnr_formats[i].mode &&
            r[0x048 / 4] == size && r[0x180 / 4] == (stride | stride << 16)) {
            request.data = tdnr->frames[i];
            request.plane_size = s5m2_tdnr_formats[i].pitch *
                                 s5m2_tdnr_formats[i].height;
            break;
        }
    }
    if (!request.data) {
        return;
    }

    request.ram = still ? &tdnr->still_ram : tdnr->ram;
    ram_size = memory_region_size(request.ram);
    for (unsigned i = 0; i < 2; i++) {
        unsigned reg = 0x160 / 4 + 2 * i;
        uint64_t bus = r[reg] | (uint64_t)r[reg + 1] << 32;
        uint64_t pa = bus >> address_shift;

        if ((bus & 1) || pa < base || ram_size < request.plane_size ||
            pa - base > ram_size - request.plane_size) {
            return;
        }
        request.offset[i] = pa - base;
    }
    if (MAX(request.offset[0], request.offset[1]) -
        MIN(request.offset[0], request.offset[1]) < request.plane_size) {
        return;
    }

    /* The active transfer keeps its snapshot. Later programming replaces
     * the next buffer until the following vertical event consumes it. */
    slot = MIN(tdnr->queued[pipe], 1u);
    tdnr->requests[pipe][slot] = request;
    tdnr->queued[pipe] = slot + 1;
}

static void s5m2_tdnr_frame(S5M2Tdnr *tdnr, bool sensor_receiving)
{
    for (unsigned pipe = 0; pipe < S5M2_ISP_PIPES; pipe++) {
        const S5M2TdnrWrite *req = &tdnr->requests[pipe][0];
        uint8_t *ram;

        if (!tdnr->queued[pipe] ||
            (req->ram == &tdnr->still_ram && !sensor_receiving)) {
            continue;
        }
        ram = memory_region_get_ram_ptr(req->ram);
        for (unsigned plane = 0; plane < 2; plane++) {
            memcpy(ram + req->offset[plane], req->data + plane * req->plane_size,
                   req->plane_size);
            memory_region_set_dirty(req->ram, req->offset[plane], req->plane_size);
        }
        if (--tdnr->queued[pipe]) {
            tdnr->requests[pipe][0] = tdnr->requests[pipe][1];
        }
        tdnr->regs[pipe][S5M2_TDNR_INT_STATUS / 4] |= S5M2_TDNR_DONE;
        s5m2_tdnr_irq(tdnr, pipe);
    }
}

static void s5m2_tdnr_load_frames(S5M2MachineState *s, MemoryRegion *sysmem)
{
    const char *directory = getenv("S5M2_TDNR_FRAMES");
    S5M2Tdnr *tdnr = &s->tdnr;

    if (!directory || g_strcmp0(getenv("S5M2_ISP_EXPERIMENTAL"), "1")) {
        return;
    }
    if (!g_file_test(directory, G_FILE_TEST_IS_DIR)) {
        error_report("s5m2: TDNR frame directory does not exist: %s", directory);
        exit(EXIT_FAILURE);
    }
    for (unsigned i = 0; i < ARRAY_SIZE(s5m2_tdnr_formats); i++) {
        g_autofree char *path = g_build_filename(directory,
                                                 s5m2_tdnr_formats[i].name, NULL);
        size_t size = 2 * s5m2_tdnr_formats[i].pitch *
                      s5m2_tdnr_formats[i].height;
        struct stat st;
        FILE *file;

        if (stat(path, &st) < 0) {
            if (errno == ENOENT) {
                continue;
            }
            error_report("s5m2: cannot stat TDNR frame %s: %s", path, strerror(errno));
            exit(EXIT_FAILURE);
        }
        if (!S_ISREG(st.st_mode) || st.st_size != size) {
            error_report("s5m2: TDNR frame %s must be a regular file of %zu bytes", path, size);
            exit(EXIT_FAILURE);
        }
        file = fopen(path, "rb");
        if (!file) {
            error_report("s5m2: cannot read TDNR frame %s: %s", path, strerror(errno));
            exit(EXIT_FAILURE);
        }
        tdnr->frames[i] = g_malloc(size);
        if (fread(tdnr->frames[i], 1, size, file) != size ||
            fgetc(file) != EOF || ferror(file)) {
            error_report("s5m2: TDNR frame %s must contain exactly %zu bytes", path, size);
            exit(EXIT_FAILURE);
        }
        fclose(file);
        tdnr->ram = MACHINE(s)->ram;
        if (s5m2_tdnr_formats[i].mode == S5M2_TDNR_STILL_MODE) {
            memory_region_init_ram_nomigrate(&tdnr->still_ram, OBJECT(s),
                                             "s5m2.tdnr-still", size,
                                             &error_fatal);
            memory_region_add_subregion(sysmem, S5M2_TDNR_STILL_BASE,
                                        &tdnr->still_ram);
        } else {
            tdnr->preview_supplied = true;
        }
    }
    if (!tdnr->ram) {
        error_report("s5m2: no supported TDNR frame files in %s", directory);
        exit(EXIT_FAILURE);
    }
    /* The RTOS dispatchers for INTIDs 206/207 call the wrappers at
     * 0x11dae37c0/0x11dae37d0, passing pipe 0/1 to IM_3DNR_Int_Handler. */
    for (unsigned pipe = 0; pipe < S5M2_ISP_PIPES; pipe++) {
        tdnr->irq[pipe] = qemu_allocate_irq(s5m2_rtos_peripheral_irq, s,
                                            206 + pipe - S5M2_GIC_INTERNAL);
    }
}

static uint64_t s5m2_tdnr_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2Tdnr *tdnr = opaque;
    unsigned pipe = off / S5M2_TDNR_STRIDE;
    unsigned reg = off % S5M2_TDNR_STRIDE;

    if (pipe == S5M2_ISP_PIPES || reg > S5M2_TDNR_AUTO_TRIGGER) {
        return 0;
    }
    return tdnr->regs[pipe][reg / 4];
}

static void s5m2_tdnr_write(void *opaque, hwaddr off, uint64_t value,
                            unsigned size)
{
    S5M2Tdnr *tdnr = opaque;
    unsigned pipe = off / S5M2_TDNR_STRIDE;
    unsigned reg = off % S5M2_TDNR_STRIDE;
    uint32_t mask = UINT32_MAX;

    switch (reg) {
    case S5M2_TDNR_TRIGGER:
        value = (value & 3) == 1 ? 3 : 2;
        break;
    case S5M2_TDNR_AUTO_TRIGGER:
        value = (value & 3) == 1 ? 1 : 2;
        break;
    case S5M2_TDNR_INT_ENABLE:
        mask = 0x1111;
        break;
    case S5M2_TDNR_INT_STATUS:
        break;
    case 0x040:                      /* TDNRFRM */
        mask = 0x133;
        break;
    case 0x044:                      /* TDNRCTL input interface and motion map */
        mask = 0x11111;
        break;
    case 0x048:                      /* 14-bit active width and height */
        mask = 0x3fff3fff;
        break;
    case 0x160 ... 0x174:            /* three 64-bit write addresses */
    case 0x180:                      /* first and second line strides */
        break;
    case 0x184:                      /* third line stride */
        mask = 0xffff;
        break;
    default:
        return;
    }

    for (unsigned i = 0; i < S5M2_ISP_PIPES; i++) {
        if (i == pipe || pipe == S5M2_ISP_PIPES) {
            uint32_t *word = &tdnr->regs[i][reg / 4];
            uint32_t old = *word;

            if (reg == S5M2_TDNR_INT_STATUS) {
                *word &= ~value;
            } else {
                *word = value & mask;
            }
            if (reg == S5M2_TDNR_INT_ENABLE || reg == S5M2_TDNR_INT_STATUS) {
                s5m2_tdnr_irq(tdnr, i);
            } else if (reg == S5M2_TDNR_TRIGGER) {
                tdnr->written[i] = 0;
                if (value == 2) {
                    tdnr->queued[i] = 0;
                } else if (old != 3) {
                    s5m2_tdnr_submit(tdnr, i);
                }
            } else if (reg >= 0x160 && reg <= 0x16c) {
                tdnr->written[i] |= BIT((reg - 0x160) / 4);
            } else if (reg == 0x180) {
                tdnr->written[i] |= BIT(4);
            } else if (reg == 0x184) {
                /* IM_3DNR_Set_Tdnrw_Ghsize finishes each address update.
                 * A complete descriptor rewrites four address words and pitch. */
                if (tdnr->written[i] == 0x1f &&
                    tdnr->regs[i][S5M2_TDNR_TRIGGER / 4] == 3) {
                    s5m2_tdnr_submit(tdnr, i);
                }
                tdnr->written[i] = 0;
            }
        }
    }
}

static const MemoryRegionOps s5m2_tdnr_ops = {
    .read = s5m2_tdnr_read,
    .write = s5m2_tdnr_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    /* The native driver uses a single STR Xn for each DMA address. */
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_tdnr_reset(void *opaque)
{
    S5M2Tdnr *tdnr = opaque;

    memset(tdnr->regs, 0, sizeof(tdnr->regs));
    for (unsigned i = 0; i < S5M2_ISP_PIPES; i++) {
        tdnr->regs[i][S5M2_TDNR_TRIGGER / 4] = 2;
        tdnr->regs[i][S5M2_TDNR_AUTO_TRIGGER / 4] = 2;
        tdnr->queued[i] = 0;
        tdnr->written[i] = 0;
        qemu_irq_lower(tdnr->irq[i]);
    }
}

/* ZM_ON_AXIW64_W1_AXI through W3_AXI are independent enable registers.
 * The RTOS reads them back before programming the zoom output. */
static uint64_t s5m2_zoom_port_read(void *opaque, hwaddr offset, unsigned size)
{
    S5M2ZoomWritePorts *ports = opaque;

    return ports->enabled[offset / sizeof(uint32_t)];
}

static void s5m2_zoom_port_write(void *opaque, hwaddr offset, uint64_t value,
                                 unsigned size)
{
    S5M2ZoomWritePorts *ports = opaque;

    ports->enabled[offset / sizeof(uint32_t)] = value & 1;
}

static const MemoryRegionOps s5m2_zoom_port_ops = {
    .read = s5m2_zoom_port_read,
    .write = s5m2_zoom_port_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_zoom_ports_reset(void *opaque)
{
    S5M2ZoomWritePorts *ports = opaque;

    memset(ports->enabled, 0, sizeof(ports->enabled));
}

static void s5m2_create_isp_triggers(S5M2MachineState *s,
                                     S5M2IspTriggers *block,
                                     MemoryRegion *sysmem, const char *name,
                                     hwaddr base, unsigned stride,
                                     bool dual_pipe,
                                     const unsigned *offsets, size_t count)
{
    unsigned ports = dual_pipe ? S5M2_ISP_PIPES + 1 : 1;
    const MemoryRegionOps *ops = block->sro_machine ?
                                 &s5m2_sro_ops : &s5m2_isp_trigger_ops;

    assert(count <= S5M2_ISP_MAX_TRIGGERS);
    block->pipe_stride = stride;
    block->offsets = offsets;
    block->count = count;
    memory_region_init_io(&block->mmio, OBJECT(s), ops, block,
                          name, ports * stride);
    memory_region_add_subregion(sysmem, base, &block->mmio);
    qemu_register_reset(s5m2_isp_trigger_reset, block);
}

/* The RTOS programs a buffer's three address-conversion parameters while
 * stopped (state 2) and can update the last one while active (state 3). */
static uint64_t s5m2_br_read(void *opaque, hwaddr off, unsigned size)
{
    uint32_t *regs = opaque;

    if (off == 0) {
        return 2 | (regs[0] & 1);
    }
    return regs[off / 4];
}

static void s5m2_br_write(void *opaque, hwaddr off, uint64_t value,
                          unsigned size)
{
    uint32_t *regs = opaque;

    regs[off / 4] = value;
}

static const MemoryRegionOps s5m2_br_ops = {
    .read = s5m2_br_read,
    .write = s5m2_br_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_br_reset(void *opaque)
{
    S5M2BufferReader *br = opaque;

    memset(br->regs, 0, sizeof(br->regs));
}

static void s5m2_create_br(S5M2MachineState *s, S5M2BufferReader *br,
                           MemoryRegion *sysmem, const char *name,
                           hwaddr base, unsigned count)
{
    assert(count <= ARRAY_SIZE(br->regs));
    for (unsigned i = 0; i < count; i++) {
        memory_region_init_io(&br->mmio[i], OBJECT(s), &s5m2_br_ops,
                              br->regs[i], name, sizeof(br->regs[i]));
        memory_region_add_subregion(sysmem, base + i * S5M2_BR_STRIDE,
                                    &br->mmio[i]);
    }
    qemu_register_reset(s5m2_br_reset, br);
}

static void s5m2_sro_buffer_descriptors_reset(void *opaque)
{
    S5M2SroBufferDescriptors *descriptors = opaque;

    memset(descriptors->regs, 0, sizeof(descriptors->regs));
}

static void s5m2_create_sro_buffer_descriptors(S5M2MachineState *s,
                                              MemoryRegion *sysmem, hwaddr base)
{
    S5M2SroBufferDescriptors *descriptors = &s->sro_buffer_descriptors;

    for (unsigned i = 0; i < ARRAY_SIZE(descriptors->regs); i++) {
        memory_region_init_io(&descriptors->mmio[i], OBJECT(s),
                              &s5m2_config_words_ops, descriptors->regs[i],
                              "s5m2.addrconv-br2-descriptor",
                              sizeof(descriptors->regs[i]));
        memory_region_add_subregion(sysmem, base + S5M2_BR_DESCRIPTOR_OFFSET +
                                    i * S5M2_BR_STRIDE, &descriptors->mmio[i]);
    }
    qemu_register_reset(s5m2_sro_buffer_descriptors_reset, descriptors);
}

static void s5m2_ldcha_irq(S5M2Stu *stu, bool level)
{
    s5m2_rtos_peripheral_irq(stu->machine, LDCHA_INTID - S5M2_GIC_INTERNAL,
                            level);
}

static void s5m2_ldcha_transfer(S5M2Stu *stu)
{
    uint32_t *r = stu->regs;
    MemoryRegion *ram = MACHINE(stu->machine)->ram;
    unsigned width = r[LDCHA_WIDTH / 4] >> 4;
    unsigned height = r[LDCHA_HEIGHT / 4] >> 4;
    uint32_t format = r[LDCHA_FORMAT / 4];
    unsigned nx = extract32(format, 8, 6);
    unsigned ny = extract32(format, 16, 6);
    unsigned sx = extract32(format, 0, 3);
    unsigned sy = extract32(format, 4, 3);
    uint32_t length = r[STU_LENGTH / 4];
    uint64_t dest = ((uint64_t)extract32(r[STU_DDR_HIGH / 4], 12, 8) << 28) |
                    extract32(r[STU_DDR_LOW / 4], 0, 28);
    uint64_t capacity = memory_region_size(ram);
    uint64_t offset = dest - S5M2_RAM_BASE;
    uint64_t columns, rows, words_per_tile, expected;
    g_autofree char *name = NULL;
    g_autofree char *path = NULL;
    g_autofree char *grid = NULL;
    gsize size;
    struct stat st;

    if (!stu->grid_dir || !(r[STU_TRANSFER / 4] & 1) ||
        (format & 0xff000000) != BIT(28) || nx < 2 || ny < 2 ||
        !width || width > 8192 || !height || height > 8192 ||
        !length || length > 0xffffff || length > capacity ||
        (dest & 63) || offset > capacity - length) {
        return;
    }

    /* Match the packed-grid transfer size calculated by the V3.7 driver. */
    columns = DIV_ROUND_UP(width, (nx - 1) << sx);
    rows = DIV_ROUND_UP(height, (ny - 1) << sy);
    words_per_tile = 2 + (2 * nx * ny) / 3;
    if (((columns * rows * words_per_tile) & 7) == 1) {
        if (columns > rows) {
            columns++;
        } else {
            rows++;
        }
    }
    expected = columns * rows * words_per_tile * sizeof(uint64_t);
    if (length != expected) {
        return;
    }

    name = g_strdup_printf("%ux%u-%08x.grid", width, height, format);
    path = g_build_filename(stu->grid_dir, name, NULL);
    if (stat(path, &st) < 0 || !S_ISREG(st.st_mode) || st.st_size != length ||
        !g_file_get_contents(path, &grid, &size, NULL) || size != length) {
        return;
    }

    memcpy((uint8_t *)memory_region_get_ram_ptr(ram) + offset, grid, size);
    memory_region_set_dirty(ram, offset, size);
    r[STU_TRANSFER / 4] &= ~1u;
    r[LDCHA_RUN / 4] &= ~1u;
    s5m2_ldcha_irq(stu, true);
}

static uint64_t s5m2_stu_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2Stu *stu = opaque;

    return stu->regs[off / 4];
}

static void s5m2_stu_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    S5M2Stu *stu = opaque;

    stu->regs[off / 4] = value;
    if (off == LDCHA_RUN && (value & 1)) {
        s5m2_ldcha_transfer(stu);
    } else if ((off == STU_RESET && (value & BIT(10))) ||
               (off == LDCHA_RUN && !(value & 1))) {
        s5m2_ldcha_irq(stu, false);
    }
}

static const MemoryRegionOps s5m2_stu_ops = {
    .read = s5m2_stu_read,
    .write = s5m2_stu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_stu_reset(void *opaque)
{
    S5M2Stu *stu = opaque;

    memset(stu->regs, 0, sizeof(stu->regs));
    s5m2_ldcha_irq(stu, false);
}

enum {
    IPU_INT_ENABLE = 0,
    IPU_INT_CLEAR = 4,
    IPU_INT_STATUS = 8,
    IPU_DCE_IDLE = 0x1c,
    IPU_INTID = 149,
    DCE_WORK_BANK = 0x200,
    DCE_RUN = 0x208,
    DCE_GRID_RUN = 0x20c,
    DCE_DDR_BASE = 0x20008,
    DCE_FIRST_IDLE = 7,
    DCE_FIRST_DONE = 9,
    DCE_IDLE_MASK = 0xff << DCE_FIRST_IDLE,
};

static void s5m2_ipu_irq(S5M2Ipu *ipu)
{
    uint32_t *regs = ipu->wrapper.regs;
    bool pending = regs[IPU_INT_STATUS / 4] & regs[IPU_INT_ENABLE / 4];

    s5m2_rtos_peripheral_irq(ipu->machine, IPU_INTID - S5M2_GIC_INTERNAL,
                            pending);
}

static uint64_t s5m2_dce_address(const uint32_t *regs, uint32_t offset)
{
    uint64_t base = (uint64_t)regs[DCE_DDR_BASE / 4] << 32 |
                    regs[DCE_DDR_BASE / 4 + 1];

    /* The still DCE port presents the CNR buffers in a 31-bit aperture. */
    return 0x400000000ULL | ((base + offset) & 0x7fffffff);
}

static bool s5m2_dce_process(S5M2IpuRegisters *bank)
{
    S5M2Ipu *ipu = bank->ipu;
    MemoryRegion *ddr = MACHINE(ipu->machine)->ram;
    uint64_t capacity = MIN(memory_region_size(ddr), 0x480000000ULL - S5M2_RAM_BASE);
    const uint32_t *r = bank->regs;
    uint32_t mode = r[0];
    unsigned in_width = r[0x14 / 4] & 0xffff;
    unsigned rows = r[0x14 / 4] >> 16;
    unsigned out_width = r[0x38 / 4] & 0xffff;
    unsigned in_pitch = r[0x18 / 4], out_pitch = r[0x3c / 4];
    unsigned in_bytes = DIV_ROUND_UP(in_width, 3) * 4;
    unsigned out_bytes = DIV_ROUND_UP(out_width, 3) * 4;
    unsigned complete = in_width / 3;
    bool chroma = mode == 0x50080033;
    uint64_t source = s5m2_dce_address(r, r[0x10 / 4]) - S5M2_RAM_BASE;
    uint64_t dest = s5m2_dce_address(r, r[0x34 / 4]) - S5M2_RAM_BASE;
    uint64_t input_span, output_span;
    uint8_t *ram;

    /* Identity lens mode for the still path. Keep 10-bit samples packed and
     * replicate the final luma sample or chroma pair across the right edge. */
    if (!ipu->identity || (mode != 0x50080003 && !chroma) ||
        r[DCE_WORK_BANK / 4] != 0 || !rows || !in_width ||
        ((source | dest | in_pitch | out_pitch) & 15) ||
        (in_width & 1) || out_width != in_width + 4 ||
        (r[0x38 / 4] >> 16) != rows ||
        in_bytes > in_pitch || out_bytes > out_pitch) {
        return false;
    }
    input_span = (uint64_t)(rows - 1) * in_pitch + in_bytes;
    output_span = (uint64_t)(rows - 1) * out_pitch + out_bytes;
    if (input_span > capacity || output_span > capacity ||
        source > capacity - input_span || dest > capacity - output_span ||
        (source < dest + output_span && dest < source + input_span)) {
        return false;
    }

    ram = memory_region_get_ram_ptr(ddr);
    for (unsigned row = 0; row < rows; row++) {
        const uint8_t *input = ram + source + (uint64_t)row * in_pitch;
        uint8_t *output = ram + dest + (uint64_t)row * out_pitch;

        memcpy(output, input, complete * 4);
        for (unsigned word = complete; word < out_bytes / 4; word++) {
            uint32_t packed = 0;

            for (unsigned lane = 0; lane < 3 && word * 3 + lane < out_width;
                 lane++) {
                unsigned col = word * 3 + lane;
                unsigned input_col = col;

                if (col >= in_width) {
                    input_col = in_width - (chroma ? 2 - (col & 1) : 1);
                }
                packed |= s5m2_packed10_sample(input, input_col) << (lane * 10);
            }
            stl_le_p(output + word * 4, packed);
        }
    }
    memory_region_set_dirty(ddr, dest, output_span);
    return true;
}

static void s5m2_ipu_reset(void *opaque)
{
    S5M2IpuRegisters *bank = opaque;
    S5M2Ipu *ipu = bank->ipu;

    memset(bank->regs, 0, bank->size);
    if (bank != &ipu->wrapper) {
        unsigned core = bank - ipu->core;

        ipu->busy &= ~(3u << (DCE_FIRST_IDLE + 2 * core));
        ipu->wrapper.regs[IPU_INT_STATUS / 4] &=
            ~(3u << (DCE_FIRST_DONE + 2 * core));
    }
    s5m2_ipu_irq(ipu);
}

static uint64_t s5m2_ipu_read(void *opaque, hwaddr offset, unsigned size)
{
    S5M2IpuRegisters *bank = opaque;
    S5M2Ipu *ipu = bank->ipu;

    if (bank == &ipu->wrapper && offset == IPU_DCE_IDLE) {
        return DCE_IDLE_MASK & ~ipu->busy;
    }
    return offset == bank->version_offset ? bank->version : bank->regs[offset / 4];
}

static void s5m2_ipu_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    S5M2IpuRegisters *bank = opaque;
    S5M2Ipu *ipu = bank->ipu;
    bool wrapper = bank == &ipu->wrapper;

    if (offset == bank->reset_offset) {
        if (value & 1) {
            s5m2_ipu_reset(bank);
        }
    } else if (wrapper && offset == IPU_INT_CLEAR) {
        bank->regs[IPU_INT_STATUS / 4] &= ~value;
        s5m2_ipu_irq(ipu);
    } else if (wrapper && offset == IPU_INT_ENABLE) {
        bank->regs[IPU_INT_ENABLE / 4] = value;
        s5m2_ipu_irq(ipu);
    } else if (!wrapper && (offset == DCE_RUN || offset == DCE_GRID_RUN)) {
        unsigned core = bank - ipu->core;
        unsigned task = offset == DCE_GRID_RUN;
        uint32_t busy = BIT(DCE_FIRST_IDLE + 2 * core + task);
        bool start = (value & 1) && !(bank->regs[offset / 4] & 1);

        bank->regs[offset / 4] = value;
        if (!(value & 1)) {
            ipu->busy &= ~busy;
        }
        if (start) {
            ipu->busy |= busy;
            if (!task && s5m2_dce_process(bank)) {
                ipu->busy &= ~busy;
                ipu->wrapper.regs[IPU_INT_STATUS / 4] |=
                    BIT(DCE_FIRST_DONE + 2 * core);
                s5m2_ipu_irq(ipu);
            }
        }
    } else if (offset != bank->version_offset &&
               !(wrapper && (offset == IPU_INT_STATUS || offset == IPU_DCE_IDLE))) {
        bank->regs[offset / 4] = value;
    }
}

static const MemoryRegionOps s5m2_ipu_ops = {
    .read = s5m2_ipu_read,
    .write = s5m2_ipu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_create_ipu_bank(S5M2MachineState *s, MemoryRegion *sysmem,
                                S5M2IpuRegisters *bank, hwaddr base,
                                const char *name)
{
    bank->ipu = &s->ipu;
    bank->regs = g_malloc0(bank->size);
    memory_region_init_io(&bank->mmio, OBJECT(s), &s5m2_ipu_ops, bank, name,
                          bank->size);
    memory_region_add_subregion(sysmem, base, &bank->mmio);
    qemu_register_reset(s5m2_ipu_reset, bank);
}

static void s5m2_create_ipu(S5M2MachineState *s, MemoryRegion *sysmem)
{
    S5M2Ipu *ipu = &s->ipu;

    ipu->machine = s;
    ipu->identity = g_strcmp0(getenv("S5M2_DCE_IDENTITY"), "1") == 0;
    ipu->wrapper.size = 0x1000;
    ipu->wrapper.version_offset = 0x0c;
    ipu->wrapper.version = 0x310;
    ipu->wrapper.reset_offset = 0x24;
    s5m2_create_ipu_bank(s, sysmem, &ipu->wrapper, 0x1e800000, "s5m2.ipu");
    for (unsigned core = 0; core < ARRAY_SIZE(ipu->core); core++) {
        S5M2IpuRegisters *bank = &ipu->core[core];

        bank->size = 0x20100;
        bank->version_offset = 0x20000;
        bank->version = 0x320;
        bank->reset_offset = 0x20004;
        s5m2_create_ipu_bank(s, sysmem, bank, 0x1e940000 + core * 0x40000,
                             "s5m2.dce");
    }
}

static void s5m2_create_rsz(S5M2MachineState *s, MemoryRegion *sysmem)
{
    static const struct {
        const char *name;
        hwaddr base;
        unsigned channels;
    } banks[] = {
        { "s5m2.rsz-input",  0x16421000, 3 },
        { "s5m2.rsz-output", 0x16422000, 5 },
        { "s5m2.rsz-core",   0x16423000, 5 },
        { "s5m2.rsz-blend",  0x1642c000, 1 },
    };

    s->rsz_irq = qemu_allocate_irq(s5m2_rtos_peripheral_irq, s,
                                   0xab - S5M2_GIC_INTERNAL);
    for (size_t i = 0; i < ARRAY_SIZE(banks); i++) {
        S5M2RszBank *bank = &s->rsz[i];

        bank->machine = s;
        bank->index = i;
        bank->channels = banks[i].channels;
        memory_region_init_io(&bank->mmio, OBJECT(s), &s5m2_rsz_ops, bank,
                              banks[i].name,
                              banks[i].channels * S5M2_RSZ_CHANNEL_STRIDE);
        memory_region_add_subregion(sysmem, banks[i].base, &bank->mmio);
        qemu_register_reset(s5m2_rsz_reset, bank);
    }
}

static void s5m2_sro_load_output(S5M2MachineState *s)
{
    for (unsigned i = 0; i < ARRAY_SIZE(s5m2_sro_windows); i++) {
        const S5M2SroRawWindow *window = &s5m2_sro_windows[i];
        const char *path = getenv(window->output_env);
        unsigned expected_size = window->write_width * 4 * S5M2_SRO_OUTPUT_LINES *
                                 S5M2_SRO_RAW_CHANNELS;
        struct stat st;
        char *pixels = NULL;
        gsize size;

        if (!path) {
            continue;
        }
        if (!s->sensor_write.frame || stat(path, &st) < 0 ||
            !S_ISREG(st.st_mode) || st.st_size != expected_size ||
            !g_file_get_contents(path, &pixels, &size, NULL) || size != expected_size) {
            error_report("s5m2: %s requires a paired SEN RAW input and "
                         "a %u-byte output file: %s", window->output_env,
                         expected_size, path);
            g_free(pixels);
            continue;
        }
        s->sro_output[i] = (uint8_t *)pixels;
    }
}

/* V3.7 waits for each unit's idle state before handing a slot back to
 * the ISP front end, including on a board with no injected frame data. */
static void s5m2_create_isp_pipeline(S5M2MachineState *s, MemoryRegion *sysmem)
{
    /* SEN.SDC[0..13] and SEN.AFPB[0..3] share this single aperture. */
    static const unsigned sen_filters[] = {
        0x0000, 0x0800, 0x1000, 0x1800, 0x2000, 0x2800, 0x3000,
        0x3800, 0x4000, 0x4800, 0x5000, 0x5800, 0x6000, 0x6800,
        0x7000, 0x7100, 0x7200, 0x7300,
    };
    static const unsigned b2r[] = { 0x004, 0x800, 0xa80, 0xc00 };
    /* ce_imgpipe_b2b_wait_stop_all checks these on each pipe. */
    static const unsigned b2b[] = {
        0x0200, 0x0300, 0x0800, 0x1000, 0x1200, 0x1400, 0x1800,
        0x1900, 0x1c00, 0x2700, 0x2800, 0x2c00, 0x2d00, 0x2f00,
        0x3000, 0x3600, 0x3700,
    };
    static const unsigned sro[] = {
        /* SRO stop checks depend on the configured container links. */
        S5M2_SRO_PG_BASE,
        0x0400, 0x1000, 0x1800, 0x2000, 0x2400, 0x2800, 0x2900,
        0x2b00, 0x2c00, 0x2e00, 0x2f00, 0x3000, 0x3400, 0x3800,
        0x3c00, 0x3d00, /* IM_PRO_SRO_P2M_Get_Trg channels 0 and 1 */
        0x3e00, 0x3f00, 0x4000, 0x4100, 0x4200, 0x4300, 0x4400,
        0x4500, 0x4600, 0x4700, 0x4800, 0x4900, 0x4a00, 0x4b00,
        0x4c00, 0x4d00, 0x4e00, 0x4f00, 0x5000, 0x5100,
    };

    s5m2_create_isp_triggers(s, &s->sen_filters, sysmem,
                             "s5m2.sen-filters", 0x16007800, 0x7400, false,
                             sen_filters, ARRAY_SIZE(sen_filters));
    memory_region_init_io(&s->tdnr.mmio, OBJECT(s), &s5m2_tdnr_ops,
                          &s->tdnr, "s5m2.tdnr",
                          (S5M2_ISP_PIPES + 1) * S5M2_TDNR_STRIDE);
    memory_region_add_subregion(sysmem, 0x162c0000, &s->tdnr.mmio);
    s5m2_tdnr_load_frames(s, sysmem);
    qemu_register_reset(s5m2_tdnr_reset, &s->tdnr);
    s->ltm.machine = s;
    memory_region_init_io(&s->ltm.mmio, OBJECT(s), &s5m2_ltm_ops, &s->ltm,
                          "s5m2.ltm", (S5M2_ISP_PIPES + 1) * S5M2_LTM_STRIDE);
    memory_region_add_subregion(sysmem, 0x16240000, &s->ltm.mmio);
    s5m2_ltm_load_frame(s, sysmem);
    qemu_register_reset(s5m2_ltm_reset, &s->ltm);
    s5m2_create_isp_triggers(s, &s->b2r, sysmem, "s5m2.b2r",
                             0x16220000, 0x1000, true,
                             b2r, ARRAY_SIZE(b2r));
    s->b2r.layout = ISP_TRG_B2R;
    s5m2_create_isp_triggers(s, &s->b2b, sysmem, "s5m2.b2b",
                             0x16200000, 0x8000, true,
                             b2b, ARRAY_SIZE(b2b));
    s->sro.sro_machine = s;
    s5m2_sro_load_output(s);
    s5m2_create_isp_triggers(s, &s->sro, sysmem, "s5m2.sro",
                             0x16100000, 0x8000, true,
                             sro, ARRAY_SIZE(sro));
    for (unsigned pipe = 0; pipe < ARRAY_SIZE(s->r2y); pipe++) {
        S5M2R2y *r2y = &s->r2y[pipe];

        r2y->machine = s;
        r2y->pipe = pipe;
        memory_region_init_io(&r2y->mmio, OBJECT(s), &s5m2_r2y_ops, r2y,
                              "s5m2.r2y", sizeof(r2y->regs));
        memory_region_add_subregion(sysmem, 0x16300000 + pipe * 0x80000,
                                    &r2y->mmio);
        qemu_register_reset(s5m2_r2y_reset, r2y);
    }
    s->cnr.machine = s;
    memory_region_init_io(&s->cnr.mmio, OBJECT(s), &s5m2_cnr_ops, &s->cnr,
                          "s5m2.cnr-offline", sizeof(s->cnr.regs));
    memory_region_add_subregion(sysmem, 0x16401000, &s->cnr.mmio);
    qemu_register_reset(s5m2_cnr_reset, &s->cnr);

    s->stu.machine = s;
    s->stu.grid_dir = getenv("S5M2_LDCHA_GRIDS");
    memory_region_init_io(&s->stu.mmio, OBJECT(s), &s5m2_stu_ops, &s->stu,
                          "s5m2.stu", sizeof(s->stu.regs));
    memory_region_add_subregion(sysmem, 0x17160000, &s->stu.mmio);
    qemu_register_reset(s5m2_stu_reset, &s->stu);
    s5m2_create_ipu(s, sysmem);
}

static void s5m2_create_sensor_banks(S5M2MachineState *s, MemoryRegion *sysmem)
{
    static const struct {
        hwaddr base;
        unsigned channels;
        unsigned stride;
        unsigned trigger;
        const char *name;
    } layout[] = {
        { 0x16000800, 4, 0x100, 0, "s5m2.sensor-sg" },
        { 0x16000C00, 4, 0x200, 0, "s5m2.sensor-pg" },
        { 0x16002400, 4, 0x100, 4, "s5m2.sensor-mipid" },
        { 0x16002800, 2, 0x100, 4, "s5m2.sensor-mpimbrd" },
        { 0x16002A00, 2, 0x100, 0, "s5m2.sensor-linkmgd" },
        { 0x16002C00, 4, 0x100, 0, "s5m2.sensor-moni" },
        { 0x16003000, 4, 0x200, 0, "s5m2.sensor-ldiv" },
        { 0x16003800, 8, 0x100, 0, "s5m2.sensor-lnr" },
    };
    S5M2SensorTiming *timing = &s->sensor_timing;

    if (getenv("S5M2_SENSOR_SYNC")) {
        S5M2SsgCounter *counter = &s->ssg_counter;

        counter->irq = qemu_allocate_irq(s5m2_rtos_peripheral_irq, s,
                                         S5M2_SSG_COUNTER_INTID - S5M2_GIC_INTERNAL);
        timer_init_ns(&counter->timer, QEMU_CLOCK_VIRTUAL,
                      s5m2_ssg_counter_expire, counter);
        qemu_register_reset(s5m2_ssg_counter_reset, counter);

        s5m2_create_sensor_rx(&s->sensor_rx, OBJECT(s), sysmem,
                              s5m2_sensor_link_changed, timing);
        s5m2_image_spi_init(&s->image_spi, OBJECT(s), sysmem, MACHINE(s)->ram,
                            qemu_allocate_irq(s5m2_rtos_peripheral_irq, s, 289),
                            qemu_allocate_irq(s5m2_rtos_peripheral_irq, s, 323));
        timing->machine = s;
        timing->invert_sg_test = getenv("S5M2_TEST_SG_INVERT") != NULL;
        for (unsigned i = 0; i < ARRAY_SIZE(timing->vmi); i++) {
            S5M2VmiCompare *cmp = &timing->vmi[i];

            cmp->timing = timing;
            cmp->flag = BIT(4 * i);
            timer_init_ns(&cmp->event, QEMU_CLOCK_VIRTUAL, s5m2_vmi_match, cmp);
        }
        for (unsigned i = 0; i < ARRAY_SIZE(timing->sg); i++) {
            S5M2SgSignal *sg = &timing->sg[i];

            sg->timing = timing;
            sg->channel = i;
            timer_init_ns(&sg->frame, QEMU_CLOCK_VIRTUAL, s5m2_sensor_frame, sg);
            for (unsigned n = 0; n < ARRAY_SIZE(sg->edges); n++) {
                S5M2SgEdge *edge = &sg->edges[n];

                edge->timing = timing;
                edge->channel = i;
                timer_init_ns(&edge->event, QEMU_CLOCK_VIRTUAL,
                              s5m2_sg_edge, edge);
            }
        }
        timing->irq = qdev_get_gpio_in(DEVICE(&s->gic),
                                      S5M2_SG_VD_INTID - S5M2_GIC_INTERNAL);
        memory_region_init_io(&timing->mmio, OBJECT(s), &s5m2_sensor_top_ops,
                              timing, "s5m2.sensor-top", S5M2_SENTOP_SIZE);
        memory_region_add_subregion(sysmem, S5M2_SENTOP_BASE, &timing->mmio);
        s->sensor_banks[0].timing = timing;
        qemu_register_reset(s5m2_sensor_reset, s);
    }

    QEMU_BUILD_BUG_ON(ARRAY_SIZE(layout) != ARRAY_SIZE(s->sensor_banks));
    for (size_t i = 0; i < ARRAY_SIZE(layout); i++) {
        S5M2SensorBank *bank = &s->sensor_banks[i];

        bank->stride = layout[i].stride;
        bank->trigger = layout[i].trigger;
        memory_region_init_io(&bank->mmio, OBJECT(s), &s5m2_ssg_ops, bank,
                              layout[i].name, layout[i].channels * bank->stride);
        memory_region_add_subregion(sysmem, layout[i].base, &bank->mmio);
    }
}

static const char s5m2_v37_app_sha256[] =
    "674d5c8fe928b413655d4014e9f62bd4fdaa32c8dc6746c7ffa5c6c1b2a2c622";

static void s5m2_write_rtos_descriptor(S5M2MachineState *s, size_t offset,
                                      uint32_t unpacked, uint32_t packed)
{
    uint8_t *descriptor = memory_region_get_ram_ptr(&s->lowram);

    descriptor += offset;
    stl_le_p(descriptor, unpacked);
    stl_le_p(descriptor + 4, packed);
    descriptor[8] = 0; /* The RTOS must decompress the payload. */
}

static void s5m2_stage_rtos_payload(S5M2MachineState *s, const char *path,
                                    bool raw_block)
{
    MachineState *machine = MACHINE(s);
    uint8_t *payload;
    bool use_guest_ram;
    g_autofree char *checksum = NULL;
    FILE *input;
    size_t size = S5M2_PAYLOAD_SIZE;
    size_t unpacked_size = S5M2_PAYLOAD_UNPACKED_SIZE;
    size_t descriptor_offset = S5M2_PAYLOAD_DESCRIPTOR;
    const char *stock_hash = s5m2_v37_app_sha256;
    long offset = 0;

    input = fopen(path, "rb");
    if (!input) {
        error_report("s5m2: cannot open RTOS payload '%s': %s",
                     path, strerror(errno));
        exit(1);
    }

    if (raw_block) {
        long length = fseek(input, 0, SEEK_END) == 0 ? ftell(input) : -1;

        if (length <= 0 || length > S5M2_PAYLOAD_MAX_SIZE) {
            fclose(input);
            error_report("s5m2: raw RTOS block must be between 1 byte and 16 MiB");
            exit(1);
        }
        size = length;
    } else {
        uint8_t header[8];

        /* The verified partition starts with the image and block lengths.
         * Older exports include an extra 0x200 bytes ahead of the block. */
        offset = S5M2_PAYLOAD_LEGACY_OFFSET;
        if (fread(header, 1, sizeof(header), input) == sizeof(header)) {
            /* 第一字是解压后大小，三版互不相同；第二字是压缩后大小，随内容
             * 变化，不能当作版本判据（改过的块会因此落回 legacy 偏移）。 */
            if (ldl_le_p(header) == 0x22694f0) {
                /* V3.6 reads the boot descriptor at 0x400080040 and
                 * publishes its AVIO layer 6 at a different DDR address. */
                descriptor_offset = 0x80040;
                s->fb.lcd_plane = 0x415cf0760ULL;
                unpacked_size = ldl_le_p(header);
                size = ldl_le_p(header + 4);
                stock_hash =
                    "fbd818a9e883418ccf8c3a5c0dee53cf4f72eeab14511ec8c1f989a710a19ade";
                offset = S5M2_PAYLOAD_OFFSET;
            } else if (ldl_le_p(header) == S5M2_PAYLOAD_UNPACKED_SIZE &&
                       ldl_le_p(header + 4) > 0 &&
                       ldl_le_p(header + 4) <= S5M2_PAYLOAD_MAX_SIZE) {
                /* 研究用途：允许改动过的块自带新长度（原厂长度写死在常量里，
                 * 任何改动都会让 LZ4 体积变化，必须按包头长度读）。 */
                unpacked_size = ldl_le_p(header);
                size = ldl_le_p(header + 4);
                offset = S5M2_PAYLOAD_OFFSET;
            }
        }
    }
    if (S5M2_RAM_BASE + machine->ram_size < S5M2_PAYLOAD_DEST + unpacked_size) {
        fclose(input);
        error_report("s5m2: RAM is too small for the RTOS payload; use -m 512M");
        exit(1);
    }
    use_guest_ram = S5M2_PAYLOAD_SOURCE >= S5M2_RAM_BASE &&
                    S5M2_RAM_BASE + machine->ram_size >=
                    S5M2_PAYLOAD_SOURCE + size;
    if (use_guest_ram) {
        /* Stage directly into writable guest DDR so post-boot reuse of
         * 0x4_2d0e_0000 (e.g. RTOS factory .upd SDHCI ADMA staging buffer)
         * sees DMA writes instead of a read-only priority-1 ROM overlay. */
        uint8_t *ram = memory_region_get_ram_ptr(machine->ram);
        payload = ram + (S5M2_PAYLOAD_SOURCE - S5M2_RAM_BASE);
    } else {
        memory_region_init_rom(&s->rtos_payload, NULL, "s5m2.rtos-payload",
                               size, &error_fatal);
        payload = memory_region_get_ram_ptr(&s->rtos_payload);
    }
    if (fseek(input, offset, SEEK_SET) != 0 ||
        fread(payload, 1, size, input) != size) {
        fclose(input);
        error_report("s5m2: could not read the RTOS LZ4 block in '%s'", path);
        exit(1);
    }
    fclose(input);

    checksum = g_compute_checksum_for_data(G_CHECKSUM_SHA256, payload, size);
    /* 研究用途：允许把改过的块按原来的容器（V3.6 0x22694f0 / V3.7 0x225c580）
     * 装回去，仍走原来的 descriptor 与 LCD 平面判定。默认关闭。 */
    if (!raw_block && !g_str_equal(checksum, stock_hash) &&
        !getenv("S5M2_ALLOW_CUSTOM_BLOCK")) {
        error_report("s5m2: '%s' does not contain a recognized stock compress_pr block",
                     path);
        exit(1);
    }

    if (!use_guest_ram) {
        memory_region_add_subregion_overlap(get_system_memory(), S5M2_PAYLOAD_SOURCE,
                                            &s->rtos_payload, 1);
    }
    s5m2_write_rtos_descriptor(s, descriptor_offset, unpacked_size, size);
    info_report("s5m2: staged RTOS LZ4 payload from %s", path);
    if (raw_block) {
        info_report("s5m2: custom RTOS block SHA-256 %s", checksum);
    }
}

/* 0xD150000：CPU 间共享内存 + doorbell 区。
 * RTOS 主核向 0xD154024 写 bit0 后 b . 死等；
 * 从核自旋等 [0x1_17D26A98] == 0，而它被置成了 2。
 * 最小桥接：doorbell 被写 1 时把等待标志清零。 */
#define S5M2_DOORBELL_OFF    0x4024ULL      /* 0xD154024 */
#define S5M2_PLATFORM_MAILBOX 0x2200       /* 0xD152200 */
#define S5M2_PLATFORM_REBOOT 0x00000100U
#define S5M2_USIO_CLOCK_OFF  0x4170ULL      /* 0xD154170 */
#define S5M2_USIO_CLOCK_100MHZ 3U
#define S5M2_RTOS_WAITFLAG   0x117D26A98ULL

static uint8_t s5m2_doorbell_ram[0x10000];

static bool s5m2_platform_reboot(S5M2MachineState *s)
{
    const uint8_t *message = s5m2_doorbell_ram + S5M2_PLATFORM_MAILBOX;
    const char *record = getenv("S5M2_NAND_REBOOT_OUT");
    g_autoptr(GError) error = NULL;
    g_autofree char *rtc = NULL;

    /* The updater parks the stabilizer, then supplies a 16-byte power-cycle
     * request and stops executing on the calling core. */
    if (!record || !s->nand_writeback || !s->bis.standby ||
        ldl_le_p(message) != S5M2_PLATFORM_REBOOT || ldl_le_p(message + 4) ||
        ldq_le_p(message + 8)) {
        return false;
    }
    if (qemu_msync(s->nand_raw, S5M2_NAND_RAW_SIZE, s->nand_fd) < 0) {
        error_report("s5m2: cannot flush NAND for power cycle: %s",
                     strerror(errno));
        return true;
    }
    if (s->micon_rtc.valid) {
        rtc = g_strdup_printf("%" PRId64 "\n", s->micon_rtc.offset);
    }
    if (!g_file_set_contents(record, rtc ? rtc : "", -1, &error)) {
        error_report("s5m2: cannot record the guest power cycle: %s",
                     error->message);
        return true;
    }
    info_report("s5m2: guest requested a power cycle after NAND update");
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    return true;
}

static uint64_t s5m2_lens_gpio_read(void *opaque, hwaddr offset, unsigned size)
{
    /* An open lens mount leaves the active-low release switch deasserted. */
    return S5M2_LENS_RELEASE_N;
}

static void s5m2_lens_gpio_write(void *opaque, hwaddr offset, uint64_t value,
                                 unsigned size)
{
    /* This input is independent of the guest's GPIO writes. */
}

static const MemoryRegionOps s5m2_lens_gpio_ops = {
    .read = s5m2_lens_gpio_read,
    .write = s5m2_lens_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t s5m2_doorbell_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2MachineState *ms = opaque;
    S5M2SsgCounter *counter = &ms->ssg_counter;
    uint64_t v = 0;

    if (counter->irq && size == 4) {
        switch (off) {
        case S5M2_SSG_COUNTER_ENABLE:
            return counter->enable;
        case S5M2_SSG_COUNTER_STATUS:
            return counter->status;
        case S5M2_SSG_COUNTER_LIMIT:
            return counter->limit;
        case S5M2_SSG_COUNTER_TRIGGER:
            return counter->running ? 3 : 0;
        case S5M2_SSG_COUNTER_CLEAR:
            return 0;
        }
    }
    memcpy(&v, s5m2_doorbell_ram + off, size);
    if (ms->camera_key_inputs) {
        switch (off) {
        case 0x1018:
            v |= BIT(11);
            break;
        case 0x101c:
            /*
             * Cold reset leaves 0x0D15101C unconfigured until Loader1 table
             * 0x0820D410 sets internal pull-ups on bits [0,3] and outputs on
             * bits [1,2]. Playback (GPIO 103) is active low on bit 7.
             */
            v |= BIT(0) | BIT(3) | BIT(7);
            /* Playback is active low on GPIO 103. */
            if (ms->micon_uart &&
                ((ms->micon_uart->keys_down | ms->micon_uart->keys_pending) &
                 S5M2_KEY_PLAYBACK)) {
                v &= ~BIT(7);
            }
            break;
        case 0x102c:
            /* Select the startup path that polls the Micon for key changes. */
            v |= BIT(12);
            break;
        case 0x1030:
            /*
             * Cold reset leaves bit 5 low (it is an output driven high later by
             * Loader1 table 0x0820D410 at 0x0820D938). Bits 0 and 4 are Slot 1
             * (GPIO 176) and Slot 2 (GPIO 180) active-low card detect inputs.
             */
            v |= BIT(0) | BIT(1) | BIT(2) | BIT(4);
            if (ms->micon_uart) {
                uint16_t keys = ms->micon_uart->keys_down |
                                ms->micon_uart->keys_pending;

                /* The second stage closes both active-low shutter contacts. */
                if (keys & (S5M2_KEY_HALF | S5M2_KEY_FULL)) {
                    v &= ~BIT(2);       /* GPIO 178, half press */
                }
                if (keys & S5M2_KEY_FULL) {
                    v &= ~BIT(1);       /* GPIO 177, full press */
                }
            }
            break;
        case 0x1034:
            /* Power switch input, independent of the guest GPIO latch. */
            v &= ~BIT(5);
            break;
        case 0x1038:
            v |= BIT(5);
            break;
        }
    }
    if (off == 0x1030 && (ms->sd_bus[0] || ms->sd_bus[1])) {
        /* Slot 1 CD is GPIO 176, slot 2 CD is GPIO 180, both active low. */
        for (unsigned i = 0; i < ARRAY_SIZE(ms->sd_bus); i++) {
            bool inserted = ms->sd_bus[i] && sdbus_get_inserted(ms->sd_bus[i]);

            v = deposit64(v, i ? 4 : 0, 1, !inserted);
        }
    }
    if (off >= S5M2_SSG_DELAY_TRIGGER &&
        off < S5M2_SSG_DELAY_TRIGGER +
              S5M2_SSG_DELAY_CHANNELS * S5M2_SSG_DELAY_STRIDE &&
        (off - S5M2_SSG_DELAY_TRIGGER) % S5M2_SSG_DELAY_STRIDE == 0) {
        return s5m2_ssg_trigger_state(v);
    }
    return s5m2_shutter_gpio_read(&ms->shutter, off, v, size);
}

static void s5m2_doorbell_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    S5M2MachineState *ms = opaque;

    if (ms->ssg_counter.irq && size == 4 &&
        s5m2_ssg_counter_write(&ms->ssg_counter, off, val)) {
        return;
    }
    s5m2_shutter_gpio_write(&ms->shutter, off, val, size);
    if (off >= 0x1000 && off < 0x1500 && size == 4) {
        /*
         * Milbeaut M20V pinctrl banks (PDR/DDR/EPCR/PUDER/PUDCR) strobe the
         * lower 16 bits using the upper 16 bits as a per-bit write mask.
         */
        uint32_t cur = ldl_le_p(s5m2_doorbell_ram + off);
        uint16_t mask = val >> 16;
        uint32_t next = (cur & ~(uint32_t)mask) | ((uint32_t)(val & 0xffff) & mask);
        stl_le_p(s5m2_doorbell_ram + off, next & 0xffff);
    } else {
        memcpy(s5m2_doorbell_ram + off, &val, size);
    }
    if (size == 4) {
        switch (off) {
        case 0x01ac:
            ms->sd_ctrl_pinmux = val;
            ms->sd_ctrl_dirty_mask |= BIT(0) | BIT(1);
            break;
        case 0x2000:
            ms->sd_ctrl_clksel1 = val;
            ms->sd_ctrl_dirty_mask |= BIT(0) | BIT(1);
            break;
        case 0x20a0:
            ms->sd_ctrl_clkstop1 = val;
            ms->sd_ctrl_dirty_mask |= BIT(0) | BIT(1);
            break;
        default:
            break;
        }
    }

    if (off == S5M2_DOORBELL_OFF && (val & 1) && ms && !ms->loader1_board) {
        if (s5m2_platform_reboot(ms)) {
            return;
        }
        /* 第 164 轮：真实 DTB 里 ipcu 通道用的中断是 SPI 25/26
         *   snrtos0@6 interrupts = <0 0x19 4>  -> SPI 25
         *   snrtos0@7 interrupts = <0 0x1a 4>  -> SPI 26
         * 之前乱猜 100/201/64/65，Linux 侧根本不会有反应。 */
        /* 每一次门铃写入都要触发中断 —— 之前用数组只触发 6 次就停了，
         * 而 RTOS 实测会写 15 次以上，后面的全被吞掉。 */
        static int spi_used = -1;
        int n = 26;                         /* snrtos0@7 的 IRQ（direction=send） */
        if (getenv("S5M2_IPCU_SPI")) {
            n = atoi(getenv("S5M2_IPCU_SPI"));
        }
        if (getenv("S5M2_IPCU_SPI_CYCLE")) {
            static const int cyc[] = { 25, 26 };
            n = cyc[(spi_used + 1) % 2];
            spi_used++;
        }
        /* QEMU's GIC adds 32 to the SPI input index to get the INTID. */
        qemu_irq_pulse(qdev_get_gpio_in(DEVICE(&ms->gic), n));
        if (!getenv("S5M2_IPCU_SPI_QUIET")) {
            info_report("s5m2: doorbell -> 触发 SPI %d", n);
        }
    }

    if (off == S5M2_DOORBELL_OFF && (val & 1) && ms && !ms->loader1_board && ms->parent_obj.ram) {
        char *r = (char *)memory_region_get_ram_ptr(ms->parent_obj.ram);
        if (S5M2_RTOS_WAITFLAG >= S5M2_RAM_BASE &&
            S5M2_RTOS_WAITFLAG < S5M2_RAM_BASE + S5M2_RAM_SIZE) {
            *(uint32_t *)(r + (S5M2_RTOS_WAITFLAG - S5M2_RAM_BASE)) = 0;
            info_report("s5m2: doorbell 置位 -> 清除等待标志 0x%" HWADDR_PRIx,
                        (hwaddr)S5M2_RTOS_WAITFLAG);
        }
    }
}

static void s5m2_doorbell_reset(void *opaque)
{
    S5M2MachineState *ms = opaque;

    memset(s5m2_doorbell_ram + 0x1000, 0, 0x500);
    ms->sd_ctrl_dirty_mask = 0;
    ms->sd_ctrl_clkstop1 = 0;
    ms->sd_ctrl_clksel1 = 0;
    ms->sd_ctrl_pinmux = 0;
}

static const MemoryRegionOps s5m2_doorbell_ops = {
    .read = s5m2_doorbell_read,
    .write = s5m2_doorbell_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

#define TYPE_S5M2_MACHINE MACHINE_TYPE_NAME("s5m2")
OBJECT_DECLARE_SIMPLE_TYPE(S5M2MachineState, S5M2_MACHINE)

static void s5m2_fake_irq_cb(void *opaque)
{
    S5M2MachineState *s = opaque;
    static int cnt;
    if (!s->fake_irq_gpio) return;
    qemu_set_irq(s->fake_irq_gpio, 1);
    qemu_set_irq(s->fake_irq_gpio, 0);
    if (++cnt < 40) {
        timer_mod(&s->fake_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)
                                  + (int64_t)500000000LL);
    }
}

/* 第 157 轮：RTOS 自己从不使能任何中断（GICR1_ISENABLER0 = 0），
 * 但它在写门铃后要等中断。真实设备上这些中断由引导程序预先配好。
 * 这里用 MMIO 直接替它配：组1、优先级 0xA0、路由到 CPU1、使能。 */
static void s5m2_mmio_write(hwaddr addr, const void *buf, unsigned len)
{
    MemTxAttrs attrs;
    memset(&attrs, 0, sizeof attrs);
    address_space_rw(&address_space_memory, addr, attrs,
                      (uint8_t *)buf, len, true);
}

static void s5m2_gic_setup_cb(void *opaque)
{
    S5M2MachineState *s = opaque;
    int irq = s->gic_irq;
    uint8_t grp = 0xFF;      /* Group1NS */
    uint8_t pri = 0xA0;
    uint64_t route = 1;      /* Aff0 = 1 -> CPU1 */
    uint32_t en = 1u << (irq % 32);

    s5m2_mmio_write(0xD000080 + irq, &grp, 1);            /* IGROUPR */
    s5m2_mmio_write(0xD00400 + irq, &pri, 1);             /* IPRIORITYR */
    s5m2_mmio_write(0xD006000 + (hwaddr)irq * 8, &route, 8); /* IROUTER */
    s5m2_mmio_write(0xD000100 + (hwaddr)(irq / 32) * 4, &en, 4); /* ISENABLER */
    info_report("s5m2: 为 IRQ %d 配置 GIC（组1 / 优先级 0xA0 / 路由 CPU1 / 已使能）",
                irq);
}

static void s5m2_create_gic(S5M2MachineState *s, MemoryRegion *sysmem)
{
    MachineState *machine = MACHINE(s);
    DeviceState *gicdev;
    SysBusDevice *gicsbd;
    QList *redist;
    int i;

    object_initialize_child(OBJECT(s), "gic", &s->gic, TYPE_ARM_GICV3);
    gicdev = DEVICE(&s->gic);
    gicsbd = SYS_BUS_DEVICE(&s->gic);
    qdev_prop_set_uint32(gicdev, "num-cpu", machine->smp.cpus);
    qdev_prop_set_uint32(gicdev, "num-irq", S5M2_NUM_IRQ);
    qdev_prop_set_uint32(gicdev, "revision", 3);
    qdev_prop_set_bit(gicdev, "has-security-extensions", s->loader1_board);
    qdev_prop_set_bit(gicdev, "ns-sgi1r-group1s", s->loader1_board);
    redist = qlist_new();
    qlist_append_int(redist, machine->smp.cpus);
    qdev_prop_set_array(gicdev, "redist-region-count", redist);
    object_property_set_link(OBJECT(&s->gic), "sysmem", OBJECT(sysmem),
                             &error_fatal);
    sysbus_realize(gicsbd, &error_fatal);
    sysbus_mmio_map(gicsbd, 0, S5M2_GICD_BASE);
    if (getenv("S5M2_BOOT_AFF3") && machine->smp.cpus == 4) {
        MemoryRegion *redist_mmio = sysbus_mmio_get_region(gicsbd, 1);

        /* The board orders redistributor frames by MPIDR affinity. QEMU's
         * frame offsets are ordered by CPU index, with the Linux CPU first. */
        for (int index = 0; index < ARRAY_SIZE(s->gic_redist); index++) {
            ARMCPU *cpu = ARM_CPU(qemu_get_cpu(index));
            unsigned affinity = cpu->mp_affinity & 3;
            GICv3CPUState *gic_cpu = cpu->env.gicv3state;
            MemoryRegion *alias = &s->gic_redist[index];

            gic_cpu->gicr_typer &= ~S5M2_GICR_TYPER_LAST;
            if (affinity == 3) {
                gic_cpu->gicr_typer |= S5M2_GICR_TYPER_LAST;
            }
            memory_region_init_alias(alias, OBJECT(s), "s5m2.gicr-frame",
                                     redist_mmio, index * GICV3_REDIST_SIZE,
                                     GICV3_REDIST_SIZE);
            memory_region_add_subregion(sysmem,
                                        S5M2_GICR_BASE + affinity * GICV3_REDIST_SIZE,
                                        alias);
        }
    } else {
        sysbus_mmio_map(gicsbd, 1, S5M2_GICR_BASE);
    }

    for (i = 0; i < machine->smp.cpus; i++) {
        CPUState *cs = qemu_get_cpu(i);
        DeviceState *cpudev = DEVICE(cs);
        /* GICv3 的 PPI GPIO 编号必须是 INTID：16 + PPI号。
         * arm_gicv3.c 里 irq -= (num_irq - GIC_INTERNAL) 之后 assert(irq >= GIC_NR_SGIS)，
         * 所以 PPI 必须以 16 为基。 */
        int intidbase = (S5M2_NUM_IRQ - S5M2_GIC_INTERNAL)
                        + i * S5M2_GIC_INTERNAL + GIC_NR_SGIS;
        /* Index by GTIMER_*: PHYS=0, VIRT=1, HYP=2, SEC=3 */
        static const int timer_irq[] = {
            [GTIMER_PHYS] = S5M2_PPI_PHYS,
            [GTIMER_VIRT] = S5M2_PPI_VIRT,
            [GTIMER_HYP]  = S5M2_PPI_HYP,
            [GTIMER_SEC]  = S5M2_PPI_SEC,
        };
        int irq;

        for (irq = 0; irq < ARRAY_SIZE(timer_irq); irq++) {
            qdev_connect_gpio_out(cpudev, irq,
                                  qdev_get_gpio_in(gicdev,
                                                   intidbase + timer_irq[irq]));
        }
        sysbus_connect_irq(gicsbd, i,
                           qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(gicsbd, i + machine->smp.cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        sysbus_connect_irq(gicsbd, i + 2 * machine->smp.cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VIRQ));
        sysbus_connect_irq(gicsbd, i + 3 * machine->smp.cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VFIQ));
    }
}

static void s5m2_create_uarts(S5M2MachineState *s)
{
    DeviceState *gicdev = DEVICE(&s->gic);
    int i;

    for (i = 0; i < S5M2_UART_COUNT; i++) {
        DeviceState *dev = qdev_new(TYPE_S5M2_USIO_UART);
        SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

        qdev_prop_set_uint32(dev, "index", i);
        /* serial1 -> /soc/usio_uart@e700070 -> index 7 */
        /* Linux 的 console 是 ttyUSI0 = e700010 = 索引 1（第一个注册的 UART），
         * 而 DTB 的 stdout-path 指向 e700070。两个都可能被写，所以全部允许输出
         * —— 只有内核实际写的那个端口会有数据，不会互相干扰。
         * 只有索引 1 接 stdin/stdout，其余不接 chardev。 */
        qdev_prop_set_bit(dev, "console", i != S5M2_MICON_UART);
        if (i == 1) {
            qdev_prop_set_chr(dev, "chardev", serial_hd(0));
        }
        sysbus_realize_and_unref(sbd, &error_fatal);
        if (i == S5M2_MICON_UART) {
            s->micon_uart = S5M2_USIO_UART(dev);
            s->micon_uart->rtc = &s->micon_rtc;
            /* V3.7 converts this wire reading to floor(raw * 271 / 1000). */
            s->micon_uart->body_battery_adc =
                DIV_ROUND_UP(s->adc.battery_sample * 1000U, 271U);
        }
        sysbus_mmio_map(sbd, 0, S5M2_UART_BASE + i * S5M2_UART_STRIDE);
        sysbus_connect_irq(sbd, 0,
                           qdev_get_gpio_in(gicdev, S5M2_UART_IRQ_RX + i));
        sysbus_connect_irq(sbd, 1,
                           qdev_get_gpio_in(gicdev, S5M2_UART_IRQ_TX + i));
    }
}

/*
 * 引导握手寄存器。
 *
 * RTOS 在 0x40F926104 轮询 [0x0840FFF0]，等它等于 0xBEEFCAFE 才 blr 到主函数
 * 0x1_0F938020。真实硬件上这个值由另一个处理器写入；这里建模成一个只读寄存器，
 * 让它能读到约定值并继续启动。
 */
#define S5M2_HS_ADDR   0x0840FFF0ULL
#define S5M2_HS_VALUE  0xBEEFCAFEULL

static uint64_t s5m2_hs_read(void *opaque, hwaddr offset, unsigned size)
{
    return S5M2_HS_VALUE;
}

static void s5m2_hs_write(void *opaque, hwaddr offset, uint64_t val, unsigned size)
{
    /* 只读；写忽略 */
}

static const MemoryRegionOps s5m2_hs_ops = {
    .read = s5m2_hs_read,
    .write = s5m2_hs_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
};

/*
 * 打开固件自带的 trace（S5M2_FW_TRACE=1）。
 *
 * RTOS 里的 0x10F94ED80 会去 [0x10FAB21C0] 取 trace 控制块，看 flags 的
 * 低 4 位；为 0 时所有 dbg_printf 直接返回。置 1 之后驱动/中间件的日志
 * 会写进 RAM 环形缓冲（实测 0x116BB2A90 附近），可以用 pmemsave 读出来。
 * 控制块在 BSS 里，RTOS 启动清零会把标志抹掉，所以定时重复置位。
 */
/*
 * 注入 RTOS 侧的中断（S5M2_RTOS_IRQ=spi[,spi...]，S5M2_RTOS_IRQ_HZ=n）。
 * 用来试探「App 在等某个外设中断」的假设：只发脉冲，不改变其它模型。
 */
/*
 * S5M2_RAMMAP=1：一段时间后扫一遍机器 RAM，打印哪些 1 MiB 页被写过。
 * 用于确认 RTOS 世界实际用到的高地址范围（应用可能把缓冲放在
 * 512 MB 窗口之外，那些写会静默丢失）。
 */
static void s5m2_rammap_cb(void *opaque)
{
    S5M2MachineState *s = opaque;
    MemoryRegion *ram = MACHINE(s)->ram;
    uint8_t *base = memory_region_get_ram_ptr(ram);
    uint64_t size = memory_region_size(ram);
    uint64_t pages = 0, used = 0;

    for (uint64_t off = 0; off + 0x100000 <= size; off += 0x100000) {
        const uint8_t *p = base + off;
        bool nonzero = false;

        pages++;
        for (unsigned i = 0; i < 0x1000 && !nonzero; i += 4096) {
            if (memcmp(p + i, (uint8_t[4096]){ 0 }, 64) != 0) {
                nonzero = true;
            }
        }
        if (nonzero) {
            used++;
            info_report("s5m2: RAMMAP nonzero page 0x%" PRIx64,
                        S5M2_RAM_BASE + off);
        }
    }
    info_report("s5m2: RAMMAP %" PRIu64 "/%" PRIu64 " 页非零", used, pages);
}

static void s5m2_irq_inject_cb(void *opaque)
{
    S5M2MachineState *s = opaque;
    int i;

    for (i = 0; i < S5M2_IRQ_INJECT_MAX; i++) {
        if (!s->inject_spi[i]) {
            break;
        }
        qemu_irq_pulse(qdev_get_gpio_in(DEVICE(&s->gic), s->inject_spi[i]));
    }
    if (s->inject_rounds++ < 100000) {
        timer_mod(&s->inject_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + s->inject_period_ns);
    }
}

static void s5m2_fw_trace_cb(void *opaque)
{
    S5M2MachineState *s = opaque;
    /* Loader1 installs the stock VA-to-DDR mapping in the RTOS page tables. */
    hwaddr offset = s->loader1_board ? S5M2_RTOS_VA_OFFSET : 0;
    uint64_t ctl = 0;
    uint16_t flags = cpu_to_le16(s->fw_trace_flags);

    address_space_read(&address_space_memory, S5M2_TRACE_CTL_PTR + offset,
                       MEMTXATTRS_UNSPECIFIED, &ctl, sizeof(ctl));
    if (ctl >= S5M2_RTOS_HIRAM &&
        ctl < S5M2_RTOS_HIRAM + S5M2_RTOS_HIRAM_SIZE) {
        address_space_write(&address_space_memory, ctl + offset, MEMTXATTRS_UNSPECIFIED,
                            &flags, sizeof(flags));
    }
    address_space_read(&address_space_memory, S5M2_TRACE_CONSOLE_PTR + offset,
                       MEMTXATTRS_UNSPECIFIED, &ctl, sizeof(ctl));
    if (ctl >= S5M2_RTOS_HIRAM &&
        ctl < S5M2_RTOS_HIRAM + S5M2_RTOS_HIRAM_SIZE) {
        uint8_t one = 1;

        address_space_write(&address_space_memory, ctl + offset, MEMTXATTRS_UNSPECIFIED,
                            &one, sizeof(one));
    }
    if (++s->fw_trace_rounds < 600) {
        timer_mod(&s->fw_trace_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 100 * 1000000LL);
    }
}

/* Small-RAM diagnostics can request individual high DRAM windows. Only back
 * the part above the main RAM block, so CPUs and DMA always see one copy. */
static void s5m2_add_ram_tail(MachineState *machine, MemoryRegion *region,
                              const char *name, hwaddr base, hwaddr size)
{
    hwaddr first = MAX(base, S5M2_RAM_BASE + machine->ram_size);

    if (first < base + size) {
        memory_region_init_ram(region, NULL, name,
                               base + size - first, &error_fatal);
        memory_region_add_subregion(get_system_memory(), first, region);
    }
}

/* Apply the same virtual board compatibility adjustments to either source. */
static void s5m2_rtos_boot_fixups(MachineState *machine)
{
    uint8_t *ram = memory_region_get_ram_ptr(machine->ram);
    uint8_t *base = ram + (S5M2_RTOS_BASE - S5M2_RAM_BASE);

    if (getenv("S5M2_RTOS_NOPSTART")) {
        stl_le_p(base + 0x10, 0xD503201F);
        info_report("s5m2: RTOS 0x40F926010 -> nop");
    }
    if (getenv("S5M2_RTOS_L2FIX")) {
        uint8_t *alias = NULL;

        if (getenv("S5M2_RTOS_HIRAM")) {
            alias = (uint8_t *)memory_region_get_ram_ptr(&s5m2_hiram)
                    + (S5M2_RTOS_VAHI - S5M2_RTOS_HIRAM);
        }
        if (getenv("S5M2_RTOS_NOSHALT")) {
            stl_le_p(base + 0x11fd0, 0xD503201F);
            if (alias) {
                stl_le_p(alias + 0x11fd0, 0xD503201F);
            }
        }

        /* Clear UXN without changing the descriptor type. */
        stl_le_p(base + 0x32c, 0xF2E00004);
        stl_le_p(base + 0x364, 0xF2E00004);
        if (alias) {
            stl_le_p(alias + 0x32c, 0xF2E00004);
            stl_le_p(alias + 0x364, 0xF2E00004);
        }
        info_report("s5m2: RTOS L2 descriptor UXN cleared");
    }
}

static void s5m2_sd_start_linux(CPUState *cpu, run_on_cpu_data data)
{
    S5M2MachineState *s = data.host_ptr;

    /* The SD stage parked on this CPU. Restore the regular Linux boot ABI
     * within the CPU's own execution context. */
    cpu_reset(cpu);
    arm_emulate_firmware_reset(cpu, 2);
    cpu_set_pc(cpu, s->boot.loader_start);
    arm_rebuild_hflags(&ARM_CPU(cpu)->env);
    ARM_CPU(cpu)->power_state = PSCI_ON;
    cpu->halted = 0;
    timer_mod(s->sd_rtos_start,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->rtos_delay_ms);
    info_report("s5m2: SD loaded both RTOS components; starting Linux and scheduling RTOS cores");
}

static bool s5m2_sd_digest_matches(const uint8_t *bytes, size_t size,
                                  const uint8_t *expected)
{
    GChecksum *checksum = g_checksum_new(G_CHECKSUM_SHA256);
    uint8_t digest[32];
    size_t digest_size = sizeof(digest);
    bool matches;

    g_checksum_update(checksum, bytes, size);
    g_checksum_get_digest(checksum, digest, &digest_size);
    matches = !memcmp(digest, expected, sizeof(digest));
    g_checksum_free(checksum);
    return matches;
}

/* The guest has already read the entire R.BIN through the emulated SD slot.
 * Inflate its runtime-media image into the existing NAND device's backing. */
static size_t s5m2_open_sd_bundle(S5M2MachineState *s, const uint8_t *bundle,
                                 const uint8_t *base, const uint8_t *app)
{
    uint32_t total = ldl_le_p(bundle + 8);
    uint32_t base_size = ldl_le_p(bundle + 12);
    uint32_t app_size = ldl_le_p(bundle + 16);
    uint32_t nand_size = ldl_le_p(bundle + 20);
    const uint8_t *packed_nand;
    g_autofree uint8_t *nand = NULL;
    uLongf size = S5M2_NAND_RAW_SIZE;
    uLong input_size = nand_size;

    if (memcmp(bundle, "S5RTOS01", 8) || total > S5M2_SD_BUNDLE_LIMIT ||
        base_size != S5M2_RTOS_V37_SIZE || !app_size ||
        app_size > S5M2_PAYLOAD_MAX_SIZE || !nand_size ||
        S5M2_SD_BUNDLE_HEADER + (uint64_t)base_size + app_size + nand_size != total) {
        error_report("s5m2: invalid full SD RTOS bundle header");
        return 0;
    }
    if (!s5m2_sd_digest_matches(base, base_size, bundle + 24) ||
        !s5m2_sd_digest_matches(app, app_size, bundle + 56)) {
        error_report("s5m2: full SD RTOS bundle code digest mismatch");
        return 0;
    }

    packed_nand = bundle + S5M2_SD_BUNDLE_HEADER + base_size + app_size;
    nand = g_malloc(size);
    if (uncompress2(nand, &size, packed_nand, &input_size) != Z_OK ||
        size != S5M2_NAND_RAW_SIZE || input_size != nand_size ||
        !s5m2_sd_digest_matches(nand, size, bundle + 88)) {
        error_report("s5m2: full SD RTOS bundle runtime image mismatch");
        return 0;
    }
    s->nand_raw = g_steal_pointer(&nand);
    s->nand_from_sd = true;
    s->nand_close.notify = s5m2_close_nand;
    qemu_add_exit_notifier(&s->nand_close);
    info_report("s5m2: full SD RTOS bundle verified (%u bytes); loaded %lu bytes of runtime NAND from SD",
                total, (unsigned long)size);
    return app_size;
}

static void s5m2_sd_boot_poll(void *opaque)
{
    S5M2MachineState *s = opaque;
    MachineState *machine = MACHINE(s);
    uint8_t *mailbox = memory_region_get_ram_ptr(&s5m2_lodram1);
    uint8_t *ram = memory_region_get_ram_ptr(machine->ram);
    uint8_t *base = ram + (S5M2_RTOS_BASE - S5M2_RAM_BASE);
    uint8_t *app = ram + (S5M2_PAYLOAD_SOURCE - S5M2_RAM_BASE);
    g_autofree char *base_hash = NULL;
    g_autofree char *app_hash = NULL;
    size_t app_size = S5M2_PAYLOAD_SIZE;

    if (ldq_le_p(mailbox + S5M2_RTOS_MAILBOX - S5M2_RTOS_LODRAM1) !=
        S5M2_RTOS_BASE) {
        timer_mod(&s->sd_boot_poll, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 25);
        return;
    }

    if (getenv("S5M2_RTOS_SD_BUNDLE")) {
        const uint8_t *bundle = ram + (S5M2_SD_BUNDLE_ADDR - S5M2_RAM_BASE);

        app_size = s5m2_open_sd_bundle(s, bundle, base, app);
        if (!app_size) {
            return;
        }
    }

    base_hash = g_compute_checksum_for_data(G_CHECKSUM_SHA256,
                                            base, S5M2_RTOS_V37_SIZE);
    app_hash = g_compute_checksum_for_data(G_CHECKSUM_SHA256, app, app_size);
    if (!s->nand_from_sd &&
        (strcmp(base_hash, "af6889c46fa6000748c09919c64e022d54fb1adf5f8ff33d40a722c500378601") ||
         strcmp(app_hash, s5m2_v37_app_sha256))) {
        error_report("s5m2: SD RTOS handoff rejected (base %s, LZ4 %s)",
                     base_hash, app_hash);
        return;
    }
    info_report("s5m2: SD base RTOS SHA-256 %s", base_hash);
    info_report("s5m2: SD application LZ4 SHA-256 %s", app_hash);

    /* The guest filled normal DRAM. Keep the same firmware-visible descriptor
     * and early alias as the existing host-staged camera boot. */
    memcpy((uint8_t *)memory_region_get_ram_ptr(&s5m2_hiram)
               + (S5M2_RTOS_VAHI - S5M2_RTOS_HIRAM),
           base, S5M2_RTOS_V37_SIZE);
    s5m2_rtos_boot_fixups(machine);
    s5m2_write_rtos_descriptor(s, S5M2_PAYLOAD_DESCRIPTOR,
                              S5M2_PAYLOAD_UNPACKED_SIZE, app_size);
    async_run_on_cpu(qemu_get_cpu(0), s5m2_sd_start_linux, RUN_ON_CPU_HOST_PTR(s));
}

static void s5m2_map_bootrom(S5M2MachineState *s, const char *path)
{
    MemoryRegion *sysmem = get_system_memory();
    g_autofree uint8_t *image = g_malloc(S5M2_BOOTROM_SIZE + 1);
    FILE *input = fopen(path, "rb");
    size_t size;

    if (!input) {
        error_report("s5m2: cannot open S5M2_BOOTROM '%s': %s",
                     path, strerror(errno));
        exit(EXIT_FAILURE);
    }

    /* Read one extra byte to detect oversized dumps without buffering them. */
    size = fread(image, 1, S5M2_BOOTROM_SIZE + 1, input);
    if (ferror(input)) {
        error_report("s5m2: cannot read S5M2_BOOTROM '%s': %s",
                     path, strerror(errno));
        fclose(input);
        exit(EXIT_FAILURE);
    }
    fclose(input);
    if (!size || size > S5M2_BOOTROM_SIZE) {
        error_report("s5m2: S5M2_BOOTROM '%s' must contain 1 to 262144 bytes",
                     path);
        exit(EXIT_FAILURE);
    }

    memory_region_init_rom(&s->bootrom, NULL, "s5m2.bootrom",
                           S5M2_BOOTROM_SIZE, &error_fatal);
    memcpy(memory_region_get_ram_ptr(&s->bootrom), image, size);
    memory_region_init_alias(&s->bootrom_alias, OBJECT(s), "s5m2.bootrom-alias",
                             &s->bootrom, 0, S5M2_BOOTROM_SIZE);
    memory_region_add_subregion_overlap(sysmem, 0, &s->bootrom, 2);
    memory_region_add_subregion_overlap(sysmem, S5M2_BOOTROM_MIRROR,
                                        &s->bootrom_alias, 2);
    info_report("s5m2: mapped Mask Boot ROM (%zu bytes) at 0x0 and 0x08000000",
                size);
}

static void s5m2_init(MachineState *machine)
{
    S5M2MachineState *s = S5M2_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    const char *bootrom = getenv("S5M2_BOOTROM");
    const char *rtos = getenv("S5M2_RTOS");
    bool sd_boot = getenv("S5M2_RTOS_SD_BOOT") != NULL;
    bool sd_bundle = getenv("S5M2_RTOS_SD_BUNDLE") != NULL;
    bool loader1_board = getenv("S5M2_LOADER1_BOARD") != NULL;
    bool rtos_board = sd_boot || rtos || loader1_board;
    const char *rtos_payload = getenv("S5M2_RTOS_PAYLOAD");
    const char *rtos_lz4 = getenv("S5M2_RTOS_LZ4");
    const char *fw_trace = getenv("S5M2_FW_TRACE");
    const char *battery_adc = getenv("S5M2_BATTERY_ADC");
    const char *rtc_offset = getenv("S5M2_RTC_OFFSET");
    unsigned int sample = 840;

    s->loader1_board = loader1_board;
    s->fb.lcd_plane = S5M2_RTOS_LCD_PLANE;
    if (battery_adc && (qemu_strtoui(battery_adc, NULL, 0, &sample) ||
                        sample > 0x3ff)) {
        error_report("s5m2: S5M2_BATTERY_ADC must be an integer from 0 to 1023");
        exit(EXIT_FAILURE);
    }
    s->adc.battery_sample = sample;
    info_report("s5m2: body battery sample = %u (SoC ADC2 and Micon ADC3)", sample);
    if (rtc_offset && getenv("S5M2_MICON")) {
        if (qemu_strtoi64(rtc_offset, NULL, 10, &s->micon_rtc.offset)) {
            error_report("s5m2: S5M2_RTC_OFFSET must be an integer in seconds");
            exit(EXIT_FAILURE);
        }
        s->micon_rtc.valid = true;
    }

    if (rtos_payload && rtos_lz4) {
        error_report("s5m2: select one RTOS payload source");
        exit(1);
    }
    if (rtos_lz4) {
        rtos_payload = rtos_lz4;
    }
    bool has_payload = rtos_payload || sd_boot;
    int n;

    if (sd_bundle && (!sd_boot || getenv("S5M2_NAND_RAW") ||
                      getenv("S5M2_NAND_WRITEBACK") ||
                      S5M2_RAM_BASE + machine->ram_size <
                          S5M2_PAYLOAD_SOURCE + S5M2_PAYLOAD_MAX_SIZE)) {
        error_report("s5m2: full SD RTOS bundle requires the SD boot layout without a host NAND image");
        exit(EXIT_FAILURE);
    }
    if (sd_boot && (rtos || rtos_payload || !machine->kernel_filename ||
                    machine->smp.cpus != 4 || !getenv("S5M2_BOOT_AFF3") ||
                    S5M2_RAM_BASE + machine->ram_size <
                        S5M2_PAYLOAD_SOURCE + S5M2_PAYLOAD_SIZE)) {
        error_report("s5m2: SD RTOS boot requires the four-core camera boot layout and no host RTOS images");
        exit(EXIT_FAILURE);
    }

    /* sc2006a maps 4 GiB of physical DRAM. The first 55 MiB house slram
     * and boot data. Linux's 160 MiB DT node covers just its own carveout. */
    if (machine->ram_size > 4 * GiB - S5M2_LOWRAM_SIZE) {
        error_report("s5m2: main RAM extends beyond physical DRAM (max 4041 MiB)");
        exit(1);
    }

    memory_region_add_subregion(sysmem, S5M2_RAM_BASE, machine->ram);

    /*
     * 实验：按固件双核共享内存描述符的布局补一块显存 RAM。
     * 描述符给出的视频缓冲是 0x4_C27E0000 + 180 MB，远超 -m 给出的
     * 512 MB 窗口（0x403700000..0x423700000），所以默认模型里那块地址
     * 是空的 —— 应用即使想画也无处可写。S5M2_VIDRAM=1 时补上。
     */
    if (getenv("S5M2_VIDRAM")) {
        static MemoryRegion vidram;

        s5m2_add_ram_tail(machine, &vidram, "s5m2.vidram",
                          S5M2_VIDRAM_BASE, S5M2_VIDRAM_SIZE);
        info_report("s5m2: 视频缓冲实验 RAM @0x%" HWADDR_PRIx " +0x%" HWADDR_PRIx,
                    (hwaddr)S5M2_VIDRAM_BASE, (hwaddr)S5M2_VIDRAM_SIZE);
    }

    if (bootrom) {
        s5m2_map_bootrom(s, bootrom);
    }

    if (rtos_board && (has_payload || getenv("S5M2_RTOS_HIRAM"))) {
        memory_region_init_ram(&s5m2_hiram, NULL, "s5m2.hiram",
                               S5M2_RTOS_HIRAM_SIZE, &error_fatal);
        memory_region_add_subregion(sysmem, S5M2_RTOS_HIRAM, &s5m2_hiram);
        if (has_payload || getenv("S5M2_RTOS_HIRAM_ALIAS")) {
            static MemoryRegion ram_alias;
            hwaddr alias_base = S5M2_RAM_BASE - S5M2_RTOS_VA_OFFSET;
            uint64_t alias_size = MIN(machine->ram_size, S5M2_RTOS_HIRAM +
                                     S5M2_RTOS_HIRAM_SIZE - alias_base);

            /* Keep pre-MMU writes visible through the RTOS's later mapping. */
            memory_region_init_alias(&ram_alias, OBJECT(machine),
                                     "s5m2.hiram-alias", machine->ram, 0,
                                     alias_size);
            memory_region_add_subregion_overlap(sysmem, alias_base,
                                                &ram_alias, 1);
        }
        info_report("s5m2: 高区 RAM @0x%" HWADDR_PRIx " +0x%" HWADDR_PRIx,
                    (hwaddr)S5M2_RTOS_HIRAM, (hwaddr)S5M2_RTOS_HIRAM_SIZE);
    }

    /*
     * 实验：绕过 NAND，直接把 postboot 模块预加载到它们的加载地址。
     * S5M2_POSTBOOT=1 打开。组件文件前 512 字节是加载头，其余是镜像本体；
     * 加载地址取自 v37-nand.py 里记录的 POSTBOOT_BASES。
     */
    if (getenv("S5M2_POSTBOOT")) {
        static const struct {
            const char *name;
            uint64_t va;
        } mods[] = {
            { "07_postboot1_r.bin", 0x11EDB6000ULL },
            { "08_postboot2_r.bin", 0x11F3F6000ULL },
            { "09_postboot3_r.bin", 0x11F416000ULL },
            { "10_postboot4_r.bin", 0x11FBF6000ULL },
            { "11_postboot5_r.bin", 0x11FC16000ULL },
        };
        const char *dir = getenv("S5M2_DEC_DIR");
        uint8_t *ram = memory_region_get_ram_ptr(machine->ram);

        if (!dir) {
            dir = "work/dec/all";
        }
        for (size_t i = 0; i < ARRAY_SIZE(mods); i++) {
            g_autofree char *path = g_strdup_printf("%s/%s", dir, mods[i].name);
            gsize len = 0;
            g_autofree char *blob = NULL;
            uint64_t pa = mods[i].va + S5M2_RTOS_VA_OFFSET;
            uint64_t off = pa - S5M2_RAM_BASE;

            if (!g_file_get_contents(path, &blob, &len, NULL)) {
                warn_report("s5m2: 预加载失败 %s（跳过）", path);
                continue;
            }
            if (len <= 0x200) {
                continue;
            }
            if (off + len - 0x200 > memory_region_size(machine->ram)) {
                warn_report("s5m2: %s 超出 RAM（跳过）", mods[i].name);
                continue;
            }
            memcpy(ram + off, blob + 0x200, len - 0x200);
            info_report("s5m2: 预加载 %s → 0x%" PRIx64 " (%zu 字节)",
                        mods[i].name, pa, (size_t)(len - 0x200));
        }
    }

    memory_region_init_io(&s->doorbell_mr, OBJECT(s), &s5m2_doorbell_ops, s,
                          "s5m2.doorbell", 0x10000);
    s->camera_key_inputs = getenv("S5M2_KEYS") != NULL;
    if (s->camera_key_inputs) {
        memory_region_init_io(&s->lens_gpio, OBJECT(s), &s5m2_lens_gpio_ops,
                              s, "s5m2.lens-release", sizeof(uint32_t));
        memory_region_add_subregion_overlap(sysmem, S5M2_LENS_GPIO_BASE,
                                            &s->lens_gpio, 1);
    }
    stl_le_p(s5m2_doorbell_ram + S5M2_USIO_CLOCK_OFF, S5M2_USIO_CLOCK_100MHZ);
    memory_region_add_subregion(sysmem, 0xD150000, &s->doorbell_mr);
    qemu_register_reset(s5m2_doorbell_reset, s);

    memory_region_init_ram(&s->lowram, NULL, "s5m2.lowram",
                           S5M2_LOWRAM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, S5M2_LOWRAM_BASE, &s->lowram);

    if (rtos_board) {
        static MemoryRegion rtos_counter;

        /* The firmware polls the 64-bit free-running counter in delay loops. */
        memory_region_init_io(&rtos_counter, OBJECT(machine),
                              &s5m2_rtos_counter_ops, NULL,
                              "s5m2.rtos-counter", 8);
        memory_region_add_subregion_overlap(sysmem, S5M2_RTOS_COUNTER,
                                            &rtos_counter, 1);
        s5m2_create_nand_geometry(s, sysmem);
        if (has_payload || loader1_board) {
            if (rtos_payload) {
                s5m2_stage_rtos_payload(s, rtos_payload, rtos_lz4 != NULL);
            }
            s5m2_create_bis(s, sysmem);
            s5m2_create_bis_spi(s, sysmem);
        }
        memory_region_init_ram(&s5m2_lodram1, NULL, "s5m2.lodram1",
                               S5M2_RTOS_LODRAM1_SZ, &error_fatal);
        memory_region_add_subregion(sysmem, S5M2_RTOS_LODRAM1, &s5m2_lodram1);
        /* 第 166 轮：DTB 里 snrtos0@N 的寄存器块在 0x0C851000（0x1000 字节），
         * 但被 lowram 覆盖成普通 RAM，谁访问都看不见。
         * 挖出来做成可观测区域 —— Linux 的 ipcu 驱动和 RTOS 都用它。 */
        {
            static MemoryRegion ipcu_mr;
            memory_region_init_io(&ipcu_mr, NULL, &s5m2_probe_ops, NULL,
                                  "s5m2.ipcu", 0x1000);
            memory_region_add_subregion_overlap(sysmem, 0x0C851000ULL,
                                                &ipcu_mr, 100);
            info_report("s5m2: IPCU 观测区 @0x0C851000 +0x1000（覆盖 lowram）");
        }
        memory_region_init_ram(&s5m2_lodram2, NULL, "s5m2.lodram2",
                               S5M2_RTOS_LODRAM2_SZ, &error_fatal);
        memory_region_add_subregion(sysmem, S5M2_RTOS_LODRAM2, &s5m2_lodram2);
        memory_region_init_ram(&s5m2_lodram3, NULL, "s5m2.lodram3",
                               S5M2_RTOS_LODRAM3_SZ, &error_fatal);
        memory_region_add_subregion(sysmem, S5M2_RTOS_LODRAM3, &s5m2_lodram3);
        s->progress_trace = g_strcmp0(getenv("S5M2_PROGRESS_TRACE"), "1") == 0;
        if (has_payload || s->progress_trace) {
            memory_region_init_io(&s->update_status, OBJECT(s), &s5m2_update_ops,
                                  s, "s5m2.apu-status", 4);
            memory_region_add_subregion_overlap(&s5m2_lodram3,
                S5M2_UPDATE_STATUS - S5M2_RTOS_LODRAM3, &s->update_status, 1);
        }
        info_report("s5m2: 低区 DRAM 0x%" HWADDR_PRIx "+0x%" HWADDR_PRIx
                    "、0x%" HWADDR_PRIx "+0x%" HWADDR_PRIx,
                    (hwaddr)S5M2_RTOS_LODRAM1, (hwaddr)S5M2_RTOS_LODRAM1_SZ,
                    (hwaddr)S5M2_RTOS_LODRAM2, (hwaddr)S5M2_RTOS_LODRAM2_SZ);
    }

    if (getenv("S5M2_LOADER1_DDR")) {
        s5m2_loader1_dramc_init(&s->loader1_dramc, OBJECT(s), sysmem);
        s5m2_loader1_ddr_init(&s->loader1_ddr, OBJECT(s), sysmem);
    }
    if (getenv("S5M2_LOADER1_CONTROL")) {
        s5m2_loader1_cpu_init(&s->loader1_cpu, OBJECT(s), sysmem);
        s5m2_create_loader1_control(&s->loader1_control, OBJECT(s), sysmem);
        memory_region_init_io(&s->clksel9_mmio, OBJECT(s), &s5m2_clksel9_ops,
                              &s->clksel9, "s5m2.ccu-clksel9", 4);
        memory_region_add_subregion_overlap(sysmem, 0x0d152020,
                                            &s->clksel9_mmio, 100);
        qemu_register_reset(s5m2_clksel9_reset, &s->clksel9);
        s5m2_create_clock_update(&s->loader1_clock[0], OBJECT(s), sysmem,
                                 0x0D154030, BIT(0));
        s5m2_create_clock_update(&s->loader1_clock[1], OBJECT(s), sysmem,
                                 0x0DFFE030, BIT(0));
        s5m2_create_clock_update(&s->loader1_clock[2], OBJECT(s), sysmem,
                                 0x0D153080, 7);
    }

    /* slram 的两块区域：rfs1 @0x4_012A0000（4 MiB 分区），rfs2 @0x4_016A0000 */
    if (getenv("S5M2_LOAD_ROOTFS")) {
        s5m2_load_into(&s->lowram, 0x012A0000, "S5M2_ROOTFS1");
        s5m2_load_into(&s->lowram, 0x016A0000, "S5M2_ROOTFS2");
    }

    /* RTOS 的附加段（program 存储表里 7 个段中的 2..6）。
     * 段 0（内核）由 S5M2_RTOS 加载；段 1 是零长度标记。
     * 模块是自描述的：头部含加载地址和大小。 */
    if (getenv("S5M2_RTOS_SEGS")) {
        static const struct {
            const char *env;
            uint64_t off;
            const char *what;
        } segs[] = {
            { "S5M2_SEG2", 0x0180000, "seg2 @0x4_00180000" },
            { "S5M2_SEG3", 0x0200000, "seg3 @0x4_00200000" },
            { "S5M2_SEG4", 0x1290000, "seg4 @0x4_01290000" },
            { "S5M2_SEG5", 0x12A0000, "seg5 @0x4_012A0000" },
            { "S5M2_SEG6", 0x16A0000, "seg6 @0x4_016A0000" },
        };
        for (size_t i = 0; i < ARRAY_SIZE(segs); i++) {
            if (getenv(segs[i].env)) {
                s5m2_load_into(&s->lowram, segs[i].off, segs[i].env);
                info_report("s5m2: %s", segs[i].what);
            }
        }
    }

    bool paint_test_fb = getenv("S5M2_FB_TEST") != NULL;
    s5m2_create_fb(&s->fb, (!has_payload && !loader1_board) || paint_test_fb, paint_test_fb);

    if (getenv("S5M2_RTOS_HANDSHAKE")) {
        static MemoryRegion hs;
        memory_region_init_io(&hs, OBJECT(machine), &s5m2_hs_ops, NULL,
                              "s5m2.booths", 0x1000);
        memory_region_add_subregion(get_system_memory(), S5M2_HS_ADDR, &hs);
        info_report("s5m2: 引导握手寄存器 0x%" HWADDR_PRIx " -> 0x%" PRIx64,
                    (hwaddr)S5M2_HS_ADDR, (uint64_t)S5M2_HS_VALUE);
    }

    memory_region_init_io(&s->unknown_mmio, OBJECT(machine), &s5m2_unknown_ops,
                          s, "s5m2.unmodeled", 0x100000000ULL);
    memory_region_add_subregion_overlap(sysmem, 0, &s->unknown_mmio, -1000);
    /* 真实设备树里的两块区域（第 145 轮从 seg4 解析得到）：
     *   /shared_commem      ≈ 0x4_AC000000   Linux<->RTOS 共享内存（ipcufs 描述符）
     *   /nor_mem@20000000   = 0x20000000 + 0x10000000   NOR flash
     * 之前完全没建模 —— RTOS 等的门铃响应正是通过 shared_commem 传递的。 */
    if (getenv("S5M2_EXTRA_MEM")) {
        static MemoryRegion commem;
        static MemoryRegion norflash;
        s5m2_add_ram_tail(machine, &commem, "s5m2.commem",
                          S5M2_COMMEM_BASE, MiB);
        memory_region_init_rom(&norflash, NULL, "s5m2.norflash",
                               0x10000000ULL, &error_fatal);
        memory_region_add_subregion(sysmem, 0x20000000ULL, &norflash);
        if (getenv("S5M2_NOR_IMAGE")) {
            const char *np = getenv("S5M2_NOR_IMAGE");
            FILE *nf = fopen(np, "rb");
            if (nf) {
                long nsz;
                fseek(nf, 0, SEEK_END); nsz = ftell(nf); fseek(nf, 0, SEEK_SET);
                if (nsz > 0x10000000) nsz = 0x10000000;
                if (fread(memory_region_get_ram_ptr(&norflash), 1, nsz, nf) != (size_t)nsz) {
                    warn_report("s5m2: NOR 镜像读取不完整");
                }
                fclose(nf);
                info_report("s5m2: NOR flash <- %s (%ld 字节)", np, nsz);
            }
        }
        info_report("s5m2: shared_commem @0x%" HWADDR_PRIx
                    " +0x100000, NOR flash @0x20000000 +0x10000000",
                    (hwaddr)S5M2_COMMEM_BASE);
    }
    if (getenv("S5M2_MMIO_TRACE")) {
        static MemoryRegion probe;
        memory_region_init_io(&probe, OBJECT(machine), &s5m2_probe_ops, s,
                              "s5m2.probe", S5M2_PROBE_SIZE);
        memory_region_add_subregion_overlap(sysmem, S5M2_PROBE_BASE, &probe, -500);
        info_report("s5m2: MMIO 探针 0x%" HWADDR_PRIx "+0x%" HWADDR_PRIx,
                    (hwaddr)S5M2_PROBE_BASE, (hwaddr)S5M2_PROBE_SIZE);
    }

    /* 有了 RTOS 镜像，就把核 1..N 交给它（真实固件就是这样：
     * Linux 只用核 0，核 1-3 跑 RTOS）。没有镜像时核 1..N 关着，等 PSCI 拉起。 */
    {
        bool rtos_mode = sd_boot || (rtos && *rtos);

        if (rtos_mode) {
            /* 先注册 reset（逆序执行 ⇒ 最后跑） */
            S5M2RtosCores *r = g_new0(S5M2RtosCores, 1);
            if (!sd_boot &&
                !s5m2_load_into(machine->ram, S5M2_RTOS_BASE - S5M2_RAM_BASE,
                                "S5M2_RTOS")) {
                error_report("s5m2: failed to load the requested RTOS into main RAM");
                exit(EXIT_FAILURE);
            }
            /* 缺失模块的合成桩：RTOS 的 75 个 adrp/add/br 桩指向
             * VA 0x11CA391A8..0x11DB18D50 的模块函数，这些模块不在
             * 任何可获得的固件组件里。填「mov w0,#0; ret」让调用返回 0，
             * 避免 udf #0 死循环，观察 RTOS 能走多远。 */
            /* 把外部模块镜像按物理地址装进 RAM（第 148 轮：
             * postboot1_r 两个副本拼起来像是一张模块镜像）。 */
            if (getenv("S5M2_MOD_IMG") && getenv("S5M2_MOD_BASE")) {
                uint64_t mbase = strtoull(getenv("S5M2_MOD_BASE"), NULL, 0);
                const char *mp2 = getenv("S5M2_MOD_IMG");
                FILE *mf = fopen(mp2, "rb");
                if (mf && mbase >= S5M2_RAM_BASE) {
                    long msz;
                    fseek(mf, 0, SEEK_END); msz = ftell(mf); fseek(mf, 0, SEEK_SET);
                    uint64_t room = S5M2_RAM_BASE + machine->ram_size - mbase;
                    if ((uint64_t)msz > room) msz = (long)room;
                    char *dst = (char *)memory_region_get_ram_ptr(machine->ram)
                                + (mbase - S5M2_RAM_BASE);
                    if (fread(dst, 1, msz, mf) == (size_t)msz) {
                        info_report("s5m2: 模块镜像 %s -> PA 0x%" PRIx64 " (%ld 字节)",
                                    mp2, mbase, msz);
                    } else {
                        warn_report("s5m2: 模块镜像读取不完整");
                    }
                    fclose(mf);
                } else if (mf) {
                    fclose(mf);
                    warn_report("s5m2: 模块基址 0x%" PRIx64 " 不在 RAM 内", mbase);
                }
            }
            if (getenv("S5M2_RTOS_MODSTUB") && !has_payload) {
    /* 缺失模块的函数入口（由 adrp/add/br 桩扫描得到） */
    static const uint64_t mod_stubs[] = {
        0x11CA391A8ULL,
        0x11CA391E0ULL,
        0x11CB231C8ULL,
        0x11CB232D8ULL,
        0x11CB23420ULL,
        0x11CB23568ULL,
        0x11CB23D48ULL,
        0x11CB24948ULL,
        0x11CB24A40ULL,
        0x11CB24AC0ULL,
        0x11CB24BD0ULL,
        0x11D11D3D0ULL,
        0x11D1E1900ULL,
        0x11D3B3A20ULL,
        0x11D3B3A30ULL,
        0x11D3B3A40ULL,
        0x11D4E1280ULL,
        0x11D4E13F0ULL,
        0x11D4E1540ULL,
        0x11D4E1910ULL,
        0x11D4E21C0ULL,
        0x11D4E2450ULL,
        0x11D4E2700ULL,
        0x11D4E29A0ULL,
        0x11D4E2AC0ULL,
        0x11D4E2C70ULL,
        0x11D4E2D40ULL,
        0x11D4E31D0ULL,
        0x11D4E3330ULL,
        0x11D4E3420ULL,
        0x11D4E3680ULL,
        0x11D4E3770ULL,
        0x11D4E3A10ULL,
        0x11D4E3D80ULL,
        0x11D4E4090ULL,
        0x11D4E44C0ULL,
        0x11D4E48B0ULL,
        0x11D4E4B60ULL,
        0x11D4E4E40ULL,
        0x11D4E4F30ULL,
        0x11D4E5260ULL,
        0x11D4E5670ULL,
        0x11D4E5960ULL,
        0x11D4E5D70ULL,
        0x11D4E5FC0ULL,
        0x11D4E6100ULL,
        0x11D4E61E0ULL,
        0x11D4E6310ULL,
        0x11D4E6490ULL,
        0x11D4E69A0ULL,
        0x11D511550ULL,
        0x11D5115B0ULL,
        0x11D519720ULL,
        0x11D5D9860ULL,
        0x11D5D9980ULL,
        0x11D5D99A0ULL,
        0x11D5DF360ULL,
        0x11DA1C230ULL,
        0x11DA96490ULL,
        0x11DAE46C0ULL,
        0x11DAE49B0ULL,
        0x11DAE4B90ULL,
        0x11DAE4DB0ULL,
        0x11DAE4F80ULL,
        0x11DAE5150ULL,
        0x11DAE5400ULL,
        0x11DAE54D0ULL,
        0x11DAE55A0ULL,
        0x11DAE5700ULL,
        0x11DB12DF0ULL,
        0x11DB12E50ULL,
        0x11DB12ED0ULL,
        0x11DB189B0ULL,
        0x11DB18B80ULL,
        0x11DB18D50ULL,
    };

                char *mram = (char *)memory_region_get_ram_ptr(machine->ram);
                uint32_t stub_ret = 0;
                int stub_idx = -1;
                int nstub = 0;
                if (getenv("S5M2_MODSTUB_IDX")) {
                    stub_idx = atoi(getenv("S5M2_MODSTUB_IDX"));
                }
                if (getenv("S5M2_MODSTUB_RET")) {
                    stub_ret = (uint32_t)strtoul(getenv("S5M2_MODSTUB_RET"),
                                                 NULL, 0);
                }
                for (size_t mi = 0; mi < ARRAY_SIZE(mod_stubs); mi++) {
                    uint64_t pa = mod_stubs[mi] + 0x300000000ULL;
                    if (pa < S5M2_RAM_BASE ||
                        pa + 8 > S5M2_RAM_BASE + machine->ram_size) {
                        continue;
                    }
                    uint32_t *mp = (uint32_t *)(mram + (pa - S5M2_RAM_BASE));
                    uint32_t v = stub_ret;
                    /* S5M2_MODSTUB_IDX=<i>: 只让第 i 个桩返回 v，其余返回 0 */
                    if (stub_idx >= 0 && (int)mi != stub_idx) v = 0;
                    mp[0] = 0x52800000U | ((v & 0xFFFF) << 5);
                    mp[1] = 0xD65F03C0U;    /* ret */
                    nstub++;
                }
                info_report("s5m2: 为 %d 个缺失模块函数填了合成桩（返回 0x%x，独占索引 %d）", nstub, stub_ret, stub_idx);
            }
            if (!sd_boot && getenv("S5M2_RTOS_HIRAM")) {
                /* 偏移必须是 0x1_0F926000 - 0x1_0F000000 = 0x926000 */
                s5m2_load_into(&s5m2_hiram, S5M2_RTOS_VAHI - S5M2_RTOS_HIRAM, "S5M2_RTOS");
                info_report("s5m2: RTOS 镜像副本 @0x%" HWADDR_PRIx,
                            (hwaddr)(S5M2_RTOS_VAHI));
            }
            /* 诊断用：把 RTOS 入口的直接跳转改成跳到主核路径 0x40F988BE8，
             * 绕开 MPIDR 分派，看主核路径本身能不能往下走。 */
            if (getenv("S5M2_RTOS_PRIMARY")) {
                char *ram = (char *)memory_region_get_ram_ptr(machine->ram);
                uint32_t *entry = (uint32_t *)(ram + (S5M2_RTOS_ENTRY - S5M2_RAM_BASE));
                int32_t delta = (int32_t)(0x40F988BE8ULL - S5M2_RTOS_ENTRY);
                *entry = 0x14000000U | ((uint32_t)(delta >> 2) & 0x3FFFFFFU);
                info_report("s5m2: RTOS entry patched -> 0x40F988BE8 (b %+d)", delta);
            }
            /* 诊断：把 RTOS 里那条 nop(0x40F988BC4) 换成 str x0,[x1,#0x30]，
             * 把各核实际读到的 MPIDR 存到 0x1_17D28FE0 + 0x30。 */
            if (getenv("S5M2_RTOS_MPIDRDUMP")) {
                char *ram = (char *)memory_region_get_ram_ptr(machine->ram);
                uint32_t *p2 = (uint32_t *)(ram + (0x40F988BC4ULL - S5M2_RAM_BASE));
                *p2 = 0xF9001821U;      /* str x1, [x1, #0x30] —— x1 非零，能证明 store 执行了 */
                info_report("s5m2: RTOS nop@0x40F988BC4 -> str x1,[x1,#0x30]（x1 非零，可证执行）");
            }

            /* 诊断：把 0x40F926010 (msr DAIFSet,#3) 换成 nop，看取指 fault 是否移动 */
            /* 诊断：把 SVC 桩里的 svc 换成 nop，跳过 SVC #6/#9 调用，
             * 看 RTOS 是否继续往下走（或者崩溃）。 */
            /* 第 156 轮诊断：0x40F958CA0 把 LR 存到 [sp,#0x10]，
             * 0x40F958D04 从同址取回，实测取回是 0。
             * 把两处偏移改成 #0x18，若问题消失说明那个槽被别的东西占了。 */
            if (getenv("S5M2_RTOS_LRSLOT")) {
                unsigned long slot = strtoul(getenv("S5M2_RTOS_LRSLOT"), NULL, 0);
                char *lr = (char *)memory_region_get_ram_ptr(machine->ram);
                uint32_t *ps = (uint32_t *)(lr + (0x40F958CACULL - S5M2_RAM_BASE));
                uint32_t *pl = (uint32_t *)(lr + (0x40F958D04ULL - S5M2_RAM_BASE));
                /* str x30,[sp,#imm] / ldr x30,[sp,#imm]，imm 是 (slot/8)<<10 */
                uint32_t imm = (uint32_t)(((slot / 8) & 0xFFF) << 10);
                *ps = (0xF9000BFEU & ~0x003FFC00U) | imm;
                *pl = (0xF9400BFEU & ~0x003FFC00U) | imm;
                info_report("s5m2: LR 槽偏移 -> 0x%lx (str=0x%08x ldr=0x%08x)",
                            slot, *ps, *pl);
            }
            if (getenv("S5M2_RTOS_SVCSKIP")) {
                char *ram2 = (char *)memory_region_get_ram_ptr(machine->ram);
                uint32_t *a1 = (uint32_t *)(ram2 + (0x40F959A48ULL - S5M2_RAM_BASE));
                uint32_t *a2 = (uint32_t *)(ram2 + (0x40F959408ULL - S5M2_RAM_BASE));
                info_report("s5m2: SVC 桩 patch: 0x%08x -> nop, 0x%08x -> nop",
                            *a1, *a2);
                *a1 = 0xD503201FU;
                *a2 = 0xD503201FU;
            }
            if (getenv("S5M2_RTOS_FORCEPRIMARY")) {
                char *ram = (char *)memory_region_get_ram_ptr(machine->ram);
                uint32_t *pb = (uint32_t *)(ram + (0x40F926028ULL - S5M2_RAM_BASE));
                *pb = 0x1400000AU;
                info_report("s5m2: RTOS 0x40F926028 b.eq -> b（强制主核路径）");
            }
            if (!sd_boot) {
                s5m2_rtos_boot_fixups(machine);
            }
            /* 把 trampoline 写进 RAM（核从它开始，由它设好 SP 再跳原入口） */
            memset((char *)memory_region_get_ram_ptr(machine->ram)
                     + (0x40F4FF000ULL - S5M2_RAM_BASE), 0, 128);
            s5m2_build_pt64((uint64_t *)((char *)memory_region_get_ram_ptr(machine->ram)
                                         + (S5M2_RTOS_PT64 - S5M2_RAM_BASE)));
            memcpy((char *)memory_region_get_ram_ptr(machine->ram)
                     + (S5M2_RTOS_TRAMP - S5M2_RAM_BASE),
                   s5m2_rtos_tramp, sizeof(s5m2_rtos_tramp));
            r->n_cpus = machine->smp.cpus;
            r->rtc = &s->micon_rtc;
            /* QEMU 的 reset handler 是逆序执行的，要最后生效就得最先注册。
             * 必须赶在 CPU 设备注册之前，否则会被 CPU 自己的 reset 覆盖。 */
            qemu_register_reset(s5m2_rtos_reset, r);
            {
                int delay_ms = getenv("S5M2_RTOS_DELAY_MS")
                    ? atoi(getenv("S5M2_RTOS_DELAY_MS")) : 200;
                QEMUTimer *timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, s5m2_rtos_timer, r);
                if (sd_boot) {
                    s->sd_rtos_start = timer;
                    s->rtos_delay_ms = delay_ms;
                    timer_init_ms(&s->sd_boot_poll, QEMU_CLOCK_VIRTUAL, s5m2_sd_boot_poll, s);
                    timer_mod(&s->sd_boot_poll, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 25);
                } else {
                    timer_mod(timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + delay_ms);
                    info_report("s5m2: RTOS 核将在 %d ms 虚拟时间后唤醒", delay_ms);
                }
            }
            info_report("s5m2: RTOS at 0x%" HWADDR_PRIx ", CPUs 1..%d start there",
                        (hwaddr)S5M2_RTOS_BASE, machine->smp.cpus - 1);
        }

        for (n = 0; n < machine->smp.cpus; n++) {
            Object *cpuobj = object_new(machine->cpu_type);

            /* Match the firmware DTB: Linux uses affinity 3 and RTOS 0–2.
             * The CPU reset values and GIC redistributors depend on the
             * affinity set before realization. */
            if (getenv("S5M2_BOOT_AFF3")) {
                object_property_set_int(cpuobj, "mp-affinity", n ? n - 1 : 3,
                                        &error_abort);
            }

            /* 第 164 轮：RTOS 核也必须先停机 —— 否则它们会在 Linux 引导
             * 期间并发跑 BSS 清零，把 Linux 的启动彻底压死（实测
             * -smp>=2 + RTOS 时 Linux 一行都打不出来）。等定时器再唤醒。 */
            if (n > 0) {
                if (loader1_board && getenv("S5M2_LOADER1_CONTROL")) {
                    object_property_set_int(cpuobj, "rvbar",
                                            S5M2_LOADER1_SECONDARY_VECTOR,
                                            &error_abort);
                }
                object_property_set_bool(cpuobj, "start-powered-off", true,
                                         &error_abort);
            }
            qdev_realize(DEVICE(cpuobj), NULL, &error_fatal);
            if (n > 0 && rtos_mode) {
                ARMCPU *cpu = ARM_CPU(cpuobj);
                /* 第 159 轮：真实入口是 0x4_0F926000 —— 它会设 VBAR/SP、
                 * 清 BSS、发握手，最后才 blr 到 0x4_0F938020（内核入口）。
                 * 直接跳内核会跳过全部这些步骤。默认走真实入口。 */
                cpu->env.pc = getenv("S5M2_RTOS_ENTRY2")
                    ? strtoull(getenv("S5M2_RTOS_ENTRY2"), NULL, 0)
                    : S5M2_RTOS_BOOT;
                cpu->env.xregs[0] = n;
                /* 第 151 轮诊断：RTOS 的第一条异常是「ret 到地址 0」，
                 * 因为栈上保存的 LR 是 0。用 S5M2_RTOS_LR 给一个非零初值，
                 * 看这是不是「本不该 ret」的路径。 */
                if (getenv("S5M2_RTOS_LR")) {
                    cpu->env.xregs[30] =
                        strtoull(getenv("S5M2_RTOS_LR"), NULL, 0);
                    info_report("s5m2: CPU%d LR <- 0x%" PRIx64,
                                n, (uint64_t)cpu->env.xregs[30]);
                }
                info_report("s5m2: CPU%d -> RTOS entry 0x%" PRIx64,
                            n, (uint64_t)cpu->env.pc);
            }
            object_unref(cpuobj);
        }
    }

    if (getenv("S5M2_RTOS_IRQ")) {
        char *list = g_strdup(getenv("S5M2_RTOS_IRQ"));
        char **parts = g_strsplit(list, ",", S5M2_IRQ_INJECT_MAX);
        unsigned hz = getenv("S5M2_RTOS_IRQ_HZ") ? atoi(getenv("S5M2_RTOS_IRQ_HZ")) : 30;
        int i;

        for (i = 0; parts[i] && i < S5M2_IRQ_INJECT_MAX; i++) {
            s->inject_spi[i] = atoi(parts[i]);
        }
        s->inject_period_ns = 1000000000LL / (hz ? hz : 30);
        timer_init_ns(&s->inject_timer, QEMU_CLOCK_VIRTUAL,
                      s5m2_irq_inject_cb, s);
        timer_mod(&s->inject_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + s->inject_period_ns);
        info_report("s5m2: 注入中断 SPI %s @ %u Hz", getenv("S5M2_RTOS_IRQ"), hz);
        g_strfreev(parts);
        g_free(list);
    }
    if (getenv("S5M2_RAMMAP")) {
        int64_t when = getenv("S5M2_RAMMAP_MS") ?
                       atoi(getenv("S5M2_RAMMAP_MS")) : 60000;

        timer_init_ms(&s->rammap_timer, QEMU_CLOCK_VIRTUAL,
                      s5m2_rammap_cb, s);
        timer_mod(&s->rammap_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + when);
        info_report("s5m2: RAMMAP 将在 %" PRId64 " ms 后扫描", when);
    }
    if (fw_trace) {
        s->fw_trace_flags = S5M2_TRACE_FLAGS;
        if (!strcmp(fw_trace, "isp")) {
            s->fw_trace_flags |= S5M2_TRACE_ISP;
        }
        timer_init_ns(&s->fw_trace_timer, QEMU_CLOCK_VIRTUAL,
                      s5m2_fw_trace_cb, s);
        /* Loader1 initializes these pointers during boot. Poll from reset
         * to retain the first sensor and image-pipeline diagnostics. */
        int64_t delay = s->loader1_board ? 0 : 5000 * 1000000LL;
        timer_mod(&s->fw_trace_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + delay);
        info_report("s5m2: firmware trace polling requested");
    }
    s5m2_create_gic(s, sysmem);
    if (rtos_board && s->camera_key_inputs) {
        s5m2_shutter_init(&s->shutter, OBJECT(s), sysmem, DEVICE(&s->gic));
    }
    s5m2_create_sd_slots(s, sysmem);
    if (rtos_board && getenv("S5M2_NAND_CMD")) {
        s->nand_irq = qdev_get_gpio_in(DEVICE(&s->gic), S5M2_NAND_SPI);
    }
    if (rtos_board) {
        s5m2_create_sensor_banks(s, sysmem);
        s5m2_create_sensor_p2m(&s->sensor_p2m, OBJECT(s), sysmem);
        s5m2_create_sensor_write(s, sysmem);
        s5m2_create_isp_pipeline(s, sysmem);
        /* IEFW writes and verifies its 256-word SRAM through this aperture. */
        memory_region_init_ram(&s->iefw_sram, NULL, "s5m2.iefw-sram",
                               0x400, &error_fatal);
        memory_region_add_subregion(sysmem, 0x0e200400, &s->iefw_sram);
        memory_region_init_io(&s->zoom_ports.mmio, OBJECT(s), &s5m2_zoom_port_ops,
                              &s->zoom_ports, "s5m2.zoom-write-ports",
                              sizeof(s->zoom_ports.enabled));
        memory_region_add_subregion(sysmem, 0x17298090, &s->zoom_ports.mmio);
        qemu_register_reset(s5m2_zoom_ports_reset, &s->zoom_ports);
        /* A V3.7 still request resets category 0 buffers 0..7 and programs
         * multiple independent slots. Live view also uses category 1. */
        s5m2_create_br(s, &s->buffer_reader0, sysmem, "s5m2.addrconv-br0",
                       0x16641000, 8);
        s5m2_create_br(s, &s->buffer_reader1, sysmem, "s5m2.addrconv-br1",
                       0x16649000, S5M2_BR_BUFFERS);
        /* SRO configures the still RAW input through category 2. */
        s5m2_create_br(s, &s->buffer_reader2, sysmem, "s5m2.addrconv-br2",
                       0x16651000, S5M2_BR_BUFFERS);
        s5m2_create_sro_buffer_descriptors(s, sysmem, 0x16651000);
        if (getenv("S5M2_ISP_EXPERIMENTAL")) {
            s5m2_stat_init(&s->statistics, OBJECT(s), sysmem, machine->ram,
                           qemu_allocate_irq(s5m2_rtos_peripheral_irq, s,
                                             S5M2_STAT_INTID - S5M2_GIC_INTERNAL));
            /* V3.7 uses category 9 buffer 0 in the still-image path. */
            s5m2_create_br(s, &s->buffer_reader9, sysmem, "s5m2.addrconv-br9",
                           0x16689000, 1);
        }
        s5m2_create_rsz(s, sysmem);
        s5m2_jpeg_init(&s->jpeg, OBJECT(s), sysmem, 0x16e20000,
                       qemu_allocate_irq(s5m2_rtos_peripheral_irq, s,
                                         0x98 - S5M2_GIC_INTERNAL));
        s5m2_create_adc(s, sysmem);
        s5m2_create_i2c(s, sysmem);
        s5m2_create_disp(s, sysmem);
        s5m2_create_csio(s, sysmem);
        if (has_payload || loader1_board) {
            const char *vg_profile = getenv("S5M2_GPU_VG");
            unsigned aperture = 8;

            s->gpu_vg = vg_profile != NULL;
            s->gpu_gc355 = g_strcmp0(vg_profile, "gc355") == 0;
            if (s->gpu_gc355) {
                aperture = S5M2_GPU_REGISTER_SIZE;
                if (!paint_test_fb) {
                    const char *preview_path = getenv("S5M2_PREVIEW_RGB");

                    s->fb.camera_ram = machine->ram;
                    if (preview_path) {
                        s5m2_fb_load_preview(&s->fb, preview_path);
                    }
                }
            } else if (s->gpu_vg) {
                aperture = S5M2_GPU_CHIP_FEATURES + 4;
            }
            s->gpu_irq = qdev_get_gpio_in(DEVICE(&s->gic),
                                         S5M2_GPU_VG_INTID - S5M2_GIC_INTERNAL);
            memory_region_init_io(&s->gpu_host, OBJECT(s), &s5m2_gpu_host_ops,
                                  s, "s5m2.gpu-host", aperture);
            memory_region_add_subregion(sysmem, S5M2_GPU_BASE, &s->gpu_host);
        }
        s5m2_create_reload_timer(s, sysmem, &s->rtos_tick, S5M2_RTOS_TICK_BASE,
                                 "s5m2.rtos-tick", S5M2_RTOS_TICK_SPI);
        s5m2_create_reload_timer(s, sysmem, &s->app_timer, S5M2_APP_TIMER_BASE,
                                 "s5m2.app-timer", S5M2_APP_TIMER_SPI);
        /* The camera uses channels 1 and 2 for sensor timing, 3 through 6
         * for concurrent shutter operations, and 7 for short service delays. */
        for (unsigned ch = 1; ch <= ARRAY_SIZE(s->imaging_timer); ch++) {
            g_autofree char *name = g_strdup_printf("s5m2.timer%u", ch);

            s5m2_create_reload_timer(s, sysmem, &s->imaging_timer[ch - 1],
                                     S5M2_APP_TIMER_BASE + ch * 0x10,
                                     name, S5M2_APP_TIMER_SPI + ch);
        }
        s5m2_create_reload_timer(s, sysmem, &s->peripheral_timer, S5M2_PERI_TIMER_BASE,
                                 "s5m2.peripheral-timer", S5M2_PERI_TIMER_SPI);
        s5m2_create_reload_timer(s, sysmem, &s->rtos_aux_timer, S5M2_RTOS_AUX_TIMER,
                                 "s5m2.rtos-aux-timer", -1);
    }
    if (getenv("S5M2_GIC_IRQ")) {
        s->gic_irq = atoi(getenv("S5M2_GIC_IRQ"));
        timer_init_ns(&s->gic_timer, QEMU_CLOCK_VIRTUAL, s5m2_gic_setup_cb, s);
        timer_mod(&s->gic_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + (int64_t)2000000000LL);
        info_report("s5m2: 将在 2 秒后为 IRQ %d 配置 GIC", s->gic_irq);
    }

    if (getenv("S5M2_FAKE_IRQ")) {
        int irq = atoi(getenv("S5M2_FAKE_IRQ"));
        s->fake_irq = irq;
        s->fake_irq_gpio = qdev_get_gpio_in(DEVICE(&s->gic), irq);
        timer_init_ns(&s->fake_timer, QEMU_CLOCK_VIRTUAL, s5m2_fake_irq_cb, s);
        timer_mod(&s->fake_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + (int64_t)3000000000LL);
        info_report("s5m2: 将在 3 秒后触发 IRQ %d", irq);
    }
    s5m2_create_uarts(s);

    if (machine->kernel_filename) {
        s->boot.ram_size = machine->ram_size;
        s->boot.loader_start = S5M2_KERNEL_LOAD;
        s->boot.board_id = -1;
        s->boot.psci_conduit = QEMU_PSCI_CONDUIT_SMC;
        CPUState *cs;
        CPU_FOREACH(cs) {
            ARM_CPU(cs)->smc_handler = s5m2_sd_dma_smc;
            ARM_CPU(cs)->smc_opaque = s;
        }
        arm_load_kernel(ARM_CPU(first_cpu), machine, &s->boot);
    }
}

static void s5m2_machine_class_init(ObjectClass *oc, void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Panasonic DC-S5M2 (Socionext Milbeaut M20V / sc2006)";
    mc->init = s5m2_init;
    /* Create the removable slots when -drive if=sd supplies virtual media. */
    mc->no_sdcard = true;
    mc->max_cpus = 4;
    mc->default_cpus = 1;          /* DTB: only cpu@3 is enabled */
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a53");
    mc->default_ram_size = S5M2_RAM_SIZE;
    mc->default_ram_id = "s5m2.ram";
    mc->ignore_memory_transaction_failures = true;
}

static void s5m2_tick_destroy(S5M2ReloadTimer *tick)
{
    if (memory_region_is_mapped(&tick->mmio)) {
        timer_del(&tick->event);
        qemu_unregister_reset(s5m2_tick_reset, tick);
    }
}

static void s5m2_machine_finalize(Object *obj)
{
    S5M2MachineState *s = S5M2_MACHINE(obj);

    for (unsigned ch = 0; ch < ARRAY_SIZE(s->imaging_timer); ch++) {
        s5m2_tick_destroy(&s->imaging_timer[ch]);
    }
    s5m2_tick_destroy(&s->rtos_tick);
    s5m2_tick_destroy(&s->app_timer);
    s5m2_tick_destroy(&s->peripheral_timer);
    s5m2_tick_destroy(&s->rtos_aux_timer);
    if (s->shutter.enabled) {
        qemu_unregister_reset(s5m2_shutter_reset, &s->shutter);
        timer_del(&s->shutter.travel);
    }
    for (unsigned i = 0; i < ARRAY_SIZE(s->tdnr.frames); i++) {
        g_free(s->tdnr.frames[i]);
    }
    for (unsigned pipe = 0; pipe < S5M2_ISP_PIPES; pipe++) {
        qemu_free_irq(s->tdnr.irq[pipe]);
    }
    if (memory_region_is_mapped(&s->sensor_rx.rx_mmio)) {
        qemu_unregister_reset(s5m2_sensor_rx_reset, &s->sensor_rx);
    }
    if (memory_region_is_mapped(&s->ltm.mmio)) {
        qemu_unregister_reset(s5m2_ltm_reset, &s->ltm);
        g_free(s->ltm.frame);
    }
    if (memory_region_is_mapped(&s->sensor_p2m.mmio)) {
        qemu_unregister_reset(s5m2_sensor_write_reset, &s->sensor_write);
        qemu_free_irq(s->sensor_write.irq);
        g_free(s->sensor_write.frame);
        qemu_unregister_reset(s5m2_sensor_p2m_reset, &s->sensor_p2m);
        qemu_unregister_reset(s5m2_br_reset, &s->buffer_reader0);
        qemu_unregister_reset(s5m2_br_reset, &s->buffer_reader1);
        qemu_unregister_reset(s5m2_br_reset, &s->buffer_reader2);
        qemu_unregister_reset(s5m2_sro_buffer_descriptors_reset,
                              &s->sro_buffer_descriptors);
        qemu_unregister_reset(s5m2_isp_trigger_reset, &s->sro);
        for (unsigned pipe = 0; pipe < S5M2_ISP_PIPES; pipe++) {
            S5M2SroRegisters *sro = &s->sro_registers[pipe];

            for (unsigned ch = 0; ch < ARRAY_SIZE(sro->raw); ch++) {
                g_clear_pointer(&sro->raw[ch], g_bytes_unref);
            }
        }
        for (unsigned i = 0; i < ARRAY_SIZE(s->sro_output); i++) {
            g_free(s->sro_output[i]);
        }
        for (unsigned pipe = 0; pipe < ARRAY_SIZE(s->r2y); pipe++) {
            qemu_unregister_reset(s5m2_r2y_reset, &s->r2y[pipe]);
        }
        qemu_unregister_reset(s5m2_cnr_reset, &s->cnr);
        qemu_unregister_reset(s5m2_stu_reset, &s->stu);
        qemu_unregister_reset(s5m2_ipu_reset, &s->ipu.wrapper);
        g_free(s->ipu.wrapper.regs);
        for (unsigned core = 0; core < ARRAY_SIZE(s->ipu.core); core++) {
            qemu_unregister_reset(s5m2_ipu_reset, &s->ipu.core[core]);
            g_free(s->ipu.core[core].regs);
        }
    }
    s5m2_image_spi_destroy(&s->image_spi);
    if (s->statistics.ram) {
        qemu_unregister_reset(s5m2_stat_reset, &s->statistics);
        qemu_free_irq(s->statistics.irq);
    }
    g_free(s->fb.preview);
    if (getenv("S5M2_LOADER1_DDR")) {
        s5m2_loader1_dramc_destroy(&s->loader1_dramc);
        s5m2_loader1_ddr_destroy(&s->loader1_ddr);
    }
    if (memory_region_is_mapped(&s->loader1_control.mmio)) {
        qemu_unregister_reset(s5m2_loader1_cpu_reset, &s->loader1_cpu);
        qemu_unregister_reset(s5m2_clksel9_reset, &s->clksel9);
        qemu_unregister_reset(s5m2_loader1_control_reset, &s->loader1_control);
        timer_del(&s->loader1_control.completion);
        for (unsigned i = 0; i < ARRAY_SIZE(s->loader1_clock); i++) {
            S5M2ClockUpdate *clock = &s->loader1_clock[i];

            qemu_unregister_reset(s5m2_clock_update_reset, clock);
            timer_del(&clock->update);
        }
    }
    if (memory_region_is_mapped(&s->nand_dma_window)) {
        qemu_unregister_reset(s5m2_nand_reset_window, s);
    }
    if (s->nand_raw) {
        qemu_remove_exit_notifier(&s->nand_close);
        s5m2_close_nand(&s->nand_close, NULL);
    }
}

static const TypeInfo s5m2_machine_type = {
    .name = TYPE_S5M2_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(S5M2MachineState),
    .instance_finalize = s5m2_machine_finalize,
    .class_init = s5m2_machine_class_init,
};

static void s5m2_register_types(void)
{
    type_register_static(&s5m2_uart_info);
    type_register_static(&s5m2_machine_type);
}

type_init(s5m2_register_types)
