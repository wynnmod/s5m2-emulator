/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_ARM_S5M2_DECOMP_H
#define HW_ARM_S5M2_DECOMP_H

#include "exec/hwaddr.h"
#include "hw/irq.h"

#define S5M2_DECOMP_SIZE      0x1000
#define S5M2_DECOMP_NUM_IRQS  3

typedef struct S5M2Decomp {
    /* [0] = SPI 340 (INTID 0x174, IRQ0),
     * [1] = SPI 341 (INTID 0x175, Ch5),
     * [2] = SPI 342 (INTID 0x176, Ch6) */
    qemu_irq irq[S5M2_DECOMP_NUM_IRQS];
    bool trace;
    unsigned trace_count;
    unsigned trace_limit;
} S5M2Decomp;

void s5m2_decomp_init(S5M2Decomp *decomp,
                      qemu_irq irqs[S5M2_DECOMP_NUM_IRQS]);
void s5m2_decomp_reset(S5M2Decomp *decomp);
void s5m2_decomp_trace_read(S5M2Decomp *decomp, hwaddr off, uint32_t val);
/* Returns true if a CODEC_DECOMP channel handled the write in regs[]. */
bool s5m2_decomp_handle_write(S5M2Decomp *decomp, uint32_t *regs,
                              hwaddr off, uint32_t val);

#endif
