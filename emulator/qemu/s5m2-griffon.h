/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_ARM_S5M2_GRIFFON_H
#define HW_ARM_S5M2_GRIFFON_H

#include "exec/memory.h"
#include "hw/irq.h"
#include "qemu/timer.h"

#define S5M2_GRIFFON_BASE          0x17100000ULL
#define S5M2_GRIFFON_CORE_SIZE     0x10000
#define S5M2_GRIFFON_NUM_CORES     3
#define S5M2_GRIFFON_IRQS_PER_CORE 3
#define S5M2_GRIFFON_TOTAL_IRQS    (S5M2_GRIFFON_NUM_CORES * S5M2_GRIFFON_IRQS_PER_CORE)

typedef struct S5M2Griffon S5M2Griffon;

typedef enum S5M2GriffonReqStatus {
    S5M2_GRIFFON_REQ_OK = 0,
    S5M2_GRIFFON_REQ_ERR_INVALID_INPUT = 1,
    S5M2_GRIFFON_REQ_ERR_NO_FRAME = 2,
    S5M2_GRIFFON_REQ_ERR_NO_BACKEND = 3,
} S5M2GriffonReqStatus;

typedef struct S5M2GriffonCore {
    S5M2Griffon *parent;
    unsigned core_idx;
    /* [0]=Sub0 (SPI 349/352/355), [1]=Sub1 (SPI 350/353/356), [2]=Aux (SPI 351/354/357) */
    qemu_irq irq[S5M2_GRIFFON_IRQS_PER_CORE];
    QEMUTimer sub0_timer;
    QEMUTimer sub1_timer;
    uint32_t regs[S5M2_GRIFFON_CORE_SIZE / sizeof(uint32_t)];

    /* Native libavcodec decode state (opaque pointers so s5m2.c stays FFmpeg-free) */
    void *av_ctx;
    void *av_frame;
    void *av_pkt;
    int active_codec_id;
    bool has_frame;
    S5M2GriffonReqStatus sub1_status;
    S5M2GriffonReqStatus sub0_status;
    uint32_t dec_width;
    uint32_t dec_height;
    uint32_t dec_bitdepth;
    hwaddr last_in_pa;
    uint32_t last_in_len;
    uint64_t last_in_hash;
    unsigned decoded_frames;
    unsigned sub0_writes;
} S5M2GriffonCore;

struct S5M2Griffon {
    MemoryRegion mmio;
    S5M2GriffonCore cores[S5M2_GRIFFON_NUM_CORES];
    bool trace;
    unsigned trace_count;
    unsigned trace_limit;
};

void s5m2_griffon_init(S5M2Griffon *griffon, Object *owner,
                       MemoryRegion *sysmem, hwaddr base,
                       qemu_irq irqs[S5M2_GRIFFON_TOTAL_IRQS]);

void s5m2_griffon_raise_sub0_irq(S5M2Griffon *griffon, unsigned core,
                                 uint32_t status_bits);
void s5m2_griffon_raise_sub1_irq(S5M2Griffon *griffon, unsigned core,
                                 uint32_t status_bits);

#endif
