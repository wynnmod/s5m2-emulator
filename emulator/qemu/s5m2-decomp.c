/* Panasonic S5M2 CODEC_DECOMP 36-bit bitstream DMA channels (Ch5/Ch6).
 * Shares the 0x17160000 register block with S5M2Stu (Ch3 / LDCHA).
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "exec/address-spaces.h"
#include "exec/memory.h"
#include "qemu/bitops.h"
#include "qemu/rcu.h"
#include "qemu/units.h"
#include "s5m2-decomp.h"

/* Per-channel register offsets relative to channel CTRL base */
enum {
    D_CH_CTRL     = 0x00, /* Bit 0 = GO / ACTIVE (auto-cleared on completion) */
    D_CH_LEN16    = 0x04, /* 16-bit length (0 -> 0x10000) */
    D_CH_STRIDE   = 0x08, /* 17-bit stride / offset */
    D_CH_SRC_LO   = 0x0c, /* Source DDR PA bits[27:0] */
    D_CH_LEN24    = 0x10, /* 24-bit transfer length (0 -> 0x10000) */
    D_CH_DST_LO   = 0x14, /* Destination DDR PA bits[27:0] */
    D_CH_XFER_CNT = 0x18, /* Completed byte count (checked == len) */
    D_CH_ERR      = 0x1c, /* Bit 0 = Error (0 on success) */
};

#define DREG(regs, off) ((regs)[(off) / sizeof(uint32_t)])

typedef struct S5M2DecompChannel {
    unsigned ch_id;
    hwaddr ctrl_off;
    hwaddr addr_hi_off;
    hwaddr status_off;
    unsigned irq_index;
    unsigned spi;
} S5M2DecompChannel;

/*
 * Channel 3 (0x300..0x31c, 0x098) is owned by S5M2Stu / LDCHA (0x800..0x918).
 * Channels 5 and 6 serve CODEC_DECOMP bitstream DMA (SPI 341 / SPI 342).
 */
static const S5M2DecompChannel decomp_channels[] = {
    { 5, 0x380, 0x118, 0x100, 1, 341 },
    { 6, 0x3c0, 0x158, 0x140, 2, 342 },
};

static bool decomp_range_is_ram(hwaddr addr, hwaddr len, bool is_write)
{
    hwaddr cur = addr;
    hwaddr remaining = len;

    if (!len || addr + len < addr) {
        return false;
    }

    rcu_read_lock();
    while (remaining > 0) {
        hwaddr offset;
        hwaddr avail = remaining;
        MemoryRegion *mr = address_space_translate(&address_space_memory,
                                                   cur, &offset, &avail,
                                                   is_write,
                                                   MEMTXATTRS_UNSPECIFIED);
        bool ok = mr && memory_region_is_ram(mr) &&
                  !memory_region_is_ram_device(mr) &&
                  (!is_write || !memory_region_is_rom(mr));
        if (!ok || avail == 0) {
            rcu_read_unlock();
            return false;
        }
        cur += avail;
        remaining -= avail;
    }
    rcu_read_unlock();
    return true;
}

static void decomp_run_dma(S5M2Decomp *d, uint32_t *regs,
                           const S5M2DecompChannel *ch, uint32_t ctrl_val)
{
    uint32_t addr_hi = DREG(regs, ch->addr_hi_off);
    uint32_t src_lo  = DREG(regs, ch->ctrl_off + D_CH_SRC_LO);
    uint32_t dst_lo  = DREG(regs, ch->ctrl_off + D_CH_DST_LO);
    uint32_t len24   = DREG(regs, ch->ctrl_off + D_CH_LEN24);

    hwaddr src_pa = (((hwaddr)((addr_hi >> 4) & 0xffU)) << 28) |
                    (src_lo & 0x0fffffffULL);
    hwaddr dst_pa = (((hwaddr)((addr_hi >> 12) & 0xffU)) << 28) |
                    (dst_lo & 0x0fffffffULL);
    uint32_t len  = len24 & 0x00ffffffU;
    bool ok = false;
    uint8_t head[16] = { 0 };
    unsigned head_len = 0;

    if (len == 0) {
        len = 0x10000U;
    }

    if (len <= 16 * MiB &&
        decomp_range_is_ram(src_pa, len, false) &&
        decomp_range_is_ram(dst_pa, len, true)) {
        g_autofree uint8_t *buf = g_try_malloc(len);
        if (buf) {
            MemTxResult r1 = address_space_read(&address_space_memory, src_pa,
                                                MEMTXATTRS_UNSPECIFIED,
                                                buf, len);
            MemTxResult r2 = MEMTX_ERROR;
            if (r1 == MEMTX_OK) {
                r2 = address_space_write(&address_space_memory, dst_pa,
                                         MEMTXATTRS_UNSPECIFIED, buf, len);
            }
            if (r1 == MEMTX_OK && r2 == MEMTX_OK) {
                ok = true;
                head_len = MIN(len, (uint32_t)sizeof(head));
                memcpy(head, buf, head_len);
            }
        }
    }

    if (ok) {
        DREG(regs, ch->ctrl_off + D_CH_XFER_CNT) = len;
        DREG(regs, ch->ctrl_off + D_CH_ERR) = 0;
    } else {
        DREG(regs, ch->ctrl_off + D_CH_XFER_CNT) = 0;
        DREG(regs, ch->ctrl_off + D_CH_ERR) = 1;
    }

    DREG(regs, ch->ctrl_off + D_CH_CTRL) = ctrl_val & ~1U;
    DREG(regs, ch->status_off) &= ~1U;

    if (d->trace && d->trace_count < d->trace_limit) {
        d->trace_count++;
        fprintf(stderr,
                "DECOMP ch=%u DMA src=0x%" HWADDR_PRIx " dst=0x%" HWADDR_PRIx
                " len=0x%x (%u) ok=%d xfer_cnt=0x%x err=%u spi=%u head=",
                ch->ch_id, src_pa, dst_pa, len, len, ok,
                DREG(regs, ch->ctrl_off + D_CH_XFER_CNT),
                DREG(regs, ch->ctrl_off + D_CH_ERR), ch->spi);
        for (unsigned i = 0; i < head_len; i++) {
            fprintf(stderr, "%02x", head[i]);
        }
        fputc('\n', stderr);
    }

    if (d->irq[ch->irq_index]) {
        qemu_irq_pulse(d->irq[ch->irq_index]);
    }
}

void s5m2_decomp_trace_read(S5M2Decomp *d, hwaddr off, uint32_t val)
{
    if (d->trace && d->trace_count < d->trace_limit) {
        d->trace_count++;
        fprintf(stderr, "DECOMP rd +0x%04" HWADDR_PRIx " -> 0x%08x\n", off, val);
    }
}

bool s5m2_decomp_handle_write(S5M2Decomp *d, uint32_t *regs,
                              hwaddr off, uint32_t val)
{
    if (off + sizeof(uint32_t) > S5M2_DECOMP_SIZE) {
        return false;
    }

    if (d->trace && d->trace_count < d->trace_limit) {
        d->trace_count++;
        fprintf(stderr, "DECOMP wr +0x%04" HWADDR_PRIx " = 0x%08x\n", off, val);
    }

    for (size_t i = 0; i < ARRAY_SIZE(decomp_channels); i++) {
        if (off == decomp_channels[i].ctrl_off) {
            if (val & 1U) {
                decomp_run_dma(d, regs, &decomp_channels[i], val);
                return true;
            }
            return false;
        }
    }

    return false;
}

void s5m2_decomp_reset(S5M2Decomp *d)
{
    for (unsigned i = 0; i < S5M2_DECOMP_NUM_IRQS; i++) {
        if (d->irq[i]) {
            qemu_set_irq(d->irq[i], 0);
        }
    }
}

void s5m2_decomp_init(S5M2Decomp *d, qemu_irq irqs[S5M2_DECOMP_NUM_IRQS])
{
    for (unsigned i = 0; i < S5M2_DECOMP_NUM_IRQS; i++) {
        d->irq[i] = irqs[i];
    }
    d->trace = getenv("S5M2_CODEC_TRACE") != NULL ||
               getenv("S5M2_DECOMP_TRACE") != NULL;
    d->trace_limit = getenv("S5M2_CODEC_TRACE_MAX") ?
                     (unsigned)atoi(getenv("S5M2_CODEC_TRACE_MAX")) : 20000;
}
