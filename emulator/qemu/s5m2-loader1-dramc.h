/*
 * S5M2 Loader1 four-channel DRAM controller.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Register effects follow the controller sequence in V3.7 Loader1.
 * Virtual request latency is illustrative. RAM accesses use QEMU's
 * normal physical memory map and do not simulate electrical timings.
 */
#ifndef S5M2_LOADER1_DRAMC_H
#define S5M2_LOADER1_DRAMC_H

#include "exec/memory.h"
#include "qemu/timer.h"
#include "sysemu/reset.h"

#define S5M2_DRAMC_CHANNELS   4
#define S5M2_DRAMC_BASE       0x11800000
#define S5M2_DRAMC_STRIDE     0x800000
#define S5M2_DRAMC_SIZE       0x10000

enum {
    DRAMC_CONTROL       = 0x7450,
    DRAMC_UPDATE        = 0x7458,
    DRAMC_SLEEP_CONTROL = 0x7468,
    DRAMC_COMMAND       = 0x7580,
    DRAMC_INIT          = 0x7700,
    DRAMC_ACCESS        = 0x7800,
    DRAMC_INIT_STATUS   = 0x7900,
    DRAMC_ACCESS_STATUS = 0x7940,
    DRAMC_COMMAND_BUSY  = 0x7948,
};

typedef struct S5M2DramcChannel {
    uint32_t *regs;
    QEMUTimer timer;
    bool access_pending;
    bool update_pending;
} S5M2DramcChannel;

typedef struct S5M2Loader1Dramc S5M2Loader1Dramc;
typedef struct S5M2DramcWindow {
    MemoryRegion mmio;
    S5M2Loader1Dramc *controller;
    unsigned index;
} S5M2DramcWindow;

struct S5M2Loader1Dramc {
    S5M2DramcChannel channel[S5M2_DRAMC_CHANNELS];
    S5M2DramcWindow window[S5M2_DRAMC_CHANNELS + 1];
};

static void s5m2_dramc_complete(void *opaque)
{
    S5M2DramcChannel *ch = opaque;
    uint32_t *r = ch->regs;

    r[DRAMC_INIT_STATUS / 4] &= ~BIT(8);
    r[DRAMC_COMMAND_BUSY / 4] = 0;
    if (ch->access_pending) {
        r[DRAMC_ACCESS_STATUS / 4] =
            r[DRAMC_ACCESS / 4] & BIT(8) ? BIT(4) : 0;
        ch->access_pending = false;
    }
    if (ch->update_pending) {
        /* Loader1 uses the inverse transition when entering retention. */
        bool enable = r[DRAMC_UPDATE / 4] & BIT(16);
        bool retention = r[DRAMC_SLEEP_CONTROL / 4] & BIT(31);
        r[DRAMC_UPDATE / 4] &= ~BIT(0);
        r[DRAMC_UPDATE / 4] |= enable != retention;
        ch->update_pending = false;
    }
}

static void s5m2_dramc_channel_write(S5M2DramcChannel *ch, hwaddr off,
                                      uint32_t value)
{
    uint32_t *r = ch->regs;

    switch (off) {
    case DRAMC_INIT:
        if (value & BIT(8)) {
            r[DRAMC_INIT_STATUS / 4] |= BIT(8);
        }
        break;
    case DRAMC_ACCESS:
        if ((value == BIT(8) || value == BIT(9)) &&
            (r[DRAMC_CONTROL / 4] & BIT(31))) {
            ch->access_pending = true;
        }
        break;
    case DRAMC_UPDATE:
        /* Bit zero is observed by reading the individual channels. */
        value = (value & ~BIT(0)) | (r[off / 4] & BIT(0));
        ch->update_pending = (value & BIT(31)) != 0;
        break;
    case DRAMC_COMMAND:
        r[DRAMC_COMMAND_BUSY / 4] = 1;
        break;
    case DRAMC_COMMAND_BUSY:
    case DRAMC_INIT_STATUS:
    case DRAMC_ACCESS_STATUS:
        return;
    default:
        r[off / 4] = value;
        return;
    }
    r[off / 4] = value;
    timer_mod_ns(&ch->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000);
}

static void s5m2_dramc_write(void *opaque, hwaddr off, uint64_t value,
                             unsigned size)
{
    S5M2DramcWindow *w = opaque;
    if (w->index < S5M2_DRAMC_CHANNELS) {
        s5m2_dramc_channel_write(&w->controller->channel[w->index], off, value);
    } else {
        for (unsigned i = 0; i < S5M2_DRAMC_CHANNELS; i++) {
            s5m2_dramc_channel_write(&w->controller->channel[i], off, value);
        }
    }
}

static uint64_t s5m2_dramc_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2DramcWindow *w = opaque;
    /* Loader1 checks status through each addressed channel. */
    if (w->index == S5M2_DRAMC_CHANNELS) {
        return 0;
    }
    return w->controller->channel[w->index].regs[off / 4];
}

static const MemoryRegionOps s5m2_dramc_ops = {
    .read = s5m2_dramc_read,
    .write = s5m2_dramc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_dramc_reset(void *opaque)
{
    S5M2Loader1Dramc *s = opaque;
    for (unsigned i = 0; i < S5M2_DRAMC_CHANNELS; i++) {
        S5M2DramcChannel *ch = &s->channel[i];
        timer_del(&ch->timer);
        memset(ch->regs, 0, S5M2_DRAMC_SIZE);
        ch->access_pending = ch->update_pending = false;
    }
}

static void s5m2_loader1_dramc_init(S5M2Loader1Dramc *s, Object *owner,
                                     MemoryRegion *sysmem)
{
    for (unsigned i = 0; i < S5M2_DRAMC_CHANNELS; i++) {
        S5M2DramcChannel *ch = &s->channel[i];
        ch->regs = g_malloc0(S5M2_DRAMC_SIZE);
        timer_init_ns(&ch->timer, QEMU_CLOCK_VIRTUAL, s5m2_dramc_complete, ch);
    }
    for (unsigned i = 0; i < ARRAY_SIZE(s->window); i++) {
        S5M2DramcWindow *w = &s->window[i];
        g_autofree char *name = g_strdup_printf("s5m2.loader1-dramc-%u", i);
        w->controller = s;
        w->index = i;
        memory_region_init_io(&w->mmio, owner, &s5m2_dramc_ops, w, name,
                              S5M2_DRAMC_SIZE);
        memory_region_add_subregion_overlap(sysmem,
            S5M2_DRAMC_BASE + i * S5M2_DRAMC_STRIDE, &w->mmio, 100);
    }
    qemu_register_reset(s5m2_dramc_reset, s);
}

static void s5m2_loader1_dramc_destroy(S5M2Loader1Dramc *s)
{
    qemu_unregister_reset(s5m2_dramc_reset, s);
    for (unsigned i = 0; i < S5M2_DRAMC_CHANNELS; i++) {
        timer_del(&s->channel[i].timer);
        timer_deinit(&s->channel[i].timer);
        g_free(s->channel[i].regs);
    }
}

#endif /* S5M2_LOADER1_DRAMC_H */
