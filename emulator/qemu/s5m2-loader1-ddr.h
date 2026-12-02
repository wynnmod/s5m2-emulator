/*
 * S5M2 V3.7 DDR PHY APB windows and functional training mailbox.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Loader1 supplies the instruction and data memories via the APB interface.
 * This optional model recognizes the three training configurations present on
 * the stock NAND and represents their completion on ideal memory channels.
 * PMU instructions and analog calibration are not simulated. CSRs returned
 * from the trained PHY retain their guest-written values.
 */
#ifndef S5M2_LOADER1_DDR_H
#define S5M2_LOADER1_DDR_H

#include "exec/memory.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "sysemu/reset.h"

#define S5M2_PHY_BASE       0x10000000
#define S5M2_PHY_WINDOW     0x00800000
#define S5M2_PHY_CSR_COUNT  (S5M2_PHY_WINDOW / 4)
#define S5M2_PHY_IMEM       0x50000
#define S5M2_PHY_DMEM       0x54000
#define S5M2_PHY_DMEM_WORDS 0x344
#define S5M2_PHY_MUX        0xd0000
#define S5M2_PHY_STATUS     0xd0004
#define S5M2_PHY_ACK        0xd0031
#define S5M2_PHY_MAIL       0xd0032
#define S5M2_PHY_CONTROL    0xd0099

typedef struct S5M2Loader1Phy {
    uint16_t *csrs;
    uint32_t imem_words, dmem_words;
    QEMUTimer timer;
    unsigned channel;
    bool reset_held, start_armed, message_ready, message_ack;
    uint16_t result;
} S5M2Loader1Phy;

typedef struct S5M2Loader1DDR {
    MemoryRegion mmio;
    S5M2Loader1Phy phy[2];
} S5M2Loader1DDR;

static bool s5m2_phy_matches(S5M2Loader1Phy *phy, unsigned base,
                             unsigned words, const char *digest)
{
    g_autofree char *hash = g_compute_checksum_for_data(G_CHECKSUM_SHA256,
                    (const guchar *)&phy->csrs[base], words * sizeof(uint16_t));
    return !strcmp(hash, digest);
}

static bool s5m2_phy_known_training(S5M2Loader1Phy *phy)
{
    static const struct {
        const char *imem, *dmem;
        unsigned data_words;
    } configs[] = {
        { "03c4e49438444d3ba0a532beb2ee7498e1bcb7fb0beee829a026fe0874389c9e",
          "640f250b94a248313568ae7a3280c3aef5acd1af2215ce21db11b5d5f20d3157", 0x344 },
        { "03c4e49438444d3ba0a532beb2ee7498e1bcb7fb0beee829a026fe0874389c9e",
          "1e65b9903998ddb9522fbcae4d6bc793735434fbc0b93a0d0b54c2143134beda", 0x344 },
        { "d2d5ea783e0dc16825f3a0b127d23f63f2575fe9064030e189e99e08942e92ec",
          "ba0f2715c3c9b0ca40cd8b599e058d6028c8401669dbad881e1bb3749485cac4", 0x2b6 },
    };
    const unsigned imem_words = S5M2_PHY_DMEM - S5M2_PHY_IMEM;

    if (phy->imem_words != imem_words ||
        le16_to_cpu(phy->csrs[S5M2_PHY_MUX]) != 1) {
        return false;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(configs); i++) {
        if (phy->dmem_words == configs[i].data_words &&
            s5m2_phy_matches(phy, S5M2_PHY_DMEM, phy->dmem_words, configs[i].dmem) &&
            s5m2_phy_matches(phy, S5M2_PHY_IMEM, imem_words, configs[i].imem)) {
            return true;
        }
    }
    return false;
}

static void s5m2_phy_publish(void *opaque)
{
    S5M2Loader1Phy *phy = opaque;

    phy->message_ready = true;
    info_report("s5m2: functional DDR PHY%u training mailbox %#x "
                "(IMEM %u, DMEM %u words)", phy->channel, phy->result,
                phy->imem_words, phy->dmem_words);
}

static void s5m2_phy_reset(void *opaque)
{
    S5M2Loader1Phy *phy = opaque;

    timer_del(&phy->timer);
    memset(phy->csrs, 0, S5M2_PHY_CSR_COUNT * sizeof(*phy->csrs));
    phy->imem_words = phy->dmem_words = 0;
    phy->reset_held = phy->start_armed = false;
    phy->message_ready = phy->message_ack = false;
    phy->result = 0;
}

static void s5m2_phy_write(S5M2Loader1Phy *phy, unsigned reg, uint16_t value)
{
    if (reg == S5M2_PHY_STATUS || reg == S5M2_PHY_MAIL) {
        return;
    }
    if (reg >= S5M2_PHY_IMEM && reg < S5M2_PHY_DMEM + S5M2_PHY_DMEM_WORDS) {
        /* The APB loader owns program memory only while the mux is zero. */
        if (phy->csrs[S5M2_PHY_MUX] != 0) {
            return;
        }
        bool imem = reg < S5M2_PHY_DMEM;
        unsigned base = imem ? S5M2_PHY_IMEM : S5M2_PHY_DMEM;
        uint32_t *count = imem ? &phy->imem_words : &phy->dmem_words;
        if (reg == base) {
            *count = 0;
        }
        if (reg - base == *count) {
            (*count)++;
        }
    }
    phy->csrs[reg] = cpu_to_le16(value);
    if (reg == S5M2_PHY_CONTROL) {
        bool launch = value == 0 && phy->start_armed;

        if (value & 1) {
            timer_del(&phy->timer);
            phy->message_ready = phy->message_ack = false;
        }
        phy->start_armed = value == 1 && phy->reset_held;
        phy->reset_held = value == 9;
        if (launch) {
            phy->result = s5m2_phy_known_training(phy) ? 7 : 0xff;
            /* Virtual completion latency, unmeasured on the physical board. */
            timer_mod(&phy->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000);
        }
    } else if (reg == S5M2_PHY_ACK) {
        if (value == 0 && phy->message_ready) {
            phy->message_ready = false;
            phy->message_ack = true;
        } else if (value == 1 && phy->message_ack) {
            phy->message_ack = false;
            phy->result = 0;
        }
    }
}

static uint64_t s5m2_phy_apb_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2Loader1DDR *ddr = opaque;
    unsigned bank = off / S5M2_PHY_WINDOW;
    unsigned reg = (off % S5M2_PHY_WINDOW) >> 2;
    if (bank >= ARRAY_SIZE(ddr->phy)) {
        return 0; /* Broadcast writes only. */
    }
    S5M2Loader1Phy *phy = &ddr->phy[bank];
    switch (reg) {
    case S5M2_PHY_STATUS:
        return !phy->message_ready;
    case S5M2_PHY_MAIL:
        return phy->message_ready ? phy->result : 0;
    default:
        return le16_to_cpu(phy->csrs[reg]);
    }
}

static void s5m2_phy_apb_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    S5M2Loader1DDR *ddr = opaque;
    unsigned bank = off / S5M2_PHY_WINDOW;
    unsigned reg = (off % S5M2_PHY_WINDOW) >> 2;

    if (bank < ARRAY_SIZE(ddr->phy)) {
        s5m2_phy_write(&ddr->phy[bank], reg, val);
    } else {
        for (unsigned i = 0; i < ARRAY_SIZE(ddr->phy); i++) {
            s5m2_phy_write(&ddr->phy[i], reg, val);
        }
    }
}

static const MemoryRegionOps s5m2_loader1_ddr_ops = {
    .read = s5m2_phy_apb_read,
    .write = s5m2_phy_apb_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_loader1_ddr_init(S5M2Loader1DDR *ddr, Object *owner,
                                  MemoryRegion *sysmem)
{
    for (unsigned i = 0; i < ARRAY_SIZE(ddr->phy); i++) {
        S5M2Loader1Phy *phy = &ddr->phy[i];
        phy->csrs = g_new0(uint16_t, S5M2_PHY_CSR_COUNT);
        phy->channel = i;
        timer_init_ns(&phy->timer, QEMU_CLOCK_VIRTUAL, s5m2_phy_publish, phy);
        qemu_register_reset(s5m2_phy_reset, phy);
    }
    memory_region_init_io(&ddr->mmio, owner, &s5m2_loader1_ddr_ops, ddr,
                          "s5m2.loader1-ddr-phy", 3 * S5M2_PHY_WINDOW);
    memory_region_add_subregion(sysmem, S5M2_PHY_BASE, &ddr->mmio);
}

static void s5m2_loader1_ddr_destroy(S5M2Loader1DDR *ddr)
{
    for (unsigned i = 0; i < ARRAY_SIZE(ddr->phy); i++) {
        S5M2Loader1Phy *phy = &ddr->phy[i];
        if (phy->csrs) {
            qemu_unregister_reset(s5m2_phy_reset, phy);
            timer_del(&phy->timer);
            g_free(phy->csrs);
        }
    }
}

#endif
