/* SPDX-License-Identifier: GPL-2.0-or-later */
/* V3.7 still-image SEN.PWCH and category 0 address-converter capture. */
#ifndef HW_ARM_S5M2_SEN_RAW_H
#define HW_ARM_S5M2_SEN_RAW_H

enum {
    SEN_RAW_LINES = 2012,
    SEN_RAW_BUS_PITCH = 0x6400,
    SEN_RAW_DDR_PITCH = 0x3e00,
    SEN_RAW_SIZE = SEN_RAW_LINES * SEN_RAW_DDR_PITCH,
    SEN_RAW_INTID = 0xb4,
};

static const struct {
    uint32_t handle, width, region_x, bus_offset;
} s5m2_raw_strips[] = {
    { 0x1f80, 3072, 0,      0      },
    { 0x1f81, 3072, 0x17c0, 0x3200 },
    { 0x1f90, 2952, 0x0c00, 0x1800 },
    { 0x1f91, 2952, 0x23c0, 0x4a00 },
};

static uint64_t s5m2_sen_u64(const uint32_t *regs)
{
    return regs[0] | (uint64_t)regs[1] << 32;
}

static void s5m2_sen_pw_irq(S5M2SensorWrite *pw)
{
    uint32_t pending = 0;
    for (unsigned i = 0; i < ARRAY_SIZE(pw->regs); i++) {
        pending |= pw->regs[i][0x1c / 4] & pw->regs[i][S5M2_SEN_PWCH_IRQ / 4];
    }
    qemu_set_irq(pw->irq, !!pending);
}

/* The interleaved compressed byte boundaries of individual strips have not
 * been recovered. Accept one complete, already converted DDR row layout only
 * when all four SEN requests and their category 0 regions agree. */
static bool s5m2_sen_raw_strip_matches(S5M2MachineState *s, unsigned ch,
                                       uint64_t bus, uint64_t ddr)
{
    const uint32_t *pw = s->sensor_write.regs[ch];
    const uint32_t *region = s->sensor_write.region[ch];
    const uint32_t *br = s->buffer_reader0.regs[ch];
    const uint32_t *p2m = &s->sensor_p2m.regs[ch * S5M2_P2M_STRIDE / 4];
    uint32_t width = s5m2_raw_strips[ch].width;

    /* Single A0 destination. The master applies this byte offset to each
     * strip in the unconverted bus window. */
    if (pw[0] != 1 || !(pw[0x04 / 4] & 1) || pw[0x08 / 4] != 0 ||
        pw[0x0c / 4] != 0x203 || pw[0x10 / 4] != 0x101 ||
        pw[0x14 / 4] || pw[0x18 / 4] || pw[0x84 / 4] != 1 ||
        pw[0x80 / 4] != SEN_RAW_BUS_PITCH ||
        s5m2_sen_u64(&pw[0x40 / 4]) != bus + s5m2_raw_strips[ch].bus_offset) {
        return false;
    }

    /* Match P2M trimming, sampling and mirroring as recorded at START. */
    if (p2m[0] != 1 || !(p2m[1] & 1) || p2m[0x08 / 4] != 0x300 ||
        p2m[0x0c / 4] != 0x800 || p2m[0x10 / 4] || p2m[0x14 / 4] != 0xffff ||
        p2m[0x18 / 4] != 0xce || p2m[0x50 / 4] != 34 || p2m[0x54 / 4] ||
        p2m[0x58 / 4] != SEN_RAW_LINES || p2m[0x5c / 4] != width ||
        p2m[0x60 / 4] != 1 || p2m[0x64 / 4] != 1 || p2m[0x78 / 4] ||
        s5m2_sen_u64(&p2m[0x68 / 4]) != BIT_ULL(63) ||
        s5m2_sen_u64(&p2m[0x70 / 4]) != BIT_ULL(63)) {
        return false;
    }

    /* The four regions describe one contiguous, already encoded DDR frame. */
    return (br[0] & 1) && br[1] == 0 && br[2] == s5m2_raw_strips[ch].handle &&
           br[3] == 1 && region[0] == 0x2004 &&
           s5m2_sen_u64(&region[0x10 / 4]) == bus &&
           region[0x18 / 4] == SEN_RAW_LINES * SEN_RAW_BUS_PITCH &&
           region[0x1c / 4] == SEN_RAW_BUS_PITCH &&
           s5m2_sen_u64(&region[0x20 / 4]) == ddr &&
           region[0x28 / 4] == SEN_RAW_SIZE && region[0x2c / 4] == SEN_RAW_DDR_PITCH &&
           !region[0x40 / 4] && region[0x44 / 4] == (SEN_RAW_LINES << 16 | width) &&
           !region[0x48 / 4] && region[0x4c / 4] == s5m2_raw_strips[ch].region_x &&
           !region[0x60 / 4] && !region[0x64 / 4] && !region[0x68 / 4] &&
           !region[0x6c / 4] && !region[0x7c / 4];
}

static void s5m2_sen_raw_frame(S5M2MachineState *s)
{
    S5M2SensorWrite *pw = &s->sensor_write;
    MemoryRegion *ram = MACHINE(s)->ram;
    uint64_t bus, ddr, extent, offset;

    /* One transfer per complete group of START commands. */
    if (!pw->frame || pw->raw_armed != BIT(ARRAY_SIZE(s5m2_raw_strips)) - 1) {
        return;
    }
    /* The master and slave bases are programmed independently. */
    bus = s5m2_sen_u64(&pw->region[0][0x10 / 4]);
    ddr = s5m2_sen_u64(&pw->region[0][0x20 / 4]);
    extent = memory_region_size(ram);
    if (!bus || bus > UINT64_MAX - (SEN_RAW_LINES * SEN_RAW_BUS_PITCH - 1) ||
        ddr < S5M2_RAM_BASE || extent < SEN_RAW_SIZE ||
        ddr - S5M2_RAM_BASE > extent - SEN_RAW_SIZE) {
        return;
    }
    for (unsigned ch = 0; ch < ARRAY_SIZE(s5m2_raw_strips); ch++) {
        if (!s5m2_sen_raw_strip_matches(s, ch, bus, ddr)) {
            return;
        }
    }

    /* The source contains the entire 0x3e00-byte DDR row, including padding.
     * All ranges were checked before modifying any byte or asserting PWF. */
    offset = ddr - S5M2_RAM_BASE;
    memcpy((uint8_t *)memory_region_get_ram_ptr(ram) + offset, pw->frame, SEN_RAW_SIZE);
    memory_region_set_dirty(ram, offset, SEN_RAW_SIZE);
    pw->raw_armed = 0;
    for (unsigned ch = 0; ch < ARRAY_SIZE(s5m2_raw_strips); ch++) {
        pw->regs[ch][S5M2_SEN_PWCH_IRQ / 4] |= 1;
    }
    s5m2_sen_pw_irq(pw);
}

static uint64_t s5m2_raw_region_read(void *opaque, hwaddr off, unsigned size)
{
    uint32_t *regs = opaque;
    return regs[off / 4];
}

static void s5m2_raw_region_write(void *opaque, hwaddr off, uint64_t val,
                                  unsigned size)
{
    uint32_t *regs = opaque;
    regs[off / 4] = val;
}

static const MemoryRegionOps s5m2_raw_region_ops = {
    .read = s5m2_raw_region_read,
    .write = s5m2_raw_region_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_sen_raw_init(S5M2MachineState *s, MemoryRegion *sysmem)
{
    S5M2SensorWrite *pw = &s->sensor_write;
    const char *path = getenv("S5M2_SEN_RAW_FRAME");
    struct stat st;
    FILE *f;

    pw->irq = qemu_allocate_irq(s5m2_rtos_peripheral_irq, s,
                                SEN_RAW_INTID - S5M2_GIC_INTERNAL);
    for (unsigned ch = 0; ch < ARRAY_SIZE(s5m2_raw_strips); ch++) {
        memory_region_init_io(&pw->region_mmio[ch], OBJECT(s), &s5m2_raw_region_ops,
                              pw->region[ch], "s5m2.sen-raw-region", sizeof(pw->region[ch]));
        memory_region_add_subregion(sysmem, 0x16641200 + ch * S5M2_BR_STRIDE,
                                    &pw->region_mmio[ch]);
    }

    if (!path) {
        return;
    }
    if (stat(path, &st) < 0 || !S_ISREG(st.st_mode) || st.st_size != SEN_RAW_SIZE) {
        error_report("s5m2: SEN RAW input must be a %u-byte regular file: %s",
                     SEN_RAW_SIZE, path);
        return;
    }
    f = fopen(path, "rb");
    if (!f) {
        error_report("s5m2: cannot open SEN RAW input: %s", path);
        return;
    }
    pw->frame = g_malloc(SEN_RAW_SIZE);
    if (fread(pw->frame, 1, SEN_RAW_SIZE, f) != SEN_RAW_SIZE ||
        fgetc(f) != EOF || ferror(f)) {
        error_report("s5m2: incomplete or changed SEN RAW input: %s", path);
        g_clear_pointer(&pw->frame, g_free);
    }
    fclose(f);
}

#endif
