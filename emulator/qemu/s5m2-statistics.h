/* Stock V3.7 AE/AWB block-monitor write channels. */
#ifndef HW_ARM_S5M2_STATISTICS_H
#define HW_ARM_S5M2_STATISTICS_H

#define S5M2_STAT_BM0_BYTES (48 * 36 * 16)
#define S5M2_STAT_BM1_BYTES (64 * 64 * (16 + 4))
#define S5M2_STAT_PW_BASE 0xa00
#define S5M2_STAT_STRIDE 0x100
#define S5M2_STAT_INTID 199

/* In V3.7 P/single unit 0 emits BM. Unit 1 emits BM and AEBM.
 * Isp_common_calcStatAeAwb (0x11d705850) calculates row lengths of
 * 768 and 1280 bytes respectively. Replay preserves the full native row. */
static const struct {
    unsigned ctrl, cols, rows, offset, size;
} s5m2_stat_layout[] = {
    { 0x121, 48, 36, 0, S5M2_STAT_BM0_BYTES },
    { 0x102, 64, 64, S5M2_STAT_BM0_BYTES, S5M2_STAT_BM1_BYTES },
};

typedef struct S5M2Statistics {
    MemoryRegion mmio;
    MemoryRegion *ram;
    qemu_irq irq;
    uint32_t regs[0x1000 / 4];
    bool supplied[ARRAY_SIZE(s5m2_stat_layout)];
    uint8_t bm[S5M2_STAT_BM0_BYTES + S5M2_STAT_BM1_BYTES];
} S5M2Statistics;

static void s5m2_stat_irq(S5M2Statistics *s)
{
    uint32_t pending = 0;

    for (unsigned i = 0; i < 6; i++) {
        uint32_t *pw = &s->regs[(S5M2_STAT_PW_BASE + i * S5M2_STAT_STRIDE) / 4];
        pending |= pw[0x20 / 4] & pw[0x1c / 4];
    }
    qemu_set_irq(s->irq, !!pending);
}

static uint64_t s5m2_stat_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2Statistics *s = opaque;

    if (off >= 0x400 && off < S5M2_STAT_PW_BASE) {
        return 0;
    }
    /* V3.7 polls the trigger low bits for 1 (running) or 2 (stopped). */
    if (!(off % S5M2_STAT_STRIDE)) {
        return (s->regs[off / 4] & 3) == 1 ? 1 : 2;
    }
    return s->regs[off / 4];
}

static void s5m2_stat_write(void *opaque, hwaddr off, uint64_t value,
                            unsigned size)
{
    S5M2Statistics *s = opaque;
    unsigned reg = off % S5M2_STAT_STRIDE;

    if (off >= 0x400 && off < S5M2_STAT_PW_BASE) {
        return;
    }
    /* IM_PRO_STAT_Int_Handler W1Cs each source it has dispatched. */
    if ((off < 0x400 && reg == 0xc4) || (off >= S5M2_STAT_PW_BASE && reg == 0x20)) {
        s->regs[off / 4] &= ~(uint32_t)value;
    } else {
        s->regs[off / 4] = value;
    }
    if (off >= S5M2_STAT_PW_BASE && (reg == 0x1c || reg == 0x20)) {
        s5m2_stat_irq(s);
    }
}

static const MemoryRegionOps s5m2_stat_ops = {
    .read = s5m2_stat_read,
    .write = s5m2_stat_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_stat_frame(S5M2Statistics *s)
{
    for (unsigned unit = 0; unit < ARRAY_SIZE(s->supplied); unit++) {
        uint32_t *ae = &s->regs[unit * S5M2_STAT_STRIDE / 4];
        uint32_t *pw = &s->regs[(S5M2_STAT_PW_BASE + unit * S5M2_STAT_STRIDE) / 4];
        size_t length = s5m2_stat_layout[unit].size;
        uint64_t pa, ram_size;
        hwaddr offset;
        uint8_t *ram;

        /* V3.7 enables both PAENs and uses bank A0 with packed rows. */
        if (!s->supplied[unit] || (ae[0] & 3) != 1 || (pw[0] & 3) != 1 ||
            ae[0x04 / 4] != s5m2_stat_layout[unit].ctrl ||
            ae[0x28 / 4] != s5m2_stat_layout[unit].rows ||
            ae[0x2c / 4] != s5m2_stat_layout[unit].cols || !(ae[0xc8 / 4] & 1) ||
            !(pw[0x04 / 4] & 1) || pw[0x10 / 4] != 1 || pw[0x18 / 4] ||
            pw[0x80 / 4] || pw[0x84 / 4] != 1) {
            continue;
        }
        pa = pw[0x40 / 4] | (uint64_t)pw[0x44 / 4] << 32;
        ram_size = memory_region_size(s->ram);
        if (pa < S5M2_RAM_BASE || ram_size < length ||
            pa - S5M2_RAM_BASE > ram_size - length) {
            continue;
        }
        offset = pa - S5M2_RAM_BASE;
        ram = memory_region_get_ram_ptr(s->ram);
        memcpy(ram + offset, s->bm + s5m2_stat_layout[unit].offset, length);
        memory_region_set_dirty(s->ram, offset, length);
        pw[0x20 / 4] |= 1;  /* PW finished, after the complete DMA. */
    }
    s5m2_stat_irq(s);
}

static void s5m2_stat_reset(void *opaque)
{
    S5M2Statistics *s = opaque;

    memset(s->regs, 0, sizeof(s->regs));
    s5m2_stat_irq(s);
}

static void s5m2_stat_init(S5M2Statistics *s, Object *owner, MemoryRegion *sysmem,
                           MemoryRegion *ram, qemu_irq irq)
{
    const char *inputs[] = { getenv("S5M2_STAT_BM0"), getenv("S5M2_STAT_BM1") };

    s->ram = ram;
    s->irq = irq;
    QEMU_BUILD_BUG_ON(ARRAY_SIZE(inputs) != ARRAY_SIZE(s5m2_stat_layout));
    for (unsigned i = 0; i < ARRAY_SIZE(inputs); i++) {
        if (inputs[i]) {
            FILE *file = fopen(inputs[i], "rb");
            unsigned len = s5m2_stat_layout[i].size;
            uint8_t *buffer = s->bm + s5m2_stat_layout[i].offset;

            if (!file || fread(buffer, 1, len, file) != len ||
                fgetc(file) != EOF || ferror(file)) {
                error_report("s5m2: STAT BM%u requires a %u-byte native %ux%u frame (%s)",
                             i, len, s5m2_stat_layout[i].cols, s5m2_stat_layout[i].rows, inputs[i]);
                exit(EXIT_FAILURE);
            }
            fclose(file);
            s->supplied[i] = true;
        }
    }
    memory_region_init_io(&s->mmio, owner, &s5m2_stat_ops, s, "s5m2.statistics", 0x1000);
    memory_region_add_subregion(sysmem, 0x16026000, &s->mmio);
    qemu_register_reset(s5m2_stat_reset, s);
}

#endif
