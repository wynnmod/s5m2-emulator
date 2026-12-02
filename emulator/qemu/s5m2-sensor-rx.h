/* Image-sensor PHY, SLVS-EC receivers and SEN.P2M channels. */
#ifndef HW_ARM_S5M2_SENSOR_RX_H
#define HW_ARM_S5M2_SENSOR_RX_H

#define S5M2_PHY_SIZE 0x300
#define S5M2_SLVS_SIZE 0x1000
#define S5M2_SLVS_STRIDE 0x400

typedef struct S5M2SensorRx {
    MemoryRegion phy_mmio;
    MemoryRegion rx_mmio;
    uint32_t phy[S5M2_PHY_SIZE / 4];
    uint32_t rx[S5M2_SLVS_SIZE / 4];
    void (*link_changed)(void *);
    void *link_opaque;
} S5M2SensorRx;

static void s5m2_sensor_rx_reset(void *opaque)
{
    S5M2SensorRx *s = opaque;

    memset(s->phy, 0, sizeof(s->phy));
    memset(s->rx, 0, sizeof(s->rx));
}

static uint64_t s5m2_sensor_config_read(void *opaque, hwaddr off, unsigned size)
{
    uint32_t *registers = opaque;

    return registers[off / 4];
}

/* IM_PRO_SEN_P2M_Get_Trg reads bits 1:0 from eight channels before PWCH. */
#define S5M2_P2M_STRIDE 0x100
typedef struct S5M2SensorP2M {
    MemoryRegion mmio;
    uint32_t regs[8 * S5M2_P2M_STRIDE / sizeof(uint32_t)];
} S5M2SensorP2M;

static void s5m2_sensor_p2m_reset(void *opaque)
{
    S5M2SensorP2M *s = opaque;

    memset(s->regs, 0, sizeof(s->regs));
    for (unsigned i = 0; i < ARRAY_SIZE(s->regs); i += S5M2_P2M_STRIDE / 4) {
        s->regs[i] = 2;
    }
}

static void s5m2_sensor_p2m_write(void *opaque, hwaddr off,
                                  uint64_t value, unsigned size)
{
    uint32_t *regs = opaque;
    unsigned reg = off % S5M2_P2M_STRIDE;

    if (reg == 0) {
        /* Start arms this channel. With no outstanding transfer, stop is idle. */
        regs[off / 4] = (value & 3) == 1 ? 1 : 2;
    } else if (reg <= 0x18 || (reg >= 0x50 && reg <= 0x78)) {
        /* V3.7 configures the stream here, including 64-bit fields at 68/70. */
        regs[off / 4] = value;
    }
}

static const MemoryRegionOps s5m2_sensor_p2m_ops = {
    .read = s5m2_sensor_config_read,
    .write = s5m2_sensor_p2m_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_create_sensor_p2m(S5M2SensorP2M *s, Object *owner,
                                   MemoryRegion *sysmem)
{
    memory_region_init_io(&s->mmio, owner, &s5m2_sensor_p2m_ops, s->regs,
                          "s5m2.sensor-p2m", sizeof(s->regs));
    memory_region_add_subregion(sysmem, 0x16006800, &s->mmio);
    qemu_register_reset(s5m2_sensor_p2m_reset, s);
}

static void s5m2_sensor_phy_write(void *opaque, hwaddr off, uint64_t value,
                                  unsigned size)
{
    uint32_t *regs = opaque;

    /* Each PHYIFCTL1 bank has three doublewords at a 32-byte stride. */
    if (off == 0 || (off >= 0x08 && off <= 0x3c) ||
        (off >= 0x40 && off < 0xc0 && off % 0x20 < 0x18) ||
        (off >= 0xc0 && off <= 0x11c) ||
        (off >= 0x1e0 && off <= 0x204) ||
        (off >= 0x220 && off < 0x260 && off % 0x20 < 0x18) ||
        (off >= 0x260 && off <= 0x278) || (off >= 0x280 && off <= 0x288) ||
        (off >= 0x2f0 && off <= 0x2f8)) {
        regs[off / 4] = value;
    }
}

/* In the observed IMX410 configuration receiver 0, stream 0 is wired
 * to the eight SLVS-EC data lanes. CTRL[15:14]=1 starts reception. */
static bool s5m2_slvs0_receiving(const S5M2SensorRx *s)
{
    return extract32(s->rx[0x104 / 4], 14, 2) == 1 &&
           (s->rx[0x138 / 4] & 0xff) == 0xff;
}

static uint64_t s5m2_slvs_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2SensorRx *s = opaque;

    return s->rx[off / 4];
}

static void s5m2_slvs_write(void *opaque, hwaddr off, uint64_t value,
                            unsigned size)
{
    S5M2SensorRx *s = opaque;
    uint32_t *regs = s->rx;
    bool receiving = s5m2_slvs0_receiving(s);
    unsigned block = (off % S5M2_SLVS_STRIDE) / 0x100;
    unsigned reg = off % 0x100;

    if (block == 3 || (!block && (reg == 0x10 || reg == 0x2c || reg > 0x30)) ||
        (block && (reg == 0x44 || reg == 0x48 || reg == 0x4c || reg > 0x50))) {
        return;
    }

    /* Physical, link and protocol error status are write-one-to-clear. */
    if ((!block && reg == 0x24) ||
        (block && (reg == 0x08 || reg == 0x10 || reg == 0x18 || reg == 0x1c))) {
        regs[off / 4] &= ~value;
    } else {
        regs[off / 4] = value;
    }
    if (s5m2_slvs0_receiving(s) != receiving) {
        s->link_changed(s->link_opaque);
    }
}

static const MemoryRegionOps s5m2_phy_ops = {
    .read = s5m2_sensor_config_read,
    .write = s5m2_sensor_phy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps s5m2_slvs_ops = {
    .read = s5m2_slvs_read,
    .write = s5m2_slvs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_create_sensor_rx(S5M2SensorRx *s, Object *owner,
                                  MemoryRegion *sysmem, void (*link_changed)(void *),
                                  void *link_opaque)
{
    s->link_changed = link_changed;
    s->link_opaque = link_opaque;
    memory_region_init_io(&s->phy_mmio, owner, &s5m2_phy_ops, s->phy,
                          "s5m2.sensor-phy", sizeof(s->phy));
    memory_region_init_io(&s->rx_mmio, owner, &s5m2_slvs_ops, s,
                          "s5m2.slvs-ec", sizeof(s->rx));
    memory_region_add_subregion(sysmem, 0x16000400, &s->phy_mmio);
    memory_region_add_subregion(sysmem, 0x16001400, &s->rx_mmio);
    qemu_register_reset(s5m2_sensor_rx_reset, s);
}

#endif
