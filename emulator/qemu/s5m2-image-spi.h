/* V3.7 ims_serial_drv uses SPI0 through Milbeaut HDMAC3 channel 0. */
#ifndef HW_ARM_S5M2_IMAGE_SPI_H
#define HW_ARM_S5M2_IMAGE_SPI_H

#define S5M2_IMAGE_SPI_BASE 0x0f000000
#define S5M2_IMAGE_DMA_BASE 0x0e130000
#define S5M2_IMAGE_SPI_TX_DONE BIT(4)
#define S5M2_IMAGE_DMA_END 5

typedef struct S5M2ImageSpi {
    MemoryRegion spi_mmio, dma_mmio, noc_mmio;
    MemoryRegion *ram;
    qemu_irq dma_irq, spi_irq;
    uint32_t spi[0x54 / 4];
    uint32_t dma[0x120 / 4];
    uint64_t noc[3];
    bool trace;
} S5M2ImageSpi;

static void s5m2_image_spi_irq(S5M2ImageSpi *s)
{
    uint32_t cb = s->dma[0x104 / 4];

    qemu_set_irq(s->spi_irq, !!(s->spi[0x20 / 4] & s->spi[0x24 / 4]));
    qemu_set_irq(s->dma_irq, (cb & BIT(19)) &&
                 extract32(cb, 16, 3) == S5M2_IMAGE_DMA_END);
}

static void s5m2_image_spi_try_dma(S5M2ImageSpi *s)
{
    uint32_t ca = s->dma[0x100 / 4], cb = s->dma[0x104 / 4];
    uint32_t src = s->dma[0x110 / 4];
    size_t bytes = ((ca & 0xffff) + 1) * 4;
    uint64_t pa, offset, ram_size;
    const uint8_t *data;

    /* SPI request 28, fixed TXDATA, incrementing 32-bit source, single beats. */
    if (!(s->dma[0] & BIT(31)) || !(ca & BIT(31)) ||
        extract32(ca, 24, 6) != 28 || extract32(ca, 16, 8) ||
        (cb & (BIT(25) | BIT(24) | (3u << 26))) != (BIT(24) | (2u << 26)) ||
        s->dma[0x118 / 4] != S5M2_IMAGE_SPI_BASE ||
        !(s->spi[0x3c / 4] & 1) || !(s->spi[0x0c / 4] & BIT(10)) ||
        (s->spi[0x18 / 4] & 15) != 1 ||
        (s->spi[0x10 / 4] & 0x1f08) != 0x1f08) {
        return;
    }

    /*
     * The V3.7 NoC driver at 0x10f93f110 assigns 64 MiB windows.
     * HDMAC3 ch0 is request slot 24, hence bus window (16+24)<<26.
     * Its read translation is programmed at 0x140d4710.
     */
    if ((src >> 26) != 40 || bytes > (1u << 26) - (src & 0x3ffffff)) {
        return;
    }
    pa = 0x400000000ULL + (s->noc[2] & 0x3fc000000ULL) + (src & 0x3ffffff);
    ram_size = memory_region_size(s->ram);
    if ((src & 3) || pa < S5M2_RAM_BASE || bytes > ram_size) {
        return;
    }
    offset = pa - S5M2_RAM_BASE;
    if (offset > ram_size - bytes) {
        return;
    }
    data = (const uint8_t *)memory_region_get_ram_ptr(s->ram) + offset;
    if (s->trace) {
        g_autofree char *digest = g_compute_checksum_for_data(G_CHECKSUM_SHA256,
                                                               data, bytes);
        info_report("s5m2: SPI0 CS0 TX %zu bytes sha256=%s", bytes, digest);
    }

    /* DIN is inhibited. Only the outgoing transfer and its IRQs are modeled. */
    s->dma[0x100 / 4] &= ~BIT(31);
    s->dma[0x104 / 4] = deposit32(cb, 16, 3, S5M2_IMAGE_DMA_END);
    s->spi[0x24 / 4] |= S5M2_IMAGE_SPI_TX_DONE;
    s5m2_image_spi_irq(s);
}

static uint64_t s5m2_image_spi_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2ImageSpi *s = opaque;
    uint32_t value = s->spi[off / 4];

    if ((off & ~3) == 0x14) {
        value = BIT(2) | BIT(5); /* Empty TX and RX FIFOs. */
    }
    return extract32(value, 8 * (off % 4), 8 * size);
}

static void s5m2_image_spi_write(void *opaque, hwaddr off, uint64_t data,
                                  unsigned size)
{
    S5M2ImageSpi *s = opaque;
    uint32_t *reg = &s->spi[off / 4];

    switch (off & ~3) {
    case 0x08: case 0x0c: case 0x10: case 0x18: case 0x1c: case 0x20:
    case 0x34: case 0x38: case 0x3c: case 0x4c:
        *reg = deposit32(*reg, 8 * (off % 4), 8 * size, data);
        break;
    case 0x28:
        s->spi[0x24 / 4] &= ~(data << (8 * (off % 4)));
        break;
    default:
        return;
    }
    s5m2_image_spi_try_dma(s);
    s5m2_image_spi_irq(s);
}

static uint64_t s5m2_image_dma_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2ImageSpi *s = opaque;

    return s->dma[off / 4];
}

static void s5m2_image_dma_write(void *opaque, hwaddr off, uint64_t data,
                                 unsigned size)
{
    S5M2ImageSpi *s = opaque;

    switch (off) {
    case 0: case 0x100: case 0x108: case 0x10c: case 0x110: case 0x118:
        s->dma[off / 4] = data;
        break;
    case 0x104:
        /* SS is a hardware stop code. The driver acknowledges by clearing it. */
        s->dma[off / 4] = data & (~(7u << 16) | s->dma[off / 4]);
        break;
    default:
        return;
    }
    s5m2_image_spi_try_dma(s);
    s5m2_image_spi_irq(s);
}

static uint64_t s5m2_image_noc_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2ImageSpi *s = opaque;

    return extract64(s->noc[off / 8], 8 * (off % 8), 8 * size);
}

static void s5m2_image_noc_write(void *opaque, hwaddr off, uint64_t data,
                                 unsigned size)
{
    S5M2ImageSpi *s = opaque;
    uint64_t *reg = &s->noc[off / 8];

    *reg = deposit64(*reg, 8 * (off % 8), 8 * size, data);
}

static const MemoryRegionOps s5m2_image_noc_ops = {
    .read = s5m2_image_noc_read,
    .write = s5m2_image_noc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
};

static const MemoryRegionOps s5m2_image_spi_ops = {
    .read = s5m2_image_spi_read,
    .write = s5m2_image_spi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static const MemoryRegionOps s5m2_image_dma_ops = {
    .read = s5m2_image_dma_read,
    .write = s5m2_image_dma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_image_spi_reset(void *opaque)
{
    S5M2ImageSpi *s = opaque;

    memset(s->spi, 0, sizeof(s->spi));
    memset(s->dma, 0, sizeof(s->dma));
    memset(s->noc, 0, sizeof(s->noc));
    s5m2_image_spi_irq(s);
}

static void s5m2_image_spi_init(S5M2ImageSpi *s, Object *owner,
                                MemoryRegion *sysmem, MemoryRegion *ram,
                                qemu_irq dma_irq, qemu_irq spi_irq)
{
    s->ram = ram;
    s->dma_irq = dma_irq;
    s->spi_irq = spi_irq;
    s->trace = getenv("S5M2_IMAGE_SPI_TRACE") != NULL;
    memory_region_init_io(&s->spi_mmio, owner, &s5m2_image_spi_ops, s,
                          "s5m2.image-spi", sizeof(s->spi));
    memory_region_init_io(&s->dma_mmio, owner, &s5m2_image_dma_ops, s,
                          "s5m2.image-hdmac3", sizeof(s->dma));
    memory_region_init_io(&s->noc_mmio, owner, &s5m2_image_noc_ops, s,
                          "s5m2.image-hdmac3-read-window", sizeof(s->noc));
    memory_region_add_subregion_overlap(sysmem, 0x140d4700, &s->noc_mmio, 1);
    memory_region_add_subregion_overlap(sysmem, S5M2_IMAGE_SPI_BASE,
                                        &s->spi_mmio, 1);
    memory_region_add_subregion_overlap(sysmem, S5M2_IMAGE_DMA_BASE,
                                        &s->dma_mmio, 1);
    qemu_register_reset(s5m2_image_spi_reset, s);
}

static void s5m2_image_spi_destroy(S5M2ImageSpi *s)
{
    if (s->ram) {
        qemu_unregister_reset(s5m2_image_spi_reset, s);
        qemu_free_irq(s->dma_irq);
        qemu_free_irq(s->spi_irq);
    }
}
#endif
