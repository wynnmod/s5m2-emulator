/* Mechanical shutter GPIOs and the Milbeaut external interrupt inputs. */
#ifndef HW_ARM_S5M2_SHUTTER_H
#define HW_ARM_S5M2_SHUTTER_H

enum {
    SHUTTER_FRONT = 0,
    SHUTTER_REAR,
    SHUTTER_CAM,
    SHUTTER_INPUTS,
};

typedef struct S5M2ShutterExiu {
    MemoryRegion mmio;
    uint32_t mask, source, request, level, edge, pins, connected;
    qemu_irq irq[2];
    unsigned channel[2];
    unsigned inputs;
} S5M2ShutterExiu;

enum S5M2ShutterTravel {
    SHUTTER_LEAVE_HOME,
    SHUTTER_CHARGE_CURTAINS,
    SHUTTER_RETURN_HOME,
};

typedef struct S5M2Shutter {
    S5M2ShutterExiu exiu[2];
    QEMUTimer travel;
    uint16_t outputs[3];
    uint16_t positions;
    enum S5M2ShutterTravel stage;
    bool winding;
    bool rear_held;
    bool enabled;
} S5M2Shutter;

static const unsigned shutter_gpio_bits[SHUTTER_INPUTS] = { 13, 14, 2 };

static uint32_t s5m2_shutter_requests(const S5M2ShutterExiu *e)
{
    uint32_t asserted = ~(e->pins ^ e->level) & e->connected;
    return e->request | (asserted & ~e->edge);
}

static void s5m2_shutter_update_irqs(S5M2ShutterExiu *e)
{
    uint32_t active = s5m2_shutter_requests(e) & ~e->mask;

    for (unsigned i = 0; i < e->inputs; i++) {
        unsigned ch = e->channel[i];
        qemu_set_irq(e->irq[i], !!(active & (BIT(ch) | BIT(ch + 16))));
    }
}

static void s5m2_shutter_position(S5M2Shutter *s, unsigned input, bool high)
{
    S5M2ShutterExiu *e = &s->exiu[input == SHUTTER_CAM];
    unsigned ch = e->channel[input == SHUTTER_REAR];
    uint16_t bit = BIT(shutter_gpio_bits[input]);

    if (!!(s->positions & bit) == high) {
        return;
    }
    s->positions = high ? s->positions | bit : s->positions & ~bit;
    /* The two halves can be armed separately for opposite polarities. */
    for (unsigned n = ch; n < 32; n += 16) {
        e->pins = high ? e->pins | BIT(n) : e->pins & ~BIT(n);
        if ((e->edge & BIT(n)) && !!(e->level & BIT(n)) == high) {
            e->request |= BIT(n);
        }
    }
    s5m2_shutter_update_irqs(e);
}

static uint64_t s5m2_shutter_exiu_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2ShutterExiu *e = opaque;

    switch (off) {
    case 0x00: return e->mask;
    case 0x04: return e->source;
    case 0x08: return s5m2_shutter_requests(e);
    case 0x14: return e->level;
    case 0x18: return e->edge;
    default: return 0;
    }
}

static void s5m2_shutter_exiu_write(void *opaque, hwaddr off, uint64_t data,
                                     unsigned size)
{
    S5M2ShutterExiu *e = opaque;

    switch (off) {
    case 0x00: e->mask = data; break;
    case 0x04: e->source = data; break;
    case 0x10: e->request &= ~data; break;
    case 0x14: e->level = data; break;
    case 0x18: e->edge = data; break;
    default: return;
    }
    s5m2_shutter_update_irqs(e);
}

static const MemoryRegionOps s5m2_shutter_exiu_ops = {
    .read = s5m2_shutter_exiu_read,
    .write = s5m2_shutter_exiu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* Illustrative mechanical travel time. The firmware allows 80 ms for an edge. */
#define S5M2_SHUTTER_TRAVEL_NS (8 * SCALE_MS)

static void s5m2_shutter_travel(void *opaque)
{
    S5M2Shutter *s = opaque;

    switch (s->stage) {
    case SHUTTER_LEAVE_HOME:
        s5m2_shutter_position(s, SHUTTER_CAM, false);
        s->stage = SHUTTER_CHARGE_CURTAINS;
        break;
    case SHUTTER_CHARGE_CURTAINS:
        /* At the cocked position the front contact is high and the rear low. */
        s5m2_shutter_position(s, SHUTTER_FRONT, !!(s->outputs[1] & BIT(7)));
        s->rear_held = !!(s->outputs[1] & BIT(8));
        s5m2_shutter_position(s, SHUTTER_REAR, false);
        s->stage = SHUTTER_RETURN_HOME;
        break;
    case SHUTTER_RETURN_HOME:
        s5m2_shutter_position(s, SHUTTER_CAM, true);
        s->stage = SHUTTER_LEAVE_HOME;
        return;
    }
    timer_mod_ns(&s->travel, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                 S5M2_SHUTTER_TRAVEL_NS);
}

static void s5m2_shutter_gpio_write(S5M2Shutter *s, hwaddr off,
                                    uint64_t data, unsigned size)
{
    unsigned bank;
    uint16_t mask;
    bool winding;

    if (!s->enabled || size != 4) {
        return;
    }
    switch (off) {
    case 0x102c: bank = 0; break; /* GPIO163, motor input 1 */
    case 0x1038: bank = 1; break; /* GPIO212, motor input 2 */
    case 0x1060: bank = 2; break; /* GPIO382, motor enable */
    default: return;
    }
    /* Each high-half bit strobes the corresponding low-half output latch. */
    mask = data >> 16;
    s->outputs[bank] = (s->outputs[bank] & ~mask) | ((uint16_t)data & mask);
    if (bank == 1) {
        /* On release, the front opens and the rear closes across the gate. */
        if ((mask & BIT(7)) && !(data & BIT(7))) {
            s5m2_shutter_position(s, SHUTTER_FRONT, false);
        }
        if ((mask & BIT(8)) && !(data & BIT(8)) && s->rear_held) {
            s->rear_held = false;
            s5m2_shutter_position(s, SHUTTER_REAR, true);
        }
    }
    winding = (s->outputs[2] & BIT(14)) && (s->outputs[0] & BIT(3)) &&
              !(s->outputs[1] & BIT(4));
    if (s->winding != winding) {
        s->winding = winding;
        if (winding) {
            timer_mod_ns(&s->travel, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                         S5M2_SHUTTER_TRAVEL_NS);
        } else {
            timer_del(&s->travel);
        }
    }
}

static uint64_t s5m2_shutter_gpio_read(S5M2Shutter *s, hwaddr off,
                                       uint64_t data, unsigned size)
{
    uint32_t mask, value;

    if (!s->enabled || size != 4) {
        return data;
    }
    switch (off) {
    case 0x1020:
        mask = BIT(2) | BIT(13) | BIT(14);
        value = s->positions;
        break;
    case 0x102c:
        mask = BIT(3);
        value = s->outputs[0];
        break;
    case 0x1038:
        mask = BIT(4) | BIT(7) | BIT(8);
        value = s->outputs[1];
        break;
    case 0x1060:
        mask = BIT(2) | BIT(3) | BIT(14);
        value = s->outputs[2];
        break;
    default:
        return data;
    }
    return (data & ~(mask | (mask << 16))) | (value & mask);
}

static void s5m2_shutter_reset(void *opaque)
{
    S5M2Shutter *s = opaque;

    timer_del(&s->travel);
    memset(s->outputs, 0, sizeof(s->outputs));
    s->winding = false;
    s->rear_held = false;
    s->stage = SHUTTER_LEAVE_HOME;
    /* Stock shutter_device_driver recognizes this combination as home. */
    s->positions = BIT(shutter_gpio_bits[SHUTTER_CAM]);
    for (unsigned i = 0; i < ARRAY_SIZE(s->exiu); i++) {
        S5M2ShutterExiu *e = &s->exiu[i];
        e->mask = UINT32_MAX;
        e->source = e->request = e->level = e->edge = e->pins = 0;
        if (i == 1) {
            e->pins = e->connected;
        }
        s5m2_shutter_update_irqs(e);
    }
}

static void s5m2_shutter_init(S5M2Shutter *s, Object *owner,
                              MemoryRegion *sysmem, DeviceState *gic)
{
    static const hwaddr base[] = { 0x0c86f000, 0x0dff3000 };
    static const char *const name[] = { "s5m2.exiu-shutter", "s5m2.exiu-cam" };

    s->enabled = true;
    s->exiu[0].inputs = 2;
    s->exiu[0].channel[0] = 0;
    s->exiu[0].channel[1] = 1;
    s->exiu[0].irq[0] = qdev_get_gpio_in(gic, 91 - 32);
    s->exiu[0].irq[1] = qdev_get_gpio_in(gic, 92 - 32);
    s->exiu[1].inputs = 1;
    s->exiu[1].channel[0] = 8;
    s->exiu[1].irq[0] = qdev_get_gpio_in(gic, 404 - 32);
    timer_init_ns(&s->travel, QEMU_CLOCK_VIRTUAL, s5m2_shutter_travel, s);
    for (unsigned i = 0; i < ARRAY_SIZE(s->exiu); i++) {
        S5M2ShutterExiu *e = &s->exiu[i];
        for (unsigned j = 0; j < e->inputs; j++) {
            e->connected |= BIT(e->channel[j]) | BIT(e->channel[j] + 16);
        }
        memory_region_init_io(&s->exiu[i].mmio, owner, &s5m2_shutter_exiu_ops,
                              &s->exiu[i], name[i], 0x1c);
        memory_region_add_subregion_overlap(sysmem, base[i], &s->exiu[i].mmio, 100);
    }
    qemu_register_reset(s5m2_shutter_reset, s);
    s5m2_shutter_reset(s);
}

#endif
