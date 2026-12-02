/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_ARM_S5M2_LOADER1_CPU_H
#define HW_ARM_S5M2_LOADER1_CPU_H

#include "target/arm/arm-powerctl.h"

/*
 * The stock loader writes a vector here before enabling the other cores.
 * Starting a released core at this SRAM address is inferred. A running
 * camera also exposes the same vector at zero; its reset remap is unknown.
 */
#define S5M2_LOADER1_SECONDARY_VECTOR 0x08400000ULL

typedef struct S5M2Loader1CpuControl S5M2Loader1CpuControl;

typedef struct {
    MemoryRegion mr;
    S5M2Loader1CpuControl *control;
    unsigned index;
} S5M2Loader1CpuPort;

struct S5M2Loader1CpuControl {
    S5M2Loader1CpuPort ports[3];
    uint32_t released;
    uint32_t present;
};

enum {
    S5M2_CPU_RELEASE_STATUS,
    S5M2_CPU_RELEASE_SET,
    S5M2_CPU_RELEASE_CLEAR,
};

static uint64_t s5m2_loader1_cpu_read(void *opaque, hwaddr addr, unsigned size)
{
    S5M2Loader1CpuPort *port = opaque;

    return port->index == S5M2_CPU_RELEASE_STATUS ? port->control->released : 0;
}

static void s5m2_loader1_cpu_edge(CPUState *cs, run_on_cpu_data edge)
{
    ARMCPU *cpu = ARM_CPU(cs);

    if (edge.host_int) {
        cpu_reset(cs);  /* EL and PC come from architectural reset and RVBAR. */
        cpu->power_state = PSCI_ON;
        cs->halted = false;
    } else {
        cpu->power_state = PSCI_OFF;
        cs->halted = true;
        cs->exception_index = EXCP_HLT;
    }
}

static void s5m2_loader1_cpu_write(void *opaque, hwaddr addr, uint64_t value,
                                   unsigned size)
{
    S5M2Loader1CpuPort *port = opaque;
    S5M2Loader1CpuControl *s = port->control;
    uint32_t before = s->released;
    uint32_t bits = value & s->present;
    bool release = port->index == S5M2_CPU_RELEASE_SET;

    if (port->index == S5M2_CPU_RELEASE_STATUS) {
        return;
    }
    s->released = release ? before | bits : before & ~bits;
    for (unsigned affinity = 0; affinity < 4; affinity++) {
        if ((before ^ s->released) & BIT(affinity)) {
            CPUState *cpu = arm_get_cpu_by_id(affinity);

            /* Preserve assertion/release order even for consecutive writes. */
            async_run_on_cpu(cpu, s5m2_loader1_cpu_edge,
                             RUN_ON_CPU_HOST_INT(release));
        }
    }
}

static const MemoryRegionOps s5m2_loader1_cpu_ops = {
    .read = s5m2_loader1_cpu_read,
    .write = s5m2_loader1_cpu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void s5m2_loader1_cpu_reset(void *opaque)
{
    S5M2Loader1CpuControl *s = opaque;

    s->released = BIT(0);
}

static void s5m2_loader1_cpu_init(S5M2Loader1CpuControl *s, Object *owner,
                                  MemoryRegion *sysmem)
{
    static const struct {
        hwaddr addr;
        const char *name;
    } ports[] = {
        [S5M2_CPU_RELEASE_STATUS] = { 0x0d154044, "s5m2.cpu-release-status" },
        [S5M2_CPU_RELEASE_SET]    = { 0x0d154244, "s5m2.cpu-release-set" },
        [S5M2_CPU_RELEASE_CLEAR]  = { 0x0d154344, "s5m2.cpu-release-clear" },
    };

    /* In the loader profile CPU 0 has affinity 0 and is the sole boot CPU. */
    s->present = MAKE_64BIT_MASK(0, MIN(MACHINE(owner)->smp.cpus, 4));
    for (unsigned i = 0; i < ARRAY_SIZE(ports); i++) {
        S5M2Loader1CpuPort *port = &s->ports[i];

        port->control = s;
        port->index = i;
        memory_region_init_io(&port->mr, owner, &s5m2_loader1_cpu_ops, port,
                              ports[i].name, sizeof(uint32_t));
        memory_region_add_subregion_overlap(sysmem, ports[i].addr, &port->mr, 1);
    }
    qemu_register_reset(s5m2_loader1_cpu_reset, s);
}

#endif
