/*
 * SigmaStar Infinity6C video encoder's host interface (Wave5 family)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The H.264 and HEVC encoder is a Chips&Media WAVE521 core running its own
 * firmware. The host talks to it through 32-bit registers at 0x1F34D000;
 * the firmware cannot run here, so this device answers the host protocol
 * in its place. This much answers the core's reset, its boot and the
 * register-path commands, so the driver brings the encoder up and the
 * MI layer creates its channels; pictures are not encoded:
 *
 *   0x004  VCPU_CUR_PC: 0 until the core is started, then moving
 *   0x020  FIO control: a write starts an indirect access (bit 16 a write
 *          of 0x024, else a read into 0x024); reads have bit 31 (ready)
 *   0x054  VPU_RESET_STATUS: reads 0, the reset done
 *   0x06C  VPU_REMAP_CORE_START: 1 starts the core
 *   0x070  VPU_BUSY_STATUS: the host sets it; each command clears it
 *   0x098  VPU_RET_VPU_CONFIG0, 0x09C CONFIG1: a camera's values
 *   0x100  COMMAND: runs the command at once: 0x108 (RET_SUCCESS) = 1,
 *          0x10C (RET_FAIL_REASON) = 0, 0x070 = 0, and for a query the
 *          values it returns
 *   0x1F4  command-ring read index: follows 0x1F8, the ring's doorbell,
 *          the slots taken and dropped
 *
 * The FIO bus-status registers (0x88F4 without a backbone, 0x8E14, 0x9E14
 * and 0xFE14 with one) read 0x3F, the bus idle: the driver waits on them
 * with no timeout. No interrupt is raised yet.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/misc/sstar-vpu.h"
#include "migration/vmstate.h"
#include "trace.h"

#define R(off)              ((off) / 4)

#define VCPU_CUR_PC         0x004
#define FIO_CTRL            0x020
#define FIO_DATA            0x024
#define VINT_CLEAR          0x03c
#define RESET_STATUS        0x054
#define REMAP_CORE_START    0x06c
#define BUSY_STATUS         0x070
#define RET_VPU_CONFIG0     0x098
#define RET_VPU_CONFIG1     0x09c
#define COMMAND             0x100
#define QUERY_OPTION        0x104
#define RET_SUCCESS         0x108
#define RET_FAIL_REASON     0x10c
#define RING_RD             0x1f4
#define RING_WR             0x1f8

#define FIO_READY           BIT(31)
#define FIO_WRITE           BIT(16)
#define FIO_BUS_IDLE        0x3f

#define CMD_INIT_VPU        0x0001
#define CMD_QUERY           0x4000

#define Q_GET_VPU_INFO      0x00
#define Q_GET_SEQ_INFO      0x40

static bool vpu_fio_status(uint32_t addr)
{
    return addr == 0x88f4 || addr == 0x8e14 || addr == 0x9e14 ||
           addr == 0xfe14;
}

static uint32_t vpu_fio_read(SStarVpuState *s, uint32_t addr)
{
    if (vpu_fio_status(addr)) {
        return FIO_BUS_IDLE;
    }
    for (int i = 0; i < SSTAR_VPU_NUM_FIO; i++) {
        if (s->fio_addr[i] == addr) {
            return s->fio_data[i];
        }
    }
    return 0;
}

static void vpu_fio_write(SStarVpuState *s, uint32_t addr, uint32_t data)
{
    int free = -1;

    for (int i = 0; i < SSTAR_VPU_NUM_FIO; i++) {
        if (s->fio_addr[i] == addr) {
            s->fio_data[i] = data;
            return;
        }
        if (free < 0 && !s->fio_addr[i] && !s->fio_data[i]) {
            free = i;
        }
    }
    if (free >= 0) {
        s->fio_addr[free] = addr;
        s->fio_data[free] = data;
    }
}

static void vpu_query(SStarVpuState *s, uint32_t option)
{
    uint32_t *r = s->regs;

    switch (option) {
    case Q_GET_VPU_INFO:
        /* not confirmed on silicon: every value of the core's identity */
        r[R(0x118)] = 0x00010000;   /* firmware version */
        r[R(0x11c)] = 0x57353231;   /* name, "W521" */
        r[R(0x120)] = 0x00005210;   /* product version */
        r[R(0x124)] = 0;            /* def0 */
        r[R(0x128)] = BIT(1);       /* def1: the AVC encoder */
        r[R(0x12c)] = 0;            /* feature */
        r[R(0x130)] = 0x20241203;   /* date */
        r[R(0x134)] = 0x00028e20;   /* revision */
        r[R(0x138)] = 0;            /* type */
        r[R(0x140)] = 0;            /* customer id */
        break;
    case Q_GET_SEQ_INFO:
        /* not confirmed on silicon: the buffer counts and sizes */
        r[R(0x1dc)] = 1;            /* the sequence is good */
        r[R(0x11c)] = 2;            /* frame buffers needed */
        r[R(0x120)] = 1;            /* source buffers at least */
        r[R(0x16c)] = 0;
        r[R(0x1b0)] = 0x10000;      /* VLC buffer */
        r[R(0x1b4)] = 0x10000;      /* parameter buffer */
        break;
    }
}

static void vpu_command(SStarVpuState *s, uint32_t cmd)
{
    trace_sstar_vpu_command(cmd, s->regs[R(QUERY_OPTION)]);
    if (cmd == CMD_QUERY) {
        vpu_query(s, s->regs[R(QUERY_OPTION)]);
    }
    s->regs[R(RET_SUCCESS)] = 1;
    s->regs[R(RET_FAIL_REASON)] = 0;
    s->regs[R(BUSY_STATUS)] = 0;
}

static uint64_t vpu_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarVpuState *s = SSTAR_VPU(opaque);

    switch (addr) {
    case VCPU_CUR_PC:
        if (s->pc) {
            s->pc = 0x1000 + ((s->pc + 0x2468) & 0xfffe);
        }
        return s->pc;
    case FIO_CTRL:
        return s->regs[R(addr)] | FIO_READY;
    case RESET_STATUS:
        return 0;
    }
    return s->regs[R(addr)];
}

static void vpu_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    SStarVpuState *s = SSTAR_VPU(opaque);

    s->regs[R(addr)] = value;
    switch (addr) {
    case FIO_CTRL:
        if (value & FIO_WRITE) {
            vpu_fio_write(s, value & 0xffff, s->regs[R(FIO_DATA)]);
        } else {
            s->regs[R(FIO_DATA)] = vpu_fio_read(s, value & 0xffff);
        }
        break;
    case VINT_CLEAR:
        qemu_irq_lower(s->irq);
        break;
    case REMAP_CORE_START:
        if (value & 1) {
            s->pc = 0x1000;
        }
        break;
    case COMMAND:
        vpu_command(s, value);
        if (value == CMD_INIT_VPU && !s->pc) {
            s->pc = 0x1000;
        }
        break;
    case RING_WR:
        /* The slots are taken at once and dropped: no picture yet */
        trace_sstar_vpu_ring(value);
        s->regs[R(RING_RD)] = value;
        break;
    }
}

static const MemoryRegionOps vpu_ops = {
    .read = vpu_read,
    .write = vpu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void vpu_reset_hold(Object *obj, ResetType type)
{
    SStarVpuState *s = SSTAR_VPU(obj);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->fio_addr, 0, sizeof(s->fio_addr));
    memset(s->fio_data, 0, sizeof(s->fio_data));
    s->pc = 0;
    s->regs[R(RET_VPU_CONFIG0)] = 0x004f0908;
    s->regs[R(RET_VPU_CONFIG1)] = 0xc8e18003;
}

static void vpu_reset_exit(Object *obj, ResetType type)
{
    qemu_irq_lower(SSTAR_VPU(obj)->irq);
}

static void vpu_init(Object *obj)
{
    SStarVpuState *s = SSTAR_VPU(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &vpu_ops, s, TYPE_SSTAR_VPU,
                          SSTAR_VPU_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static const VMStateDescription vmstate_sstar_vpu = {
    .name = TYPE_SSTAR_VPU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, SStarVpuState, SSTAR_VPU_IOSIZE / 4),
        VMSTATE_UINT32_ARRAY(fio_addr, SStarVpuState, SSTAR_VPU_NUM_FIO),
        VMSTATE_UINT32_ARRAY(fio_data, SStarVpuState, SSTAR_VPU_NUM_FIO),
        VMSTATE_UINT32(pc, SStarVpuState),
        VMSTATE_END_OF_LIST()
    }
};

static void vpu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->vmsd = &vmstate_sstar_vpu;
    rc->phases.hold = vpu_reset_hold;
    rc->phases.exit = vpu_reset_exit;
}

static const TypeInfo vpu_type_info = {
    .name = TYPE_SSTAR_VPU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarVpuState),
    .instance_init = vpu_init,
    .class_init = vpu_class_init,
};

static void vpu_register_types(void)
{
    type_register_static(&vpu_type_info);
}

type_init(vpu_register_types)
