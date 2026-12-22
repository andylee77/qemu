/*
 * Ingenic HELIX video encoder and JPEG decoder (T10, T20, T21, T23, T30)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_INGENIC_HELIX_H
#define HW_MISC_INGENIC_HELIX_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "hw/misc/ingenic-isp.h"
#include "hw/misc/ingenic-enc-capture.h"
#include "hw/misc/ingenic-enc-tap.h"

#define TYPE_INGENIC_HELIX "ingenic-helix"
OBJECT_DECLARE_TYPE(IngenicHelixState, IngenicHelixClass, INGENIC_HELIX)

#define TYPE_INGENIC_T10_HELIX "ingenic-t10-helix"
#define TYPE_INGENIC_A1_HELIX "ingenic-a1-helix"
#define TYPE_INGENIC_T21_HELIX "ingenic-t21-helix"
#define TYPE_INGENIC_T30_HELIX "ingenic-t30-helix"    /* and the T20's */
#define TYPE_INGENIC_T41_HELIX "ingenic-t41-helix"    /* JPEG only */

#define INGENIC_HELIX_IOSIZE    0x100000

typedef struct IngenicHelixJob IngenicHelixJob;
typedef struct IngenicHelixLayout IngenicHelixLayout;

#define INGENIC_HELIX_CODERS    4

struct IngenicHelixClass {
    SysBusDeviceClass parent_class;
    const IngenicHelixLayout *layout;
};

struct IngenicHelixState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;

    uint32_t *regs;             /* the whole window, INGENIC_HELIX_IOSIZE */
    IngenicHelixJob *job;       /* in flight */
    QEMUBH *isp_bh;             /* it waits for the ISP's frame */
    IngenicIspState *isp;       /* whose channel 0 comes over IVDC */
    /* H.264 coders idle between jobs, by picture size: host state */
    struct IngenicAvpuH264 *coders[INGENIC_HELIX_CODERS];
    IngenicEncCapture capture;
    IngenicEncTap tap;
};

#endif /* HW_MISC_INGENIC_HELIX_H */
