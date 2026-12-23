#ifndef HW_MIPS_H
#define HW_MIPS_H
/* Definitions for mips board emulation.  */

#include "qemu/units.h"

/* Kernels can be configured with 64KB pages */
#define INITRD_PAGE_SIZE (64 * KiB)

#include "system/memory.h"

/* bonito.c */
PCIBus *bonito_init(qemu_irq *pic);

/* rc4030.c */
typedef struct rc4030DMAState *rc4030_dma;
void rc4030_dma_read(void *dma, uint8_t *buf, int len);
void rc4030_dma_write(void *dma, uint8_t *buf, int len);

DeviceState *rc4030_init(rc4030_dma **dmas, IOMMUMemoryRegion **dma_mr);

/*
 * mips_int.c: whether the guest's code on @cs takes interrupts now, or waits
 * for one. From the vCPU's own thread, between two blocks (run_on_cpu()).
 */
bool cpu_mips_takes_irqs(CPUState *cs);

#endif
