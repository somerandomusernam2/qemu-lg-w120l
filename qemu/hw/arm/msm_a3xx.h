#ifndef MSM_A3XX_H
#define MSM_A3XX_H
#include "exec/hwaddr.h"
#include "exec/memory.h"
#include "hw/irq.h"
uint32_t msm_regs_peek(uint32_t addr);
bool msm_a3xx_translate(uint32_t va, hwaddr *pa);
bool msm_iommu_walk(uint32_t ctx, uint32_t va, hwaddr *pa);
void msm_a3xx_init(MemoryRegion *sysmem, hwaddr base, qemu_irq irq,
                   void *ram_ptr, uint32_t ram_size);
#endif
