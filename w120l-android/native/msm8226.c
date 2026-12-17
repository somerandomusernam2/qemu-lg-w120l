/*
 * Qualcomm MSM8226/MSM8926 "w2revb" (LG Watch W120L) machine model.
 *
 * Boots the stock Linux 3.4 MSM kernel from the original firmware.
 *
 * Models:
 *   - Cortex-A7 (1 cpu to start), 512MB DDR at 0x0
 *   - QGIC2 (GICv2) at 0xf9000000 / 0xf9002000, ARM generic timer PPIs
 *   - msm_serial_hsl UART (UARTDM v1.4 "lsuart") at 0xf991f000
 *   - TrustZone SCM stub (monitor-mode SMC handler -> MMIO service)
 *   - sparse, tracing register file for all other SoC MMIO (0xf8000000+)
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "cpu.h"
#include "target/arm/arm-powerctl.h"
#include "hw/sysbus.h"
#include "hw/boards.h"
#include "hw/arm/boot.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "qemu/error-report.h"
#include "hw/char/serial.h"
#include "chardev/char-fe.h"
#include "sysemu/sysemu.h"
#include "sysemu/reset.h"
#include "exec/address-spaces.h"
#include "hw/loader.h"
#include "msm_a3xx.h"
#include "ui/console.h"
#include "ui/input.h"
#include "exec/address-spaces.h"
#include "exec/memory.h"
#include "exec/memop.h"
#include "qemu/timer.h"
#include "qemu/host-utils.h"
#include "hw/sd/sd.h"
#include "sysemu/blockdev.h"
#include "sysemu/block-backend.h"

#define MSM_RAM_BASE      0x00000000
#define MSM_RAM_SIZE      (512 * MiB)
#define MSM_SOC_BASE      0xf8000000
#define MSM_SOC_SIZE      0x07fffff0
#define MSM_GIC_DIST      0xf9000000
#define MSM_GIC_CPU       0xf9002000
#define MSM_UART0         0xf991f000
#define MSM_TZ_ROM        0xf8f00000
#define MSM_TZ_SVC        0xf8ff0000

#define MSM_NUM_SPI       256
#define MSM_GIC_INTERNAL  32

/* ------------------------------------------------------------------ */
/* Generic tracing register file                                       */
/* ------------------------------------------------------------------ */

#define TYPE_MSM_REGS "msm-soc-regs"
OBJECT_DECLARE_SIMPLE_TYPE(MsmRegsState, MSM_REGS)

struct MsmRegsState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    GHashTable *regs;     /* word address -> value */
    GHashTable *seen;     /* "first access" tracker */
    hwaddr last_addr;
    uint64_t same_count;
    bool trace;
    GHashTable *written;      /* addresses the guest has written */
    GHashTable *learned;      /* addr -> poll behaviour (LEARN_*) */
};

enum { LEARN_PLLSTAT = 1, LEARN_BRANCH, LEARN_RCGCMD };

static bool msm_clock_region(hwaddr a)
{
    return (a >= 0xfc400000 && a < 0xfc500000) ||   /* GCC  */
           (a >= 0xfd8c0000 && a < 0xfd900000) ||   /* MMCC */
           (a >= 0xf9011000 && a < 0xf9012000);     /* APCS (A7 PLL/clk) */
}

static struct MsmRegsState *g_regs_dev;

static uint32_t guest_pc(void)
{
    if (!current_cpu) {
        return 0;
    }
    return ARM_CPU(current_cpu)->env.regs[15];
}

static bool msm_mdss_read(hwaddr addr, uint32_t *val);
static bool msm_mdss_write(hwaddr addr, uint32_t val);

/* Status bits that real hardware clears/sets by itself (reset-done, lock...) */
static const struct { uint32_t addr, clr, set; } msm_poll_fixups[] = {
    { 0xf9824000, 0x80, 0 },   /* sdhci-msm CORE_POWER: SW_RST self-clears */
    { 0xfd922ac0, 0, 0x1 },    /* DSI PLL lock status */
    { 0xfdd00004, 0, 0x202 },  /* OCMEM HW profile */
    { 0xfda64020, 0, 0x00000020 },   /* IOMMU @fda64000 IDR0: 32 SMRs */
    { 0xfda64024, 0, 0x00000008 },   /* IDR1: 8 context banks */
    { 0xfd928020, 0, 0x00000020 },   /* IOMMU @fd928000 IDR0: 32 SMRs */
    { 0xfd928024, 0, 0x00000008 },   /* IDR1: 8 context banks */
    { 0xfdc84020, 0, 0x00000020 },   /* IOMMU @fdc84000 IDR0: 32 SMRs */
    { 0xfdc84024, 0, 0x00000008 },   /* IDR1: 8 context banks */
    { 0xfdb10020, 0, 0x00000020 },   /* IOMMU @fdb10000 IDR0: 32 SMRs */
    { 0xfdb10024, 0, 0x00000008 },   /* IDR1: 8 context banks */
    { 0xfda44020, 0, 0x00000020 },   /* IOMMU @fda44000 IDR0: 32 SMRs */
    { 0xfda44024, 0, 0x00000008 },   /* IDR1: 8 context banks */
    { 0xf9bc4020, 0, 0x00000020 },   /* IOMMU @f9bc4000 IDR0: 32 SMRs */
    { 0xf9bc4024, 0, 0x00000008 },   /* IDR1: 8 context banks */
    { 0xfdee4020, 0, 0x00000020 },   /* IOMMU @fdee4000 IDR0: 32 SMRs */
    { 0xfdee4024, 0, 0x00000008 },   /* IDR1: 8 context banks */
    { 0xfe054020, 0, 0x00000020 },   /* IOMMU @fe054000 IDR0: 32 SMRs */
    { 0xfe054024, 0, 0x00000008 },   /* IDR1: 8 context banks */
    { 0xfe064020, 0, 0x00000020 },   /* IOMMU @fe064000 IDR0: 32 SMRs */
    { 0xfe064024, 0, 0x00000008 },   /* IDR1: 8 context banks */
    { 0xfdfb6020, 0, 0x00000020 },   /* IOMMU @fdfb6000 IDR0: 32 SMRs */
    { 0xfdfb6024, 0, 0x00000008 },   /* IDR1: 8 context banks */

    { 0xf9864000, 0x80, 0 },
    { 0xf98a4000, 0x80, 0 },
    { 0xfda66000, 0, 0x8 },   /* IOMMU @fda64000 MICRO_MMU_CTRL.IDLE */
    { 0xfd92a000, 0, 0x8 },   /* IOMMU @fd928000 MICRO_MMU_CTRL.IDLE */
    { 0xfdc86000, 0, 0x8 },   /* IOMMU @fdc84000 MICRO_MMU_CTRL.IDLE */
    { 0xfdb12000, 0, 0x8 },   /* IOMMU @fdb10000 MICRO_MMU_CTRL.IDLE */
    { 0xfda46000, 0, 0x8 },   /* IOMMU @fda44000 MICRO_MMU_CTRL.IDLE */
    { 0xf9bc6000, 0, 0x8 },   /* IOMMU @f9bc4000 MICRO_MMU_CTRL.IDLE */
    { 0xfdee6000, 0, 0x8 },   /* IOMMU @fdee4000 MICRO_MMU_CTRL.IDLE */
    { 0xfe056000, 0, 0x8 },   /* IOMMU @fe054000 MICRO_MMU_CTRL.IDLE */
    { 0xfe066000, 0, 0x8 },   /* IOMMU @fe064000 MICRO_MMU_CTRL.IDLE */
    { 0xfdfb8000, 0, 0x8 },   /* IOMMU @fdfb6000 MICRO_MMU_CTRL.IDLE */
};

static uint32_t g_smp_cpus = 1;

static uint64_t msm_regs_read(void *opaque, hwaddr off, unsigned size)
{
    MsmRegsState *s = opaque;
    hwaddr addr = MSM_SOC_BASE + off;
    gpointer v = NULL;
    uint32_t val = 0;

    if ((addr & ~3u) == 0xf9011030) {
        return g_smp_cpus;
    }
    if (msm_mdss_read(addr & ~3u, &val)) {
        return size < 4 ? (val >> ((addr & 3) * 8)) & ((1u << (size * 8)) - 1) : val;
    }

    if (g_hash_table_lookup_extended(s->regs, GUINT_TO_POINTER(addr & ~3u),
                                     NULL, &v)) {
        val = GPOINTER_TO_UINT(v);
    }
    {
        unsigned k;
        for (k = 0; k < ARRAY_SIZE(msm_poll_fixups); k++) {
            if (msm_poll_fixups[k].addr == (addr & ~3u)) {
                val = (val & ~msm_poll_fixups[k].clr) | msm_poll_fixups[k].set;
            }
        }
    }
    {
        gpointer lt = g_hash_table_lookup(s->learned, GUINT_TO_POINTER(addr & ~3u));
        switch (GPOINTER_TO_UINT(lt)) {
        case LEARN_PLLSTAT: val |= (1u << 17) | (1u << 16); break;
        case LEARN_BRANCH:  val = (val & ~(1u << 31)) | ((val & 1) ? 0 : (1u << 31)); break;
        case LEARN_RCGCMD:  val &= ~1u; break;
        }
    }
    val >>= (addr & 3) * 8;
    if (size < 4) {
        val &= (1u << (size * 8)) - 1;
    }

    if (addr == s->last_addr) {
        if (s->same_count == 2 && msm_clock_region(addr) &&
            !g_hash_table_contains(s->learned, GUINT_TO_POINTER(addr & ~3u))) {
            unsigned kind;
            uint32_t raw = val;
            if (!g_hash_table_contains(s->written, GUINT_TO_POINTER(addr & ~3u))) {
                kind = LEARN_PLLSTAT;
            } else if (raw & 1) {
                kind = LEARN_RCGCMD;
            } else {
                kind = LEARN_BRANCH;
            }
            g_hash_table_insert(s->learned, GUINT_TO_POINTER(addr & ~3u),
                                GUINT_TO_POINTER(kind));
            if (s->trace) {
                fprintf(stderr, "[msm] learned poll %08lx kind=%u raw=%08x pc=%08x\n",
                        (unsigned long)addr, kind, raw, guest_pc());
            }
        }
        if (++s->same_count == 100000) {
            fprintf(stderr, "[msm] STUCK POLL? read %08lx = %08x pc=%08x\n",
                    (unsigned long)addr, val, guest_pc());
        }
    } else {
        s->last_addr = addr;
        s->same_count = 0;
    }

    if (s->trace &&
        !g_hash_table_contains(s->seen, GUINT_TO_POINTER((addr & ~3u) | 0))) {
        g_hash_table_add(s->seen, GUINT_TO_POINTER(addr & ~3u));
        fprintf(stderr, "[msm] R%u %08lx = %08x pc=%08x\n", size,
                (unsigned long)addr, val, guest_pc());
    }
    return val;
}

static ARMCPU *msm_cpus[4];
static uint32_t g_sec_boot_addr;
static uint32_t g_sec_boot_flags;
static bool g_cpu_started[4] = { true, false, false, false };

static void msm_set_mvbar_work(CPUState *cs, run_on_cpu_data data)
{
    ARM_CPU(cs)->env.cp15.mvbar = MSM_TZ_ROM;
}

static void msm_wake_secondary(int cpu_idx)
{
    if (cpu_idx < 1 || cpu_idx >= 4 || !msm_cpus[cpu_idx] || g_cpu_started[cpu_idx]) {
        return;
    }
    if (!g_sec_boot_addr) {
        return;
    }
    g_cpu_started[cpu_idx] = true;
    arm_set_cpu_on(cpu_idx, g_sec_boot_addr, 0, 1, false);
    async_run_on_cpu(CPU(msm_cpus[cpu_idx]), msm_set_mvbar_work, RUN_ON_CPU_NULL);
    if (getenv("MSM_TRACE")) {
        fprintf(stderr, "[smp] woke CPU%d at %08x\n", cpu_idx, g_sec_boot_addr);
    }
}

static void msm_subsys_signal_online(uint32_t remote_pid);

static void msm_regs_write(void *opaque, hwaddr off, uint64_t val,
                           unsigned size)
{
    MsmRegsState *s = opaque;
    hwaddr addr = MSM_SOC_BASE + off;
    uint32_t cur = 0, mask, shift = (addr & 3) * 8;
    gpointer v = NULL;

    if (size == 4 && msm_mdss_write(addr, (uint32_t)val)) {
        return;
    }

    if (g_hash_table_lookup_extended(s->regs, GUINT_TO_POINTER(addr & ~3u),
                                     NULL, &v)) {
        cur = GPOINTER_TO_UINT(v);
    }
    mask = (size >= 4) ? 0xffffffffu : ((1u << (size * 8)) - 1) << shift;
    cur = (cur & ~mask) | (((uint32_t)val << shift) & mask);
    g_hash_table_insert(s->regs, GUINT_TO_POINTER(addr & ~3u),
                        GUINT_TO_POINTER(cur));
    g_hash_table_add(s->written, GUINT_TO_POINTER(addr & ~3u));
    s->same_count = 0;
    if (s->trace) {
        fprintf(stderr, "[msm] W%u %08lx <- %08x pc=%08x\n", size,
                (unsigned long)addr, (uint32_t)val, guest_pc());
    }
    /* MSM8226 APCS_CPU_PWR_CTL: CPU1=0xf9098004, CPU2=0xf90a8004, CPU3=0xf90b8004.
     * Kernel writes bit 7 (0x80 CORE_PWRD_UP) as the final step of cortex_a7_release_secondary. */
    if ((addr == 0xf9098004 || addr == 0xf90a8004 || addr == 0xf90b8004) && (cur & 0x80)) {
        int cpu_idx = (int)((addr - 0xf9088004) >> 16);
        msm_wake_secondary(cpu_idx);
    }
    /* LPASS QDSP6SS_RESET (0xfe200014): bit 0 (CORE_ARES) cleared -> ADSP brought out of reset */
    if (addr == 0xfe200014 && (cur & 1u) == 0) {
        msm_subsys_signal_online(2);
    }
}

static const MemoryRegionOps msm_regs_ops = {
    .read = msm_regs_read,
    .write = msm_regs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

uint32_t msm_regs_peek(uint32_t addr)
{
    gpointer v = NULL;

    if (g_regs_dev && g_hash_table_lookup_extended(g_regs_dev->regs,
            GUINT_TO_POINTER(addr & ~3u), NULL, &v)) {
        return GPOINTER_TO_UINT(v);
    }
    return 0;
}

static void msm_regs_realize(DeviceState *dev, Error **errp)
{
    MsmRegsState *s = MSM_REGS(dev);
    g_regs_dev = s;
    s->regs = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->seen = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->written = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->learned = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->trace = getenv("MSM_TRACE") != NULL;
    memory_region_init_io(&s->iomem, OBJECT(dev), &msm_regs_ops, s,
                          "msm-soc-regs", MSM_SOC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
}

static void msm_regs_class_init(ObjectClass *oc, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    dc->realize = msm_regs_realize;
}

static const TypeInfo msm_regs_info = {
    .name = TYPE_MSM_REGS,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(MsmRegsState),
    .class_init = msm_regs_class_init,
};

/* ------------------------------------------------------------------ */
/* msm_serial_hsl UARTDM v1.4                                          */
/* ------------------------------------------------------------------ */

#define TYPE_MSM_HSL_UART "msm-hsl-uart"
OBJECT_DECLARE_SIMPLE_TYPE(MsmUartState, MSM_HSL_UART)

#define UARTDM_MR1    0x00
#define UARTDM_MR2    0x04
#define UARTDM_CSR    0xa0
#define UARTDM_SR     0xa4
#define UARTDM_CR     0xa8
#define UARTDM_MISR   0xac
#define UARTDM_IMR    0xb0
#define UARTDM_ISR    0xb4
#define UARTDM_IPR    0x18
#define UARTDM_TFWR   0x1c
#define UARTDM_RFWR   0x20
#define UARTDM_HCR    0x24
#define UARTDM_DMRX   0x34
#define UARTDM_IRDA   0x38
#define UARTDM_DMEN   0x3c
#define UARTDM_NCF_TX 0x40
#define UARTDM_BADR   0x44
#define UARTDM_TXFS   0x4c
#define UARTDM_RXFS   0x50
#define UARTDM_TF     0x100
#define UARTDM_RF     0x140
#define ISR_TXLEV     (1 << 0)
#define ISR_RXSTALE   (1 << 3)
#define UARTDM_RXSNAP 0xbc

#define SR_RXRDY   (1 << 0)
#define SR_RXFULL  (1 << 1)
#define SR_TXRDY   (1 << 2)
#define SR_TXEMT   (1 << 3)

struct MsmUartState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    CharBackend chr;
    qemu_irq irq;
    uint32_t regs[0x400 / 4];
    uint32_t ncf_tx;
    uint32_t imr, isr;
    bool trace;
    uint8_t rx[512];
    uint32_t rx_len, snap;
    bool stale_en, stale_pending;
};

static void msm_uart_update(MsmUartState *s)
{
    qemu_set_irq(s->irq, ((ISR_TXLEV | (s->stale_pending ? ISR_RXSTALE : 0)) & s->imr) != 0);
}

static uint64_t msm_uart_read(void *opaque, hwaddr off, unsigned size)
{
    MsmUartState *s = opaque;

    switch (off) {
    case UARTDM_SR:
        return SR_TXRDY | SR_TXEMT | (s->rx_len ? SR_RXRDY : 0);
    case UARTDM_ISR:
        return ISR_TXLEV | (s->stale_pending ? ISR_RXSTALE : 0);
    case UARTDM_MISR:
        return (ISR_TXLEV | (s->stale_pending ? ISR_RXSTALE : 0)) & s->imr;
    case UARTDM_RXSNAP:
        if (getenv("MSM_TRACE")) { fprintf(stderr, "[uart] RXSNAP read=%u\n", s->snap); }
        return s->snap;
    case UARTDM_TXFS:
    case UARTDM_RXFS:
        return 0;
    case UARTDM_RF: {
        uint32_t v = 0, n = MIN(4, s->rx_len), i;
        if (getenv("MSM_TRACE")) { fprintf(stderr, "[uart] RF read rx_len=%u\n", s->rx_len); }
        for (i = 0; i < n; i++) {
            v |= (uint32_t)s->rx[i] << (8 * i);
        }
        memmove(s->rx, s->rx + n, s->rx_len - n);
        s->rx_len -= n;
        return v;
    }
    default:
        return s->regs[(off & 0x3ff) / 4];
    }
}

static void msm_uart_putc(MsmUartState *s, uint8_t c)
{
    qemu_chr_fe_write_all(&s->chr, &c, 1);
}

static void msm_uart_write(void *opaque, hwaddr off, uint64_t val,
                           unsigned size)
{
    MsmUartState *s = opaque;
    static int ntrace;

    if (getenv("MSM_TRACE") && ((off == UARTDM_IMR || off == UARTDM_CR || off == UARTDM_DMRX) ? ntrace++ < 400 : false)) {
        fprintf(stderr, "[uart] W%u %03lx <- %08x\n", size, (unsigned long)off,
                (uint32_t)val);
    }
    switch (off) {
    case UARTDM_NCF_TX:
        s->ncf_tx = val;
        break;
    case UARTDM_TF: {
        unsigned n = 4, i;
        if (s->ncf_tx) {
            n = MIN(4, s->ncf_tx);
            s->ncf_tx -= n;
        } else if (size == 1) {
            n = 1;
        }
        for (i = 0; i < n; i++) {
            msm_uart_putc(s, (val >> (8 * i)) & 0xff);
        }
        break;
    }
    case UARTDM_IMR:
        s->imr = val;
        msm_uart_update(s);
        break;
    case UARTDM_CR:
        if ((val & 0xff) == 0x80) {            /* reset stale interrupt */
            s->stale_pending = false;
        } else if ((val & 0xf00) == 0x500) {   /* enable stale event */
            s->stale_en = true;
            if (s->rx_len) {
                s->snap = s->rx_len;
                s->stale_pending = true;
            }
        }
        msm_uart_update(s);
        break;
    case UARTDM_DMRX:
        s->snap = 0;
        break;
    default:
        s->regs[(off & 0x3ff) / 4] = val;
        break;
    }
}

static const MemoryRegionOps msm_uart_ops = {
    .read = msm_uart_read,
    .write = msm_uart_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static int msm_uart_can_rx(void *opaque)
{
    MsmUartState *s = opaque;
    return sizeof(s->rx) - s->rx_len;
}

static void msm_uart_rx(void *opaque, const uint8_t *buf, int size)
{
    MsmUartState *s = opaque;
    int i;

    if (getenv("MSM_TRACE")) {
        fprintf(stderr, "[uart] RX %d bytes stale_en=%d imr=%x\n", size, s->stale_en, s->imr);
    }
    for (i = 0; i < size && s->rx_len < sizeof(s->rx); i++) {
        s->rx[s->rx_len++] = buf[i];
    }
    if (s->stale_en) {
        s->snap = s->rx_len;
        s->stale_pending = true;
        msm_uart_update(s);
    }
}

static Property msm_uart_props[] = {
    DEFINE_PROP_CHR("chardev", MsmUartState, chr),
    DEFINE_PROP_END_OF_LIST(),
};

static void msm_uart_realize(DeviceState *dev, Error **errp)
{
    MsmUartState *s = MSM_HSL_UART(dev);
    memory_region_init_io(&s->iomem, OBJECT(dev), &msm_uart_ops, s,
                          "msm-hsl-uart", 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    qemu_chr_fe_set_handlers(&s->chr, msm_uart_can_rx, msm_uart_rx, NULL, NULL,
                             s, NULL, true);
}

static void msm_uart_class_init(ObjectClass *oc, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    dc->realize = msm_uart_realize;
    device_class_set_props(dc, msm_uart_props);
}

static const TypeInfo msm_uart_info = {
    .name = TYPE_MSM_HSL_UART,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(MsmUartState),
    .class_init = msm_uart_class_init,
};


/* ------------------------------------------------------------------ */
/* SMEM (shared memory with modem / RPM), normally set up by SBL       */
/* ------------------------------------------------------------------ */

#define MSM_SMEM_BASE   0x0fa00000
#define MSM_SMEM_SIZE   0x00100000
#define SMEM_HEAP_INFO  0xc0
#define SMEM_TOC        0xd0
#define SMEM_NUM_ITEMS  512
#define SMEM_HEAP_START (SMEM_TOC + SMEM_NUM_ITEMS * 16)

#define TYPE_MSM_SMEM "msm-smem"
OBJECT_DECLARE_SIMPLE_TYPE(MsmSmemState, MSM_SMEM)

struct MsmSmemState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint8_t *mem;
    uint32_t heap_next;
    bool trace;
    uint8_t seen[SMEM_NUM_ITEMS];
    qemu_irq rpm_irq;
    uint8_t rxbuf[4096];
    uint32_t rxlen;
};

static MsmSmemState *g_smem;

#define RPM_CID        0
#define RPM_INFO_ITEM  (14 + RPM_CID)
#define RPM_FIFO_ITEM  (338 + RPM_CID)
#define RPM_FIFO_SIZE  0x2000
#define SMD_SS_CLOSED   0
#define SMD_SS_OPENING  1
#define SMD_SS_OPENED   2
#define SMD_SS_CLOSING  4

static inline uint32_t smem_rd(MsmSmemState *s, uint32_t off)
{
    return ldl_le_p(s->mem + off);
}
static inline void smem_wr(MsmSmemState *s, uint32_t off, uint32_t v)
{
    stl_le_p(s->mem + off, v);
}

/* Allocate an item in the shared heap; returns its offset */
static uint32_t msm_smem_alloc_item(MsmSmemState *s, unsigned id,
                                    uint32_t size)
{
    /* Linux also allocates SMEM objects. Its SMSM state and interrupt
     * masks can occupy the next free offset before the ADSP boots. */
    uint32_t shared_next = smem_rd(s, SMEM_HEAP_INFO + 4);
    uint32_t off;
    uint32_t toc = SMEM_TOC + id * 16;

    size = (size + 7) & ~7u;
    if (shared_next > s->heap_next && shared_next <= MSM_SMEM_SIZE - size) {
        s->heap_next = shared_next;
    }
    off = (s->heap_next + 7) & ~7u;
    if (off > MSM_SMEM_SIZE - size) {
        error_report("MSM SMEM heap full allocating item %u", id);
        exit(EXIT_FAILURE);
    }
    smem_wr(s, toc + 0, 1);       /* allocated */
    smem_wr(s, toc + 4, off);     /* offset    */
    smem_wr(s, toc + 8, size);    /* size      */
    smem_wr(s, toc + 12, 0);
    s->heap_next = off + size;
    smem_wr(s, SMEM_HEAP_INFO + 4, s->heap_next);
    smem_wr(s, SMEM_HEAP_INFO + 8, MSM_SMEM_SIZE - s->heap_next);
    memset(s->mem + off, 0, size);
    return off;
}

static uint64_t msm_smem_read(void *opaque, hwaddr off, unsigned size)
{
    MsmSmemState *s = opaque;
    uint64_t v = 0;

    if (off + size > MSM_SMEM_SIZE) {
        return 0;
    }
    memcpy(&v, s->mem + off, size);
    if (s->trace && off >= SMEM_TOC && off < SMEM_HEAP_START) {
        unsigned id = (off - SMEM_TOC) / 16;
        if (!s->seen[id]) {
            s->seen[id] = 1;
            fprintf(stderr, "[smem] toc lookup id=%u field=%u -> %08x pc=%08x\n",
                    id, (unsigned)((off - SMEM_TOC) % 16), (uint32_t)v,
                    guest_pc());
        }
    }
    return v;
}

static void msm_smem_write(void *opaque, hwaddr off, uint64_t val,
                           unsigned size)
{
    MsmSmemState *s = opaque;

    if (off + size > MSM_SMEM_SIZE) {
        return;
    }
    memcpy(s->mem + off, &val, size);
}

static const MemoryRegionOps msm_smem_ops = {
    .read = msm_smem_read,
    .write = msm_smem_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};


/* --- SMD half-channel accessors (byte-flag and word-flag variants) --- */
typedef struct { uint32_t base; bool word; } SmdHalf;

static uint32_t smd_f(MsmSmemState *s, SmdHalf h, int field)
{
    /* field: 0 state,1 DSR,2 CTS,3 CD,4 RI,5 HEAD_F,6 TAIL_F,7 STATE_F,
     *        8 BLOCKREADINTR, 9 tail, 10 head */
    uint32_t off;
    if (h.word) {
        off = h.base + field * 4;
        return smem_rd(s, off);
    }
    if (field == 0) { return smem_rd(s, h.base); }
    if (field <= 8) { return s->mem[h.base + 3 + field]; }
    return smem_rd(s, h.base + (field == 9 ? 12 : 16));
}

static void smd_set(MsmSmemState *s, SmdHalf h, int field, uint32_t v)
{
    if (h.word) {
        smem_wr(s, h.base + field * 4, v);
        return;
    }
    if (field == 0) { smem_wr(s, h.base, v); return; }
    if (field <= 8) { s->mem[h.base + 3 + field] = v; return; }
    smem_wr(s, h.base + (field == 9 ? 12 : 16), v);
}

/* Legacy msm_rpm_kick replaced by multi-edge smd_kick_edge() in msm_subsys.inc */

/* APCS IPC register: kernel rings remote processors here */
static uint64_t msm_ipc_read(void *opaque, hwaddr off, unsigned size)
{
    return 0;
}

static void msm_subsys_ipc_write(uint32_t val);

static void msm_ipc_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    if (getenv("MSM_TRACE")) {
        fprintf(stderr, "[ipc] write %08x pc=%08x\n", (uint32_t)val,
                guest_pc());
    }
    if (g_smem) {
        msm_subsys_ipc_write((uint32_t)val);
    }
}

static const MemoryRegionOps msm_ipc_ops = {
    .read = msm_ipc_read,
    .write = msm_ipc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void msm_smem_setup_rpm(MsmSmemState *s)
{
    uint32_t tbl = msm_smem_alloc_item(s, 13, 64 * 32);

    /* alloc table entry 0: name[20], cid, ctype(edge|type<<8), ref_count */
    memcpy(s->mem + tbl, "rpm_requests", 13);
    smem_wr(s, tbl + 0x14, RPM_CID);
    smem_wr(s, tbl + 0x18, 0x0f | (2 << 8));   /* edge 15 (RPM), packet */
    smem_wr(s, tbl + 0x1c, 1);
    msm_smem_alloc_item(s, RPM_INFO_ITEM, 0x58);   /* word-access halves */
    msm_smem_alloc_item(s, RPM_FIFO_ITEM, RPM_FIFO_SIZE);
}

static void msm_smem_realize(DeviceState *dev, Error **errp)
{
    MsmSmemState *s = MSM_SMEM(dev);
    uint32_t off;

    s->mem = g_malloc0(MSM_SMEM_SIZE);
    s->trace = getenv("MSM_TRACE") != NULL;
    memory_region_init_io(&s->iomem, OBJECT(dev), &msm_smem_ops, s,
                          "msm-smem", MSM_SMEM_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);

    s->heap_next = SMEM_HEAP_START;
    smem_wr(s, SMEM_HEAP_INFO + 0, 1);          /* initialized */
    smem_wr(s, SMEM_HEAP_INFO + 12, 0);         /* reserved    */
    /* item 3: SMEM_VERSION_INFO; kernel wants [7] == 0x000b0000 */
    off = msm_smem_alloc_item(s, 3, 0x80);
    smem_wr(s, off + 0x1c, 0x000b0000);
    msm_smem_setup_rpm(s);
    /* item 137: SMEM_HW_SW_BUILD_ID -> struct socinfo_v1 (kernel picks cpu id) */
    off = msm_smem_alloc_item(s, 137, 0x60);
    smem_wr(s, off + 0, 0x00010001);            /* format v1.1 */
    smem_wr(s, off + 4, 200);                   /* soc id 200 = MSM8926 */
    smem_wr(s, off + 8, 0x00010000);            /* chip version 1.0 */
    memcpy(s->mem + off + 12, "MSM8926-w2revb", 15);
    g_smem = s;
}

static void msm_smem_class_init(ObjectClass *oc, void *data)
{
    DEVICE_CLASS(oc)->realize = msm_smem_realize;
}

static const TypeInfo msm_smem_info = {
    .name = TYPE_MSM_SMEM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(MsmSmemState),
    .class_init = msm_smem_class_init,
};

/* ------------------------------------------------------------------ */
/* TrustZone SCM service (reached from the monitor-mode SMC stub)      */
/* ------------------------------------------------------------------ */

#define TYPE_MSM_SCM "msm-scm"
OBJECT_DECLARE_SIMPLE_TYPE(MsmScmState, MSM_SCM)

struct MsmScmState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t r0, r1, r2;
};

static void msm_scm_handle(MsmScmState *s)
{
    uint32_t cmd[4], rsp[3];
    uint32_t id;

    /* Legacy SCM: r0 == 1, r2 == physical address of struct scm_command */
    if (s->r0 == 1) {
        cpu_physical_memory_read(s->r2, cmd, sizeof(cmd));
        id = cmd[3];
        qemu_log_mask(LOG_UNIMP, "msm-scm: svc=%u cmd=%u len=%u\n",
                      id >> 10, id & 0x3ff, cmd[0]);
        if ((id >> 10) == 1 && (id & 0x3ff) == 1) {
            /* SCM_SVC_BOOT / SCM_BOOT_ADDR: { uint32_t flags; uint32_t addr; } */
            uint32_t bcmd[2] = { 0, 0 };
            cpu_physical_memory_read(s->r2 + cmd[1], bcmd, sizeof(bcmd));
            g_sec_boot_flags = bcmd[0];
            g_sec_boot_addr = bcmd[1];
            if (getenv("MSM_TRACE")) {
                fprintf(stderr, "[scm] BOOT_ADDR flags=%08x addr=%08x\n",
                        g_sec_boot_flags, g_sec_boot_addr);
            }
        } else if ((id >> 10) == 2 && (id & 0x3ff) == 5) {
            /* SCM_SVC_PIL / PAS_AUTH_AND_RESET: signal ADSP online via SMP2P/SMD */
            msm_subsys_signal_online(2);
        }
        if (getenv("MSM_TRACE")) {
            fprintf(stderr, "[scm] svc=%u cmd=%u len=%u buf_off=%u "
                    "resp_off=%u pc=%08x\n", id >> 10, id & 0x3ff, cmd[0],
                    cmd[1], cmd[2], guest_pc());
        }
        cpu_physical_memory_read(s->r2 + cmd[2], rsp, sizeof(rsp));
        rsp[2] = 1; /* is_complete */
        cpu_physical_memory_write(s->r2 + cmd[2], rsp, sizeof(rsp));
        s->r0 = 0;
        return;
    }
    /* Atomic / fast calls: r0 carries svc/cmd id */
    if (getenv("MSM_TRACE")) {
        fprintf(stderr, "[scm-fast] r0=%08x r1=%08x r2=%08x pc=%08x\n",
                s->r0, s->r1, s->r2, guest_pc());
    }
    s->r0 = 0;
}

static uint64_t msm_scm_read(void *opaque, hwaddr off, unsigned size)
{
    MsmScmState *s = opaque;
    return off == 0 ? s->r0 : 0;
}

static void msm_scm_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    MsmScmState *s = opaque;
    switch (off) {
    case 0:  s->r0 = val; break;
    case 4:  s->r1 = val; break;
    case 8:  s->r2 = val; break;
    case 12: msm_scm_handle(s); break;
    }
}

static const MemoryRegionOps msm_scm_ops = {
    .read = msm_scm_read,
    .write = msm_scm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void msm_scm_realize(DeviceState *dev, Error **errp)
{
    MsmScmState *s = MSM_SCM(dev);
    memory_region_init_io(&s->iomem, OBJECT(dev), &msm_scm_ops, s,
                          "msm-scm", 0x10);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
}

static void msm_scm_class_init(ObjectClass *oc, void *data)
{
    DEVICE_CLASS(oc)->realize = msm_scm_realize;
}

static const TypeInfo msm_scm_info = {
    .name = TYPE_MSM_SCM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(MsmScmState),
    .class_init = msm_scm_class_init,
};


/* ------------------------------------------------------------------ */
/* QTimer: memory-mapped ARM generic timer (CNTCTL @f9020000, frame0   */
/* @f9021000 with EL0 view @f9022000). Kernel clockevent source.       */
/* ------------------------------------------------------------------ */

#define TYPE_MSM_QTIMER "msm-qtimer"
OBJECT_DECLARE_SIMPLE_TYPE(MsmQtimerState, MSM_QTIMER)
#define QT_FREQ 19200000ULL

struct MsmQtimerState {
    SysBusDevice parent_obj;
    MemoryRegion ctl, frame, el0;
    QEMUTimer *timer[2];          /* 0 = physical, 1 = virtual */
    uint64_t cval[2];
    uint32_t reg[2];              /* CTL: bit0 enable, bit1 imask, bit2 istatus */
    qemu_irq irq[2];
    uint32_t acr[8];
};

static uint32_t msm_clock_div(void)
{
    static uint32_t div;
    if (!div) {
        const char *e = getenv("MSM_CLOCK_DIV");
        int v = (e && atoi(e) > 0) ? atoi(e) : 3;
        if (v > 16) { v = 16; }
        div = (uint32_t)v;
    }
    return div;
}

static uint64_t qt_count(void)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                    QT_FREQ / msm_clock_div(), 1000000000ULL);
}

static void qt_update(MsmQtimerState *s, int i)
{
    uint64_t cnt = qt_count();
    bool en = s->reg[i] & 1;
    bool st = en && cnt >= s->cval[i];

    s->reg[i] = (s->reg[i] & ~4u) | (st ? 4 : 0);
    qemu_set_irq(s->irq[i], st && !(s->reg[i] & 2));
    if (en && !st) {
        timer_mod(s->timer[i], muldiv64(s->cval[i], 1000000000ULL,
                                        QT_FREQ / msm_clock_div()) + 1);
    } else {
        timer_del(s->timer[i]);
    }
}

static void qt_cb0(void *o) { qt_update(o, 0); }
static void qt_cb1(void *o) { qt_update(o, 1); }

static uint64_t qt_frame_read(void *opaque, hwaddr off, unsigned size)
{
    MsmQtimerState *s = opaque;
    uint64_t cnt = qt_count();

    switch (off) {
    case 0x00: case 0x08: return (uint32_t)cnt;
    case 0x04: case 0x0c: return cnt >> 32;
    case 0x10: return QT_FREQ;
    case 0x20: return (uint32_t)s->cval[0];
    case 0x24: return s->cval[0] >> 32;
    case 0x28: return (uint32_t)(s->cval[0] - cnt);
    case 0x2c: qt_update(s, 0); return s->reg[0];
    case 0x30: return (uint32_t)s->cval[1];
    case 0x34: return s->cval[1] >> 32;
    case 0x38: return (uint32_t)(s->cval[1] - cnt);
    case 0x3c: qt_update(s, 1); return s->reg[1];
    default: return 0;
    }
}

static void qt_frame_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    MsmQtimerState *s = opaque;
    uint64_t cnt = qt_count();
    int i = off >= 0x30 ? 1 : 0;

    switch (off) {
    case 0x20: case 0x30:
        s->cval[i] = (s->cval[i] & ~0xffffffffULL) | (uint32_t)v; break;
    case 0x24: case 0x34:
        s->cval[i] = (s->cval[i] & 0xffffffffULL) | (v << 32); break;
    case 0x28: case 0x38:
        s->cval[i] = cnt + (int64_t)(int32_t)v; break;
    case 0x2c: case 0x3c:
        s->reg[i] = (s->reg[i] & 4) | (v & 3); break;
    default: return;
    }
    qt_update(s, i);
}

static const MemoryRegionOps qt_frame_ops = {
    .read = qt_frame_read, .write = qt_frame_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t qt_ctl_read(void *opaque, hwaddr off, unsigned size)
{
    MsmQtimerState *s = opaque;
    if (off == 0x00) { return QT_FREQ; }
    if (off == 0x08) { return 0x7; }                 /* frame0: impl|virt|el0 */
    if (off >= 0x40 && off < 0x60) { return s->acr[(off - 0x40) / 4]; }
    return 0;
}

static void qt_ctl_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    MsmQtimerState *s = opaque;
    if (off >= 0x40 && off < 0x60) { s->acr[(off - 0x40) / 4] = v; }
}

static const MemoryRegionOps qt_ctl_ops = {
    .read = qt_ctl_read, .write = qt_ctl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void msm_qtimer_realize(DeviceState *dev, Error **errp)
{
    MsmQtimerState *s = MSM_QTIMER(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    s->timer[0] = timer_new_ns(QEMU_CLOCK_VIRTUAL, qt_cb0, s);
    s->timer[1] = timer_new_ns(QEMU_CLOCK_VIRTUAL, qt_cb1, s);
    memory_region_init_io(&s->ctl, OBJECT(dev), &qt_ctl_ops, s, "qtimer-ctl", 0x1000);
    memory_region_init_io(&s->frame, OBJECT(dev), &qt_frame_ops, s, "qtimer-f0", 0x1000);
    memory_region_init_io(&s->el0, OBJECT(dev), &qt_frame_ops, s, "qtimer-f0-el0", 0x1000);
    sysbus_init_mmio(sbd, &s->ctl);
    sysbus_init_mmio(sbd, &s->frame);
    sysbus_init_mmio(sbd, &s->el0);
    sysbus_init_irq(sbd, &s->irq[0]);
    sysbus_init_irq(sbd, &s->irq[1]);
}

static void msm_qtimer_class_init(ObjectClass *oc, void *data)
{
    DEVICE_CLASS(oc)->realize = msm_qtimer_realize;
}

static const TypeInfo msm_qtimer_info = {
    .name = TYPE_MSM_QTIMER,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(MsmQtimerState),
    .class_init = msm_qtimer_class_init,
};


/* ------------------------------------------------------------------ */
/* SDHCI-MSM vendor wrapper: core regs (@f9824000) + power-irq logic   */
/* in front of QEMU's standard SDHCI register block (@f9824900)        */
/* ------------------------------------------------------------------ */

#define CORE_PWRCTL_STATUS 0xdc
#define CORE_PWRCTL_MASK   0xe0
#define CORE_PWRCTL_CLEAR  0xe4
#define CORE_PWRCTL_CTL    0xe8

typedef struct MsmSdhcWrap {
    MemoryRegion wrap, core;
    MemoryRegion *sd_mr;
    qemu_irq pwr_irq;
    uint32_t core_regs[0x200];
    uint8_t vendor[0x20];
    uint32_t pwr_status;
    bool pwr_on;
} MsmSdhcWrap;

static MsmSdhcWrap g_sdhc;

static void sdhc_pwr_update(MsmSdhcWrap *w)
{
    qemu_set_irq(w->pwr_irq, w->pwr_status != 0);
}

static uint64_t sdhc_core_read(void *opaque, hwaddr off, unsigned size)
{
    MsmSdhcWrap *w = opaque;
    uint32_t v;

    if (off >= 0x800) { return 0; }
    v = w->core_regs[off / 4];
    if ((off & ~3u) == 0x00) { v &= ~0x80u; }   /* CORE_POWER.SW_RST self-clears */
    if ((off & ~3u) == CORE_PWRCTL_STATUS) { v = w->pwr_status; }
    v >>= (off & 3) * 8;
    return size < 4 ? v & ((1u << (size * 8)) - 1) : v;
}

static void sdhc_core_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    MsmSdhcWrap *w = opaque;

    uint32_t shift = (off & 3) * 8;
    uint32_t mask = size >= 4 ? 0xffffffffu : ((1u << (size * 8)) - 1) << shift;

    if (off >= 0x800) { return; }
    val = (uint32_t)(val << shift) & mask;
    if ((off & ~3u) == CORE_PWRCTL_CLEAR) {
        w->pwr_status &= ~(uint32_t)val;
        sdhc_pwr_update(w);
        return;
    }
    w->core_regs[off / 4] = (w->core_regs[off / 4] & ~mask) | val;
}

static const MemoryRegionOps sdhc_core_ops = {
    .read = sdhc_core_read, .write = sdhc_core_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static uint64_t sdhc_wrap_read(void *opaque, hwaddr off, unsigned size)
{
    MsmSdhcWrap *w = opaque;
    uint64_t v = 0;

    if (off >= 0x100) {
        return off < 0x120 ? ldl_le_p(w->vendor + (off & ~3 & 0x1f)) : 0;
    }
    memory_region_dispatch_read(w->sd_mr, off, &v, size_memop(size),
                                MEMTXATTRS_UNSPECIFIED);
    return v;
}

static void sdhc_wrap_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    MsmSdhcWrap *w = opaque;

    if (off >= 0x100) {
        if (off < 0x120) { stl_le_p(w->vendor + (off & ~3 & 0x1f), val); }
        return;
    }
    memory_region_dispatch_write(w->sd_mr, off, val, size_memop(size),
                                 MEMTXATTRS_UNSPECIFIED);
    if (off <= 0x2f && off + size > 0x2f &&
        ((val >> ((0x2f - off) * 8)) & 1) && w->pwr_on) {
        /* SDHCI_SOFTWARE_RESET(ALL) also drops bus power: BUS_OFF irq */
        w->pwr_on = false;
        w->pwr_status = 1;
        sdhc_pwr_update(w);
    }
    if (off <= 0x29 && off + size > 0x29) {        /* SDHCI_POWER_CONTROL */
        uint8_t pwr = (val >> ((0x29 - off) * 8)) & 0xff;
        uint8_t volt = (pwr >> 1) & 7;

        w->pwr_on = pwr & 1;
        if (pwr & 1) {
            w->pwr_status = 2;                      /* BUS_ON */
            if (volt == 7 || volt == 6) { w->pwr_status |= 8; } /* IO_HIGH */
            if (volt == 5) { w->pwr_status |= 4; }              /* IO_LOW  */
        } else {
            w->pwr_status = 1;                      /* BUS_OFF */
        }
        sdhc_pwr_update(w);
    }
}

static const MemoryRegionOps sdhc_wrap_ops = {
    .read = sdhc_wrap_read, .write = sdhc_wrap_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/* ------------------------------------------------------------------ */
/* MDSS: top-level irq mux, MDP interrupts, DSI ctrl command-DMA done  */
/* (hooked into the register file), plus scan-out console              */
/* ------------------------------------------------------------------ */

#define MDSS_BASE        0xfd900000
#define MDP_INTR_EN      (MDSS_BASE + 0x110)
#define MDP_INTR_STATUS  (MDSS_BASE + 0x114)
#define MDP_INTR_CLEAR   (MDSS_BASE + 0x118)
#define MDSS_HW_INTR     (MDSS_BASE + 0x10)
#define DSI_BASE         0xfd922800
#define DSI_INT_CTRL     (DSI_BASE + 0x110)
#define DSI_DMA_TRIGGER  (DSI_BASE + 0x090)
#define VBIF_BASE        0xfd924000
#define MDP_INTR_PP0_DONE   (1u << 8)
#define MDP_INTR_PP0_RDPTR  (1u << 12)
#define MDP_INTR_WB0_DONE   (1u << 0)

typedef struct MsmMdss {
    qemu_irq irq;
    uint32_t mdp_en, mdp_status;
    uint32_t dsi_status, dsi_mask;      /* status bits (even), mask (odd) */
    QEMUTimer *vsync, *done;
    uint32_t frames;
    uint32_t fb_addr;                   /* last scan-out base programmed */
    uint32_t fb_pipe_base;              /* MMIO base of last active SSPP pipe */
} MsmMdss;

static MsmMdss g_mdss;

static int mdp_trace_lvl(void)
{
    static int lvl = -1;
    if (lvl < 0) { const char *e = getenv("MSM_MDPTRACE"); lvl = e ? atoi(e) : 0; }
    return lvl;
}


static void mdss_update_irq(void)
{
    bool mdp = (g_mdss.mdp_status & g_mdss.mdp_en) != 0;
    bool dsi = (g_mdss.dsi_status & (g_mdss.dsi_mask >> 1)) != 0;
    qemu_set_irq(g_mdss.irq, mdp || dsi);
}

static int64_t mdss_vsync_period_ns(void)
{
    static int64_t period_ns;
    if (!period_ns) {
        const char *e = getenv("MSM_VSYNC_HZ");
        int hz = (e && atoi(e) > 0) ? atoi(e) : 30;
        if (hz > 120) { hz = 120; }
        period_ns = 1000000000LL / hz;
    }
    return period_ns;
}

static void mdss_vsync_cb(void *o)
{
    static unsigned nv;
    if ((mdp_trace_lvl() > 0) && (++nv % 120) == 1) {
        fprintf(stderr, "[mdp] vsync tick #%u en=%08x status=%08x frames=%u\n", nv, g_mdss.mdp_en, g_mdss.mdp_status, g_mdss.frames);
    }
    if (g_mdss.mdp_en & MDP_INTR_PP0_RDPTR) {
        g_mdss.mdp_status |= MDP_INTR_PP0_RDPTR;
        mdss_update_irq();
    }
    timer_mod(g_mdss.vsync, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + mdss_vsync_period_ns());
}

static void mdss_done_cb(void *o)
{
    g_mdss.mdp_status |= MDP_INTR_PP0_DONE;
    g_mdss.dsi_status |= (1u << 8);                 /* DSI: CMD_MDP_DONE */
    g_mdss.frames++;
    mdss_update_irq();
}

/* returns true if the access was fully handled here */
static bool msm_mdss_read(hwaddr addr, uint32_t *val)
{
    switch (addr) {
    case MDSS_HW_INTR:
        *val = ((g_mdss.mdp_status & g_mdss.mdp_en) ? 1 : 0) |
               ((g_mdss.dsi_status & (g_mdss.dsi_mask >> 1)) ? (1 << 4) : 0);
        return true;
    case MDP_INTR_EN:     *val = g_mdss.mdp_en; return true;
    case MDP_INTR_STATUS: *val = g_mdss.mdp_status & g_mdss.mdp_en; return true;
    case DSI_INT_CTRL:    *val = g_mdss.dsi_status | g_mdss.dsi_mask; return true;
    case VBIF_BASE + 0x204:                         /* XIN_HALT_CTRL1: ack follows request */
        *val = msm_regs_peek(VBIF_BASE + 0x200) << 16; return true;
    default:              return false;
    }
}

static bool msm_mdss_write(hwaddr addr, uint32_t val)
{
    if (mdp_trace_lvl() >= 2 && addr >= MDSS_BASE + 0x600 && addr < MDSS_BASE + 0x4000) {
        fprintf(stderr, "[mdpw] %05lx <- %08x pc=%08x\n", (unsigned long)(addr - MDSS_BASE), val, guest_pc());
    }
    switch (addr) {
    case MDP_INTR_EN:
        if ((mdp_trace_lvl() > 0)) { fprintf(stderr, "[mdp] INTR_EN <- %08x (was %08x) pc=%08x\n", val, g_mdss.mdp_en, guest_pc()); }
        g_mdss.mdp_en = val;
        if ((val & MDP_INTR_PP0_RDPTR) && !timer_pending(g_mdss.vsync)) {
            timer_mod(g_mdss.vsync,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + mdss_vsync_period_ns());
        }
        mdss_update_irq();
        return true;
    case MDP_INTR_CLEAR:
        g_mdss.mdp_status &= ~val;
        mdss_update_irq();
        return true;
    case DSI_INT_CTRL:
        g_mdss.dsi_status &= ~(val & 0x55555555u);   /* W1C status bits */
        g_mdss.dsi_mask = val & 0xaaaaaaaau;
        mdss_update_irq();
        return true;
    case DSI_DMA_TRIGGER:
        g_mdss.dsi_status |= 1;                      /* CMD_DMA_DONE */
        mdss_update_irq();
        return false;                                /* also keep the value */
    default:
        break;
    }
    /* CTL0..CTL4 START register -> command-mode frame done */
    if (addr >= MDSS_BASE + 0x600 && addr < MDSS_BASE + 0xa00 &&
        (addr & 0xff) == 0x1c && val) {
        timer_mod(g_mdss.done, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 2000000);
        if ((mdp_trace_lvl() > 0)) { fprintf(stderr, "[mdp] CTL_START %08lx <- %08x fb_addr=%08x\n", (unsigned long)addr, val, g_mdss.fb_addr); }
        return false;
    }
    /* remember the most recent source-surface address programmed on a pipe (SSPP_SRC0_ADDR) */
    {
        uint32_t o = addr - MDSS_BASE;
        if (o == 0x1214 || o == 0x1614 || o == 0x1e14 || o == 0x2014 || o == 0x2a14 || o == 0x2c14) {
            if (val) { g_mdss.fb_addr = val; g_mdss.fb_pipe_base = (uint32_t)(addr - 0x14); }
            if ((mdp_trace_lvl() > 0)) { fprintf(stderr, "[mdp] pipe src addr %08lx <- %08x pat=%08x\n", (unsigned long)addr, val, msm_regs_peek(addr + 0x20)); }
        }
    }
    return false;
}

#define TYPE_MSM_FBCON "msm-fbcon"
OBJECT_DECLARE_SIMPLE_TYPE(MsmFbConState, MSM_FBCON)
#define FB_W 320
#define FB_H 320

static uint8_t *g_ddr_ptr;

struct MsmFbConState {
    SysBusDevice parent_obj;
    QemuConsole *con;
    uint32_t base;
    uint32_t last_frames;
    uint32_t last_fb_addr;
    bool invalidate;
};

static void msm_fbcon_update(void *opaque)
{
    MsmFbConState *s = opaque;
    DisplaySurface *surf = qemu_console_surface(s->con);
    uint8_t *dst = surface_data(surf);
    uint32_t src = g_mdss.fb_addr ? g_mdss.fb_addr : s->base;
    static uint8_t buf[FB_W * FB_H * 4];
    int x, y, stride = surface_stride(surf);

    if (surface_width(surf) != FB_W || surface_height(surf) != FB_H) {
        return;
    }
    /* Only walk IOMMU + copy framebuffer + present when MDSS committed a new
     * frame (or the display surface was invalidated). Doing 100+ IOMMU page
     * walks and SDL_RenderPresent unconditionally every 30ms starves TCG! */
    if (!s->invalidate && g_mdss.fb_addr &&
        g_mdss.frames == s->last_frames &&
        g_mdss.fb_addr == s->last_fb_addr) {
        return;
    }
    if (!s->invalidate && !g_mdss.fb_addr && s->last_fb_addr == 0xffffffffu) {
        return;
    }
    s->invalidate = false;
    s->last_frames = g_mdss.frames;
    s->last_fb_addr = g_mdss.fb_addr ? g_mdss.fb_addr : 0xffffffffu;
    {
        uint32_t off = 0;
        while (off < sizeof(buf)) {
            uint32_t va = src + off, n = MIN((uint32_t)(sizeof(buf) - off), 0x1000 - (va & 0xfff));
            hwaddr pa;
            if (g_mdss.fb_addr && (msm_iommu_walk(0xfd930000, va, &pa) || msm_iommu_walk(0xfd931000, va, &pa))) {
                if (g_ddr_ptr && pa + n <= MSM_RAM_SIZE) {
                    memcpy(buf + off, g_ddr_ptr + pa, n);
                } else {
                    address_space_read(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, buf + off, n);
                }
            } else if (g_ddr_ptr && (uint64_t)va + n <= MSM_RAM_SIZE) {
                memcpy(buf + off, g_ddr_ptr + va, n);
            } else {
                address_space_read(&address_space_memory, va, MEMTXATTRS_UNSPECIFIED, buf + off, n);
            }
            off += n;
        }
    }
    {
        int r_idx = 0, g_idx = 1, b_idx = 2; /* default RGBA->BGRX */
        if (g_mdss.fb_pipe_base) {
            uint32_t pat = msm_regs_peek(g_mdss.fb_pipe_base + 0x34);
            if (pat) {
                int i;
                for (i = 0; i < 4; i++) {
                    uint32_t c = (pat >> (i * 8)) & 3;
                    if (c == 0) { g_idx = i; }
                    else if (c == 1) { b_idx = i; }
                    else if (c == 2) { r_idx = i; }
                }
            }
        }
        for (y = 0; y < FB_H; y++) {
            uint8_t *d = dst + y * stride;
            const uint8_t *p = buf + y * FB_W * 4;
            for (x = 0; x < FB_W; x++, d += 4, p += 4) {
                d[0] = p[b_idx]; d[1] = p[g_idx]; d[2] = p[r_idx]; d[3] = 0xff;
            }
        }
    }
    dpy_gfx_update(s->con, 0, 0, FB_W, FB_H);
    static uint32_t *frames;
    if (!frames) {
        size_t len = 4096 + 2 * FB_W * FB_H * 4;
        int fd = open("display", O_RDWR | O_CREAT | O_CLOEXEC, 0600);
        if (fd >= 0) {
            if (ftruncate(fd, len) == 0) {
                void *ptr = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
                if (ptr != MAP_FAILED) { frames = ptr; }
            }
            close(fd);
        }
    }
    if (frames) {
        uint32_t n = frames[0] + 1;
        uint32_t *pixels = frames + 1024 + (n & 1) * FB_W * FB_H;
        for (y = 0; y < FB_H; y++) {
            uint8_t *row = dst + y * stride;
            for (x = 0; x < FB_W; x++, row += 4) {
                *pixels++ = 0xff000000u | row[0] << 16 | row[1] << 8 | row[2];
            }
        }
        qatomic_store_release(&frames[0], n);
    }
}

static QEMUTimer *android_refresh;
static void android_frame(void *opaque)
{
    msm_fbcon_update(opaque);
    timer_mod(android_refresh, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 33);
}

static void msm_fbcon_invalidate(void *opaque)
{
    MsmFbConState *s = opaque;
    s->invalidate = true;
}

static const GraphicHwOps msm_fbcon_ops = {
    .invalidate = msm_fbcon_invalidate,
    .gfx_update = msm_fbcon_update,
};

/* ------------------------------------------------------------------ */
/* Machine                                                             */
/* ------------------------------------------------------------------ */

/* Monitor vector table: SMC -> b handler. Handler forwards r0-r2 to the
 * SCM MMIO service and returns its result in r0. */
static const uint32_t tz_stub[] = {
    /* 0x00 */ 0xeafffffe,  /* reset   : b . */
    /* 0x04 */ 0xeafffffe,  /* undef   : b . */
    /* 0x08 */ 0xea00000c,  /* smc     : b 0x40 */
    /* 0x0c */ 0xeafffffe,  /* pabt    : b . */
    /* 0x10 */ 0xeafffffe,  /* dabt    : b . */
    /* 0x14 */ 0xeafffffe,
    /* 0x18 */ 0xeafffffe,  /* irq     : b . */
    /* 0x1c */ 0xeafffffe,  /* fiq     : b . */
};

static const uint32_t tz_handler[] = {
    /* 0x40 */ 0xe59f3018,  /* ldr r3, [pc, #0x18]  -> literal @0x60 */
    /* 0x44 */ 0xe5830000,  /* str r0, [r3]        */
    /* 0x48 */ 0xe5831004,  /* str r1, [r3, #4]    */
    /* 0x4c */ 0xe5832008,  /* str r2, [r3, #8]    */
    /* 0x50 */ 0xe583000c,  /* str r0, [r3, #12]   (go) */
    /* 0x54 */ 0xe5930000,  /* ldr r0, [r3]        */
    /* 0x58 */ 0xe1b0f00e,  /* movs pc, lr         */
    /* 0x5c */ 0xeafffffe,
    /* 0x60 */ MSM_TZ_SVC,
};

static struct arm_boot_info msm_binfo;

static void msm_write_secondary_boot(ARMCPU *cpu,
                                     const struct arm_boot_info *info)
{
    /* Secondary CPUs boot directly via SCM_BOOT_ADDR + APCS_CPU_PWR_CTL */
}

static void msm_secondary_cpu_reset(ARMCPU *cpu,
                                    const struct arm_boot_info *info)
{
    /* Secondary CPUs stay powered off until released by APCS_CPU_PWR_CTL */
}

static void msm_cpu_reset_hook(void *opaque)
{
    ARMCPU *cpu = opaque;
    cpu->env.cp15.mvbar = MSM_TZ_ROM;
}


/* ------------------------------------------------------------------ */
/* TLMM GPIO controller (@0xfd510000, SPI 208):                       */
/* Keeps active-low gpio-keys (106=Home/HotKey, 107=Back) idle-HIGH   */
/* at boot and fires edge IRQs when host side-button keys are pressed.*/
/* ------------------------------------------------------------------ */
#define MSM_TLMM_BASE 0xfd510000
#define MSM_TLMM_NGPIO 128
typedef struct MsmTlmm {
    uint32_t cfg[MSM_TLMM_NGPIO];
    uint32_t in_out[MSM_TLMM_NGPIO];
    uint32_t intr_cfg[MSM_TLMM_NGPIO];
    uint32_t intr_status[MSM_TLMM_NGPIO];
    bool host_pressed[2];      /* 0 -> gpio 106 (Top), 1 -> gpio 107 (Bottom) */
    bool seen_low[2];
    int64_t seen_low_ns[2];
    QEMUTimer *rel_timer[2];
    qemu_irq irq;
} MsmTlmm;
static MsmTlmm g_tlmm;

static void msm_tlmm_update_irq(void)
{
    int level = 0;
    for (int i = 0; i < MSM_TLMM_NGPIO; i++) {
        if ((g_tlmm.intr_status[i] & 1u) && (g_tlmm.intr_cfg[i] & 1u)) {
            level = 1;
            break;
        }
    }
    if (g_tlmm.irq) {
        qemu_set_irq(g_tlmm.irq, level);
    }
}

static void msm_tlmm_drive_pin(int gpio, int level)
{
    if (gpio < 0 || gpio >= MSM_TLMM_NGPIO) { return; }
    uint32_t prev = g_tlmm.in_out[gpio] & 1u;
    uint32_t cur = level ? 1u : 0u;
    if (prev == cur) { return; }
    g_tlmm.in_out[gpio] = (g_tlmm.in_out[gpio] & ~1u) | cur;
    g_tlmm.intr_status[gpio] |= 1u;
    msm_tlmm_update_irq();
}

static void msm_tlmm_rel_cb(void *opaque)
{
    int k = (int)(uintptr_t)opaque;
    if (!g_tlmm.host_pressed[k]) {
        msm_tlmm_drive_pin(106 + k, 1);
    }
}

/* Latch active-low side buttons (gpio 106/107) until the guest kernel's
 * gpio-keys debounce workqueue has read the pin LOW and held it for at
 * least 90ms of guest virtual time (above WDHome's short-click filter and
 * well below its 500ms long-press threshold). */
static void msm_tlmm_set_gpio(int gpio, int level)
{
    if (gpio == 106 || gpio == 107) {
        int k = gpio - 106;
        bool pressed = (level == 0);
        g_tlmm.host_pressed[k] = pressed;
        if (pressed) {
            if (g_tlmm.rel_timer[k]) { timer_del(g_tlmm.rel_timer[k]); }
            if ((g_tlmm.in_out[gpio] & 1u) == 1u) {
                g_tlmm.seen_low[k] = false;
                msm_tlmm_drive_pin(gpio, 0);
            }
        } else if ((g_tlmm.in_out[gpio] & 1u) == 0u && g_tlmm.seen_low[k]) {
            int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            int64_t min_rel = g_tlmm.seen_low_ns[k] + 90000000LL;
            if (now >= min_rel || !g_tlmm.rel_timer[k]) {
                msm_tlmm_drive_pin(gpio, 1);
            } else {
                timer_mod(g_tlmm.rel_timer[k], min_rel);
            }
        }
        return;
    }
    msm_tlmm_drive_pin(gpio, level);
}

static uint64_t msm_tlmm_read(void *o, hwaddr a, unsigned sz)
{
    if (a >= 0x1000 && a < 0x1000 + MSM_TLMM_NGPIO * 0x10) {
        uint32_t idx = (a - 0x1000) >> 4;
        switch (a & 0xf) {
        case 0x0: return g_tlmm.cfg[idx];
        case 0x4:
            if ((idx == 106 || idx == 107) && (g_tlmm.in_out[idx] & 1u) == 0u) {
                int k = idx - 106;
                if (!g_tlmm.seen_low[k]) {
                    g_tlmm.seen_low[k] = true;
                    g_tlmm.seen_low_ns[k] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
                    if (!g_tlmm.host_pressed[k] && g_tlmm.rel_timer[k]) {
                        timer_mod(g_tlmm.rel_timer[k],
                                  g_tlmm.seen_low_ns[k] + 90000000LL);
                    }
                }
            }
            return g_tlmm.in_out[idx];
        case 0x8: return g_tlmm.intr_cfg[idx];
        case 0xc: return g_tlmm.intr_status[idx];
        }
    }
    return 0;
}

static void s3528_reset(void);

static void msm_tlmm_write(void *o, hwaddr a, uint64_t v, unsigned sz)
{
    if (a >= 0x1000 && a < 0x1000 + MSM_TLMM_NGPIO * 0x10) {
        uint32_t idx = (a - 0x1000) >> 4;
        switch (a & 0xf) {
        case 0x0: g_tlmm.cfg[idx] = v; break;
        case 0x4:
            /* The rev B panel resets on release of active-low GPIO 16. */
            if (idx == 16 && !(g_tlmm.in_out[idx] & 2) && (v & 2)) {
                s3528_reset();
            }
            /* Touch IRQ, GPIO keys and fuel gauge are external inputs. */
            if (idx == 17 || idx == 106 || idx == 107 || idx == 109) {
                g_tlmm.in_out[idx] = (g_tlmm.in_out[idx] & 1u) | ((uint32_t)v & ~1u);
            } else {
                g_tlmm.in_out[idx] = v;
            }
            break;
        case 0x8:
            g_tlmm.intr_cfg[idx] = v;
            msm_tlmm_update_irq();
            break;
        case 0xc:
            /* Linux gpio-msm-v3 writes 0 to clear INTR_STATUS */
            g_tlmm.intr_status[idx] = v & 1u;
            msm_tlmm_update_irq();
            break;
        }
    }
}

static const MemoryRegionOps msm_tlmm_ops = {
    .read = msm_tlmm_read, .write = msm_tlmm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void msm_tlmm_init(MemoryRegion *sysmem, qemu_irq irq)
{
    memset(&g_tlmm, 0, sizeof(g_tlmm));
    g_tlmm.irq = irq;
    /* Active-low side buttons: 106 = Top/HotKey (172), 107 = Bottom/Back (158) */
    g_tlmm.in_out[106] = 1;
    g_tlmm.in_out[107] = 1;
    g_tlmm.rel_timer[0] = timer_new_ns(QEMU_CLOCK_VIRTUAL, msm_tlmm_rel_cb, (void *)0);
    g_tlmm.rel_timer[1] = timer_new_ns(QEMU_CLOCK_VIRTUAL, msm_tlmm_rel_cb, (void *)1);
    MemoryRegion *mr = g_new0(MemoryRegion, 1);
    memory_region_init_io(mr, NULL, &msm_tlmm_ops, NULL, "msm-tlmm", 0x4000);
    memory_region_add_subregion_overlap(sysmem, MSM_TLMM_BASE, mr, 10);
}

/* ------------------------------------------------------------------ */
/* Host input for the S3528, GPIO side keys and PM8226 power key. */
static void s3528_event(bool down, uint16_t x, uint16_t y);
static void pm8226_power_key(bool pressed);
typedef struct MsmTouch {
    uint32_t down, x, y, abs_x, abs_y, keys;
    uint32_t last_down, last_x, last_y, last_keys;
    bool dirty;
} MsmTouch;
static MsmTouch g_touch;

static void msm_touch_event(DeviceState *dev, QemuConsole *src, InputEvent *evt)
{
    MsmTouch *t = &g_touch;
    InputMoveEvent *mv;
    InputBtnEvent *btn;
    InputKeyEvent *key;
    switch (evt->type) {
    case INPUT_EVENT_KIND_ABS:
        mv = evt->u.abs.data;
        if (mv->axis == INPUT_AXIS_X) { t->abs_x = mv->value; }
        else if (mv->axis == INPUT_AXIS_Y) { t->abs_y = mv->value; }
        t->dirty = true;
        break;
    case INPUT_EVENT_KIND_BTN:
        btn = evt->u.btn.data;
        if (btn->button == INPUT_BUTTON_LEFT) { t->down = btn->down; t->dirty = true; }
        else if (btn->button == INPUT_BUTTON_RIGHT) {
            if (btn->down) { t->keys |= 2u; } else { t->keys &= ~2u; }
            t->dirty = true;
        }
        break;
    case INPUT_EVENT_KIND_KEY:
        key = evt->u.key.data;
        {
            QKeyCode qcode = qemu_input_key_value_to_qcode(key->key);
            uint32_t bit = 0;
            if (qcode == Q_KEY_CODE_1 || qcode == Q_KEY_CODE_F1) {
                bit = 1u; /* Top button: HotKey (Quick Settings) */
            } else if (qcode == Q_KEY_CODE_2 || qcode == Q_KEY_CODE_HOME ||
                       qcode == Q_KEY_CODE_RET || qcode == Q_KEY_CODE_F2) {
                bit = 2u; /* Middle button: Power/Home (App Launcher / Wake) */
            } else if (qcode == Q_KEY_CODE_3 || qcode == Q_KEY_CODE_ESC ||
                       qcode == Q_KEY_CODE_BACKSPACE || qcode == Q_KEY_CODE_F3) {
                bit = 4u; /* Bottom button: Back */
            }
            if (bit) {
                if (key->down) { t->keys |= bit; } else { t->keys &= ~bit; }
                if (bit == 1u) { msm_tlmm_set_gpio(106, !key->down); }
                if (bit == 4u) { msm_tlmm_set_gpio(107, !key->down); }
                t->dirty = true;
            }
        }
        break;
    default:
        break;
    }
}
static void msm_touch_sync(DeviceState *dev)
{
    MsmTouch *t = &g_touch;
    if (!t->dirty) { return; }
    t->dirty = false;
    t->x = ((uint64_t)t->abs_x * 320 + 16383) / 32767;
    t->y = ((uint64_t)t->abs_y * 320 + 16383) / 32767;
    if (t->x > 319) { t->x = 319; }
    if (t->y > 319) { t->y = 319; }
    if (t->down != t->last_down ||
        (t->down && (t->x != t->last_x || t->y != t->last_y))) {
        s3528_event(t->down, t->x, t->y);
    }
    if ((t->keys ^ t->last_keys) & 2) {
        pm8226_power_key(t->keys & 2);
    }
    t->last_x = t->x;
    t->last_y = t->y;
    t->last_down = t->down;
    t->last_keys = t->keys;
}
static const QemuInputHandler msm_touch_handler = {
    .name = "Synaptics S3528",
    .mask = INPUT_EVENT_MASK_BTN | INPUT_EVENT_MASK_ABS | INPUT_EVENT_MASK_KEY,
    .event = msm_touch_event,
    .sync = msm_touch_sync,
};
static void msm_touch_init(void)
{
    QemuInputHandlerState *h = qemu_input_handler_register(NULL, &msm_touch_handler);
    qemu_input_handler_activate(h);
}

#include "msm_peer.inc"
#include "msm_vhw.inc"
#include "msm_spmi.inc"
#include "msm_subsys.inc"
#include "msm_bcm4343.inc"
#include "msm_qmi_modem.inc"
#include "msm_qmi_sensors.inc"

static void msm8226_init(MachineState *machine)
{
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *ram = g_new(MemoryRegion, 1);
    MemoryRegion *tzrom = g_new(MemoryRegion, 1);
    DeviceState *gic, *cpudev;
    SysBusDevice *gicbus;
    DeviceState *regs, *uart, *scm;
    unsigned int smp_cpus = machine->smp.cpus;
    int i;

    g_smp_cpus = smp_cpus;

    if (machine->ram_size != MSM_RAM_SIZE) {
        warn_report("msm8226: RAM is fixed at 512MB (-m ignored)");
        machine->ram_size = MSM_RAM_SIZE;
    }

    memory_region_init_ram(ram, NULL, "msm8226.ddr", MSM_RAM_SIZE,
                           &error_fatal);
    g_ddr_ptr = memory_region_get_ram_ptr(ram);
    memory_region_add_subregion(sysmem, MSM_RAM_BASE, ram);

    /* Background SoC register file (lowest priority) */
    regs = qdev_new(TYPE_MSM_REGS);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(regs), &error_fatal);
    memory_region_add_subregion_overlap(
        sysmem, MSM_SOC_BASE,
        sysbus_mmio_get_region(SYS_BUS_DEVICE(regs), 0), -10);

    /* GIC */
    gic = qdev_new("arm_gic");
    qdev_prop_set_uint32(gic, "revision", 2);
    qdev_prop_set_uint32(gic, "num-cpu", smp_cpus);
    qdev_prop_set_uint32(gic, "num-irq", MSM_NUM_SPI + MSM_GIC_INTERNAL);
    qdev_prop_set_bit(gic, "has-security-extensions", false);
    gicbus = SYS_BUS_DEVICE(gic);
    sysbus_realize_and_unref(gicbus, &error_fatal);
    memory_region_add_subregion_overlap(
        sysmem, MSM_GIC_DIST, sysbus_mmio_get_region(gicbus, 0), 10);
    memory_region_add_subregion_overlap(
        sysmem, MSM_GIC_CPU, sysbus_mmio_get_region(gicbus, 1), 10);

    /* CPUs */
    for (i = 0; i < smp_cpus; i++) {
        Object *obj = object_new(machine->cpu_type);
        ARMCPU *cpu = ARM_CPU(obj);
        int ppibase = MSM_NUM_SPI + i * MSM_GIC_INTERNAL;

        cpudev = DEVICE(obj);
        object_property_set_int(obj, "cntfrq", 19200000 / msm_clock_div(), &error_fatal);
        object_property_set_int(obj, "mp-affinity", i, &error_fatal);
        object_property_set_bool(obj, "has_el3", true, &error_fatal);
        object_property_set_bool(obj, "has_el2", false, &error_fatal);
        if (i > 0) {
            object_property_set_bool(obj, "start-powered-off", true, &error_fatal);
        }
        object_property_set_link(obj, "memory", OBJECT(sysmem), &error_fatal);
        qdev_realize_and_unref(cpudev, NULL, &error_fatal);

        sysbus_connect_irq(gicbus, i,
                           qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(gicbus, i + smp_cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        qdev_connect_gpio_out(cpudev, GTIMER_PHYS,
                              qdev_get_gpio_in(gic, ppibase + 16 + 2));
        qdev_connect_gpio_out(cpudev, GTIMER_VIRT,
                              qdev_get_gpio_in(gic, ppibase + 16 + 3));
        qdev_connect_gpio_out(cpudev, GTIMER_SEC,
                              qdev_get_gpio_in(gic, ppibase + 29));
        msm_cpus[i] = cpu;
    }

    /* UART */
    uart = qdev_new(TYPE_MSM_HSL_UART);
    qdev_prop_set_chr(uart, "chardev", serial_hd(0));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(uart), &error_fatal);
    memory_region_add_subregion_overlap(
        sysmem, MSM_UART0, sysbus_mmio_get_region(SYS_BUS_DEVICE(uart), 0), 5);
    sysbus_connect_irq(SYS_BUS_DEVICE(uart), 0, qdev_get_gpio_in(gic, 109));

    /* TrustZone stub */
    memory_region_init_rom(tzrom, NULL, "msm8226.tz", 0x1000, &error_fatal);
    memory_region_add_subregion_overlap(sysmem, MSM_TZ_ROM, tzrom, 5);
    rom_add_blob_fixed("tz-vectors", tz_stub, sizeof(tz_stub), MSM_TZ_ROM);
    rom_add_blob_fixed("tz-handler", tz_handler, sizeof(tz_handler),
                       MSM_TZ_ROM + 0x40);
    scm = qdev_new(TYPE_MSM_SCM);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(scm), &error_fatal);
    memory_region_add_subregion_overlap(
        sysmem, MSM_TZ_SVC, sysbus_mmio_get_region(SYS_BUS_DEVICE(scm), 0), 5);

    /* Shared memory (overlays DDR; the kernel carves this out via the DT) */
    {
        DeviceState *smem = qdev_new(TYPE_MSM_SMEM);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(smem), &error_fatal);
        memory_region_add_subregion_overlap(
            sysmem, MSM_SMEM_BASE,
            sysbus_mmio_get_region(SYS_BUS_DEVICE(smem), 0), 20);
        MSM_SMEM(smem)->rpm_irq = qdev_get_gpio_in(gic, 168);
        /* APCS IPC doorbell (0xf9011008) */
        {
            MemoryRegion *ipc = g_new(MemoryRegion, 1);
            memory_region_init_io(ipc, NULL, &msm_ipc_ops, NULL,
                                  "msm-apcs-ipc", 4);
            memory_region_add_subregion_overlap(sysmem, 0xf9011008, ipc, 20);
        }
    }

    /* MDSS interrupt (SPI 72), vsync/done timers and the scan-out console */
    {
        MsmFbConState *fb = g_new0(MsmFbConState, 1);

        g_mdss.irq = qdev_get_gpio_in(gic, 72);
        g_mdss.vsync = timer_new_ns(QEMU_CLOCK_VIRTUAL, mdss_vsync_cb, NULL);
        g_mdss.done = timer_new_ns(QEMU_CLOCK_VIRTUAL, mdss_done_cb, NULL);
        fb->base = 0x1fe00000;
        fb->con = graphic_console_init(NULL, 0, &msm_fbcon_ops, fb);
        qemu_console_resize(fb->con, FB_W, FB_H);
        android_refresh = timer_new_ms(QEMU_CLOCK_VIRTUAL, android_frame, fb);
        timer_mod(android_refresh, 33);
    }

    /* Adreno 305 GPU @0xfdb00000, irq SPI 33 */
    msm_a3xx_init(sysmem, 0xfdb00000, qdev_get_gpio_in(gic, 33),
                  g_ddr_ptr, MSM_RAM_SIZE);
    msm_tlmm_init(sysmem, qdev_get_gpio_in(gic, 208));
    msm_touch_init();
    w120l_peer_init(sysmem);
    msm_vhw_init(sysmem, OBJECT(machine));
    msm_spmi_init(sysmem, qdev_get_gpio_in(gic, 190), qdev_get_gpio_in(gic, 97),
                  qdev_get_gpio_in(gic, 99));
    msm_subsys_init(sysmem, gic);
    if (getenv("W120L_BCM4343")) {
        bcm4343_init(sysmem, gic);
    }
    msm_qmi_modem_init();
    msm_qmi_sensors_init();

    /* QTimer (clockevent): phys irq SPI 8, virt irq SPI 7 */
    {
        DeviceState *qt = qdev_new(TYPE_MSM_QTIMER);
        SysBusDevice *qb = SYS_BUS_DEVICE(qt);
        sysbus_realize_and_unref(qb, &error_fatal);
        memory_region_add_subregion_overlap(sysmem, 0xf9020000,
                                            sysbus_mmio_get_region(qb, 0), 8);
        memory_region_add_subregion_overlap(sysmem, 0xf9021000,
                                            sysbus_mmio_get_region(qb, 1), 8);
        memory_region_add_subregion_overlap(sysmem, 0xf9022000,
                                            sysbus_mmio_get_region(qb, 2), 8);
        sysbus_connect_irq(qb, 0, qdev_get_gpio_in(gic, 8));
        sysbus_connect_irq(qb, 1, qdev_get_gpio_in(gic, 7));
    }

    /* eMMC: standard SDHCI at 0xf9824900 (sdhci-msm), card from -drive if=sd */
    {
        DeviceState *sdhci = qdev_new("generic-sdhci");
        DriveInfo *di = drive_get(IF_SD, 0, 0);

        qdev_prop_set_uint8(sdhci, "sd-spec-version", 3);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(sdhci), &error_fatal);
        g_sdhc.sd_mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(sdhci), 0);
        g_sdhc.pwr_irq = qdev_get_gpio_in(gic, 138);
        memory_region_init_io(&g_sdhc.wrap, NULL, &sdhc_wrap_ops, &g_sdhc,
                              "msm-sdhc-wrap", 0x120);
        memory_region_init_io(&g_sdhc.core, NULL, &sdhc_core_ops, &g_sdhc,
                              "msm-sdhc-core", 0x800);
        memory_region_add_subregion_overlap(sysmem, 0xf9824900,
                                            &g_sdhc.wrap, 8);
        memory_region_add_subregion_overlap(sysmem, 0xf9824000,
                                            &g_sdhc.core, 8);
        sysbus_connect_irq(SYS_BUS_DEVICE(sdhci), 0,
                           qdev_get_gpio_in(gic, 123));
        if (di) {
            DeviceState *card = qdev_new(TYPE_SD_CARD);
            qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(di),
                                    &error_fatal);
            qdev_realize_and_unref(card,
                                   qdev_get_child_bus(sdhci, "sd-bus"),
                                   &error_fatal);
        }
    }

    /* Kernel boot (zImage @ 0x8000, DTB passed in r2) */
    msm_binfo.loader_start = MSM_RAM_BASE;
    msm_binfo.ram_size = MSM_RAM_SIZE;
    msm_binfo.board_id = -1;
    msm_binfo.psci_conduit = QEMU_PSCI_CONDUIT_DISABLED;
    msm_binfo.secure_boot = false;
    msm_binfo.write_secondary_boot = msm_write_secondary_boot;
    msm_binfo.secondary_cpu_reset_hook = msm_secondary_cpu_reset;
    arm_load_kernel(msm_cpus[0], machine, &msm_binfo);
    for (i = 0; i < smp_cpus; i++) {
        /* must run after arm_load_kernel's own reset hook */
        qemu_register_reset(msm_cpu_reset_hook, msm_cpus[i]);
    }
}

static void msm8226_machine_init(MachineClass *mc)
{
    mc->desc = "LG Watch W120L (Qualcomm MSM8226/8926 w2revb)";
    mc->init = msm8226_init;
    mc->max_cpus = 4;
    mc->default_cpus = 1;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a7");
    mc->default_ram_size = MSM_RAM_SIZE;
    mc->ignore_memory_transaction_failures = true;
}

DEFINE_MACHINE("lg-w120l", msm8226_machine_init)

static void msm8226_register_types(void)
{
    type_register_static(&msm_regs_info);
    type_register_static(&msm_uart_info);
    type_register_static(&msm_scm_info);
    type_register_static(&msm_smem_info);
    type_register_static(&msm_qtimer_info);
}

type_init(msm8226_register_types)

