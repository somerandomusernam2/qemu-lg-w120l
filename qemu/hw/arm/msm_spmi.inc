/*
 * Qualcomm MSM8226/PM8226 Hardware Emulation for Battery, Charger, VADC/IADC,
 * and TI BQ27421 Fuel Gauge (over QUP I2C1 @0xf9925000).
 *
 * All dynamic values come live from g_vhw.p (updated via QMP /machine/w120l-hw)
 * so the unmodified Linux kernel drivers (spmi-pmic-arb, qpnp-revid, qpnp-vadc,
 * qpnp-iadc, qpnp-adc-tm, qpnp-charger, i2c-qup, bq27421_battery) and unmodified
 * webOS powerd/Watch UI reflect live battery %, voltage, temperature, and charger
 * state with ZERO OS image modifications.
 */

/* ================================================================== */
/* 1. SPMI PMIC Arbiter v1 (core @0xfc4cf000, intr @0xfc4cb000,       */
/*    cnfg @0xfc4ca000, GIC SPI 190) + PM8226 Peripherals             */
/* ================================================================== */

#define SPMI_CORE_BASE 0xfc4cf000
#define SPMI_INTR_BASE 0xfc4cb000
#define SPMI_CNFG_BASE 0xfc4ca000
#define SPMI_MAX_APID  64

typedef struct MsmSpmiState {
    uint8_t  pmic_regs[2][0x10000];  /* slave 0 & slave 1 backing store */
    uint32_t wdata[8][2];            /* per-channel WDATA0/1 */
    uint32_t rdata[8][2];            /* per-channel RDATA0/1 */
    uint32_t status[8];              /* per-channel STATUS */

    /* Binary mapping tree in cnfg (up to 256 nodes) */
    uint32_t map_tbl[256];
    uint16_t apid_to_ppid[SPMI_MAX_APID];
    int      num_apids;

    /* Interrupt controller (intr @0xfc4cb000) */
    uint32_t acc_en[256];
    uint32_t irq_sts[256];
    qemu_irq irq;
    bool     trace;

    /* Tracked VADC/IADC/ADC-TM selected channels */
    uint8_t  vadc_chan;
    uint8_t  adctm_chan;
    uint8_t  iadc_chan;
    int32_t  last_batt_chg;
    int32_t  last_batt_pct;
    QEMUTimer *bq_irq_timer;
} MsmSpmiState;

static MsmSpmiState g_spmi;

/* Build a Qualcomm SPMI binary decision tree mapping ppid[] -> apid (0..n-1) */
static uint8_t spmi_build_tree_rec(const uint16_t *ppids, const uint8_t *apids,
                                   int n, int bit, uint32_t *tbl, int *next_node)
{
    if (n <= 0) { return 0; }
    if (n == 1) { return apids[0]; }

    /* Find highest bit <= bit where ppids actually differ */
    int b = bit;
    while (b >= 0) {
        int c0 = 0, c1 = 0;
        for (int i = 0; i < n; i++) {
            if (ppids[i] & (1u << b)) { c1++; } else { c0++; }
        }
        if (c0 > 0 && c1 > 0) { break; }
        b--;
    }
    if (b < 0) { return apids[0]; }

    int node = (*next_node)++;
    uint16_t p0[SPMI_MAX_APID], p1[SPMI_MAX_APID];
    uint8_t  a0[SPMI_MAX_APID], a1[SPMI_MAX_APID];
    int n0 = 0, n1 = 0;
    for (int i = 0; i < n; i++) {
        if (ppids[i] & (1u << b)) { p1[n1] = ppids[i]; a1[n1] = apids[i]; n1++; }
        else                       { p0[n0] = ppids[i]; a0[n0] = apids[i]; n0++; }
    }

    uint32_t val = ((uint32_t)b << 18);
    if (n0 == 1) {
        val |= ((uint32_t)a0[0] << 9);           /* branch0 leaf (bit 17 = 0) */
    } else {
        uint8_t ch0 = spmi_build_tree_rec(p0, a0, n0, b - 1, tbl, next_node);
        val |= (1u << 17) | ((uint32_t)ch0 << 9);
    }
    if (n1 == 1) {
        val |= ((uint32_t)a1[0]);                /* branch1 leaf (bit 8 = 0) */
    } else {
        uint8_t ch1 = spmi_build_tree_rec(p1, a1, n1, b - 1, tbl, next_node);
        val |= (1u << 8) | (uint32_t)ch1;
    }
    tbl[node] = val;
    return (uint8_t)node;
}

static int spmi_find_apid(uint16_t ppid)
{
    for (int i = 0; i < g_spmi.num_apids; i++) {
        if (g_spmi.apid_to_ppid[i] == ppid) { return i; }
    }
    return -1;
}

static void spmi_update_irq(void)
{
    int level = 0;
    for (int a = 0; a < g_spmi.num_apids; a++) {
        if ((g_spmi.acc_en[a] & 1u) && (g_spmi.irq_sts[a] & 0xffu)) {
            level = 1;
            break;
        }
    }
    if (g_spmi.irq) {
        qemu_set_irq(g_spmi.irq, level);
    }
}

static void spmi_raise_periph_irq(uint16_t ppid, uint8_t bitmask)
{
    int apid = spmi_find_apid(ppid);
    if (apid < 0) { return; }
    uint8_t sid = (ppid >> 8) & 1;
    uint16_t base = (ppid & 0xff) << 8;
    /* Latch status into peripheral INT_LATCHED_STS (+0x18) and PIC IRQ_STATUS */
    g_spmi.pmic_regs[sid][base + 0x18] |= bitmask;
    /* Only enabled peripheral sources propagate to the arbiter. */
    g_spmi.irq_sts[apid] |= bitmask & g_spmi.pmic_regs[sid][base + 0x15];
    spmi_update_irq();
}

/* Compute VADC code for a given channel:
 *   0x09 (ref_625mv):  625 mV  -> 0x6000 (24576)
 *   0x0a (ref_1250mv): 1250 mV -> 0x8000 (32768)
 *   0x0e (gnd_ref):    0 mV    -> 0x4000 (16384)
 *   0x0f (vdd_vadc):   1800 mV -> 0x9c28 (39976) */
static uint16_t spmi_vadc_code(uint8_t ch)
{
    int32_t mv = 625;
    switch (ch) {
    case 0x00: /* usb_in (pre-div 1/10): 5000mV when charging, else 0mV */
        mv = g_vhw.p.batt_charging ? 500 : 0;
        break;
    case 0x02: /* vchg_sns (pre-div 1/6) */
        mv = g_vhw.p.batt_charging ? 833 : 0;
        break;
    case 0x05: /* vcoin (pre-div 1/3) */
        mv = 1000;
        break;
    case 0x06: /* vbat_sns (pre-div 1/3): batt_mv / 3 */
    case 0x07: /* vph_pwr  (pre-div 1/3) */
        mv = g_vhw.p.batt_mv / 3;
        break;
    case 0x08: /* die_temp: ~2mV/K -> 300K ~ 600mV */
        mv = 600 + (g_vhw.p.batt_temp_x10 - 250) / 5;
        break;
    case 0x09: /* ref_625mv */
    case 0x0c: /* ref_buf_625mv */
        return 0x6000;
    case 0x0a: /* ref_1250mv */
        return 0x8000;
    case 0x0e: /* gnd_ref */
        return 0x4000;
    case 0x0f: /* vdd_vadc (1.8V) */
        return 0x9c28;
    case 0x30: { /* LG battery NTC. Invert the driver's ratiometric scale. */
        static const int16_t ntc_mv[] = {
            1668, 1571, 1431, /* -30, -20 and -10 C */
            1255, 1236, 1217, 1197, 1177, 1159, 1139, 1120, 1100, 1080,
            1061, 1042, 1023, 1003, 984, 966, 947, 928, 910, 892,
            874, 857, 840, 823, 806, 790, 774, 758, 743, 728,
            713, 699, 685, 671, 658, 645, 632, 620, 608, 597,
            585, 574, 564, 554, 544, 533, 525, 516, 507, 499,
            490, 482, 475, 467, 460, 453, 446, 440, 434, 428,
            422, 416, 411, 405, 400, 395, 391, 386, 382, 378,
            373, 369, 366, 362, 358, 355, 352, 348, 345, 342
        };
        int t = CLAMP(g_vhw.p.batt_temp_x10, -300, 790);
        int step = t < 0 ? 100 : 10;
        int offset = t < 0 ? t + 300 : t;
        int i = (t < 0 ? 0 : 3) + offset / step;
        mv = ntc_mv[i];
        if (offset % step) {
            mv -= DIV_ROUND_UP((mv - ntc_mv[i + 1]) * (offset % step), step);
        }
        /* The VADC driver uses 0x6000 as the low calibration point. */
        return 0x6000 + DIV_ROUND_UP(mv * (0x9c28 - 0x6000), 1800);
    }
    case 0x14: /* pa_therm0 */
    case 0x17: /* pa_therm1 */
    case 0xb2: /* xo_therm */
    {
        mv = 758;
        return (uint16_t)(24576 + (mv * 8192) / 1250);
    }
    case 0x31: /* batt_id (ratiometric): ~0.9V = valid LG battery */
        mv = 900;
        break;
    default:
        mv = 625;
        break;
    }
    int32_t code = 16384 + (mv * 16384) / 1250;
    if (code < 0) { code = 0; }
    if (code > 0x9fff) { code = 0x9fff; }
    return (uint16_t)code;
}

/* PM8226 register read */
static uint8_t pm8226_reg_read(uint8_t sid, uint16_t addr)
{
    uint16_t periph = addr & 0xff00;
    uint8_t  off    = addr & 0x00ff;

    if (sid > 1) { return 0; }

    /* Common peripheral ID registers on slave 0 */
    if (sid == 0) {
        switch (periph) {
        case 0x0100: /* REVID */
            switch (off) {
            case 0x00: return 0x00; /* rev1 */
            case 0x01: return 0x01; /* rev2 */
            case 0x02: return 0x00; /* rev3 */
            case 0x03: return 0x02; /* rev4 (v2.1) */
            case 0x04: return 0x51; /* TYPE = REVID */
            case 0x05: return 0x04; /* SUBTYPE = PM8226 */
            case 0x08: return 0x00;
            }
            break;

        case 0x0800: /* PON */
            if (off == 0x04) { return 0x01; }
            if (off == 0x05) { return 0x01; }
            if (off == 0x10) { return g_spmi.pmic_regs[0][0x810]; }
            break;

        case 0x1000: /* SMBBP CHGR (PM8226 subtype 0x31) */
            if (off == 0x04) { return 0x01; }
            if (off == 0x05) { return 0x31; }
            if (off == 0x08) { return 0x80; } /* CHG_OPTION: internal */
            if (off == 0x0b) { return g_vhw.p.batt_charging ? 0x02 : 0x00; } /* CHG_STATUS */
            if (off == 0x10) { /* INT_RT_STS */
                if (!g_vhw.p.batt_charging) { return 0x00; }
                return (g_vhw.p.batt_pct >= 100) ? 0x80 : 0x20; /* CHG_DONE : FAST_CHG_ON */
            }
            if (off == 0x49) { return 0x80; } /* CHG_CTRL enabled */
            break;

        case 0x1100: /* SMBBP BUCK (PM8226 subtype 0x32) */
            if (off == 0x04) { return 0x01; }
            if (off == 0x05) { return 0x32; }
            if (off == 0x10) { return 0x00; }
            break;

        case 0x1200: /* SMBBP BAT_IF (PM8226 subtype 0x33) */
            if (off == 0x04) { return 0x01; }
            if (off == 0x05) { return 0x33; }
            if (off == 0x08) { return 0x80; } /* BAT_IF_PRES_STATUS: bit 7 = BATT_PRES */
            if (off == 0x10) { return 0x07; } /* BATT_PRES | BAT_TEMP_OK | BAT_FET_ON */
            break;

        case 0x1300: /* SMBBP USB_CHGPTH (PM8226 subtype 0x34) */
            if (off == 0x04) { return 0x01; }
            if (off == 0x05) { return 0x34; }
            if (off == 0x08) { return g_vhw.p.batt_charging ? 0xc0 : 0x00; } /* USB_CHG_PTH_STS */
            if (off == 0x10) { return g_vhw.p.batt_charging ? 0x03 : 0x00; } /* COARSE_DET | USBIN_VALID */
            break;

        case 0x1500: /* SMBBP BOOST (PM8226 subtype 0x36) */
            if (off == 0x04) { return 0x01; }
            if (off == 0x05) { return 0x36; }
            break;

        case 0x1600: /* SMBBP MISC (PM8226 subtype 0x37) */
            if (off == 0x04) { return 0x01; }
            if (off == 0x05) { return 0x37; }
            break;

        case 0x2400: /* TEMP_ALARM */
            if (off == 0x04) { return 0x09; } /* TYPE = TEMP_ALARM */
            if (off == 0x05) { return 0x01; } /* SUBTYPE = GEN1 */
            if (off == 0x08) { return 0x00; } /* stage 0 (normal) */
            break;

        case 0x3100: /* QPNP VADC */
        case 0x3400: /* QPNP ADC_TM */
        {
            uint8_t ch = (periph == 0x3100) ? g_spmi.vadc_chan : g_spmi.adctm_chan;
            uint16_t code = spmi_vadc_code(ch);
            switch (off) {
            case 0x00: return 0x00; /* REV1 */
            case 0x01: return 0x01; /* REV2 */
            case 0x02: return 0x00;
            case 0x03: return 0x01;
            case 0x04: return 0x08; /* TYPE = ADC */
            case 0x05: return (periph == 0x3100) ? 0x01 : 0x02; /* VADC / ADC_TM */
            case 0x08: return 0x01; /* STATUS1: EOC = 1! */
            case 0x09: return 0x00; /* STATUS2 */
            case 0x46: return 0x80; /* EN_CTL1 */
            case 0x60: return (uint8_t)(code & 0xff); /* DATA0 */
            case 0x61: return (uint8_t)(code >> 8);   /* DATA1 */
            case 0xe1: return 0x01; /* COMP_ID / trim */
            }
            break;
        }

        case 0x3600: /* QPNP IADC */
        {
            /* 16-bit signed current ADC: gain=0x4000, offset=0x0000 */
            uint16_t code;
            if (g_spmi.iadc_chan == 2) {
                code = 0x4000; /* gain ref (17.857mV) */
            } else if (g_spmi.iadc_chan == 3 || g_spmi.iadc_chan == 4) {
                code = 0x0000; /* offset ref (0mV) */
            } else {
                /* 10mOhm rsense: +400mA -> +4mV, -120mA -> -1.2mV */
                int16_t cur = g_vhw.p.batt_charging ? -3600 : 1100;
                code = (uint16_t)cur;
            }
            switch (off) {
            case 0x00: return 0x00;
            case 0x01: return 0x01;
            case 0x04: return 0x08; /* TYPE = ADC */
            case 0x05: return 0x03; /* SUBTYPE = IADC */
            case 0x08: return 0x01; /* STATUS1: EOC = 1 */
            case 0x46: return 0x80;
            case 0x60: return (uint8_t)(code & 0xff);
            case 0x61: return (uint8_t)(code >> 8);
            }
            break;
        }

        case 0x6000: /* QPNP RTC RW */
            if (off == 0x04) { return 0x06; } /* TYPE = RTC */
            if (off == 0x05) { return 0x01; } /* SUBTYPE = RTC_RW */
            if (off == 0x46) { return 0x80; } /* EN_CTL1 = enabled */
            if (off >= 0x48 && off <= 0x4b) {
                uint32_t now = (uint32_t)time(NULL);
                return (uint8_t)((now >> ((off - 0x48) * 8)) & 0xff);
            }
            break;

        case 0x6100: /* QPNP RTC ALARM */
            if (off == 0x04) { return 0x06; }
            if (off == 0x05) { return 0x03; }
            break;
        }
    }

    return g_spmi.pmic_regs[sid][addr];
}

static void pm8226_reg_write(uint8_t sid, uint16_t addr, uint8_t val)
{
    uint16_t periph = addr & 0xff00;
    uint8_t  off    = addr & 0x00ff;

    if (sid > 1) { return; }
    if (off == 0x15 || off == 0x16) {
        uint8_t *enabled = &g_spmi.pmic_regs[sid][periph + 0x15];
        if (off == 0x15) {
            *enabled |= val;
        } else {
            *enabled &= ~val;
        }
        return;
    }
    g_spmi.pmic_regs[sid][addr] = val;

    if (sid == 0) {
        if (periph == 0x3100 && off == 0x48) {
            g_spmi.vadc_chan = val;
        } else if (periph == 0x3400 && off == 0x48) {
            g_spmi.adctm_chan = val;
        } else if (periph == 0x3600 && off == 0x48) {
            g_spmi.iadc_chan = val;
        } else if (off == 0x14) {
            /* INT_LATCHED_CLR */
            g_spmi.pmic_regs[sid][periph + 0x18] &= ~val;
        }
    }
}

/* SPMI CORE @0xfc4cf000 */
static uint64_t spmi_core_read(void *opaque, hwaddr off, unsigned size)
{
    if (off >= 0x800 && off < 0xc00) {
        int ch = (int)((off - 0x800) >> 7);
        hwaddr reg = (off - 0x800) & 0x7f;
        if (ch < 8) {
            switch (reg) {
            case 0x08: return g_spmi.status[ch];
            case 0x10: return g_spmi.wdata[ch][0];
            case 0x14: return g_spmi.wdata[ch][1];
            case 0x18: return g_spmi.rdata[ch][0];
            case 0x1c: return g_spmi.rdata[ch][1];
            }
        }
    }
    return 0;
}

static void spmi_core_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (off >= 0x800 && off < 0xc00) {
        int ch = (int)((off - 0x800) >> 7);
        hwaddr reg = (off - 0x800) & 0x7f;
        if (ch >= 8) { return; }
        switch (reg) {
        case 0x10: g_spmi.wdata[ch][0] = (uint32_t)val; break;
        case 0x14: g_spmi.wdata[ch][1] = (uint32_t)val; break;
        case 0x00: {
            /* PMIC_ARB_CMD */
            uint32_t cmd = (uint32_t)val;
            uint32_t opc = (cmd >> 27) & 0x1f;
            uint8_t  sid = (cmd >> 20) & 0x0f;
            uint16_t addr = (cmd >> 4) & 0xffff;
            uint32_t len = (cmd & 0x07) + 1;

            if (opc == 0x0d || opc == 0x0f || opc == 0x01) {
                /* READ */
                uint8_t buf[8] = { 0 };
                for (uint32_t i = 0; i < len; i++) {
                    buf[i] = pm8226_reg_read(sid, (uint16_t)(addr + i));
                }
                g_spmi.rdata[ch][0] = ldl_le_p(buf);
                g_spmi.rdata[ch][1] = ldl_le_p(buf + 4);
                g_spmi.status[ch] = 0x1; /* DONE */
                if (g_spmi.trace) {
                    fprintf(stderr, "[spmi] R sid=%u addr=%04x len=%u -> %08x\n",
                            sid, addr, len, g_spmi.rdata[ch][0]);
                }
            } else {
                /* WRITE / ZERO_WRITE */
                uint8_t buf[8] = { 0 };
                stl_le_p(buf, g_spmi.wdata[ch][0]);
                stl_le_p(buf + 4, g_spmi.wdata[ch][1]);
                for (uint32_t i = 0; i < len; i++) {
                    pm8226_reg_write(sid, (uint16_t)(addr + i),
                                     (opc == 0x10) ? 0 : buf[i]);
                }
                g_spmi.status[ch] = 0x1; /* DONE */
                if (g_spmi.trace) {
                    fprintf(stderr, "[spmi] W sid=%u addr=%04x len=%u <- %08x\n",
                            sid, addr, len, g_spmi.wdata[ch][0]);
                }
            }
            break;
        }
        }
    }
}

/* SPMI INTR @0xfc4cb000:
 *   0x000..0x1ff: OWNER_ACC_STATUS (EE * 0x20 + 4*(apid/32))
 *   0x200..0x5ff: ACC_ENABLE (256 APIDs -> 0x200 + 4*apid)
 *   0x600..0x9ff: IRQ_STATUS (0x600 + 4*apid)
 *   0xa00..0xdff: IRQ_CLEAR  (0xa00 + 4*apid)
 */
static uint64_t spmi_intr_read2(void *opaque, hwaddr off, unsigned size)
{
    if (off < 0x200) {
        int ee = (int)(off / 0x20);
        int w  = (int)((off % 0x20) / 4);
        if (ee == 0 && w < 8) {
            uint32_t mask = 0;
            for (int b = 0; b < 32; b++) {
                int a = w * 32 + b;
                if (a < g_spmi.num_apids && (g_spmi.acc_en[a] & 1u) &&
                    (g_spmi.irq_sts[a] & 0xffu)) {
                    mask |= (1u << b);
                }
            }
            return mask;
        }
        return 0;
    } else if (off < 0x600) {
        int a = (int)((off - 0x200) >> 2);
        return (a < 256) ? g_spmi.acc_en[a] : 0;
    } else if (off < 0xa00) {
        int a = (int)((off - 0x600) >> 2);
        return (a < 256) ? g_spmi.irq_sts[a] : 0;
    }
    return 0;
}

static void spmi_intr_write2(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (off >= 0x200 && off < 0x600) {
        int a = (int)((off - 0x200) >> 2);
        if (a < 256) {
            g_spmi.acc_en[a] = (uint32_t)val;
            spmi_update_irq();
        }
    } else if (off >= 0xa00 && off < 0xe00) {
        int a = (int)((off - 0xa00) >> 2);
        if (a < 256) {
            g_spmi.irq_sts[a] &= ~((uint32_t)val);
            spmi_update_irq();
        }
    }
}

/* SPMI CNFG @0xfc4ca000:
 *   0x700..0xaff: PMIC_ARB_PERIPH_OWNER(0..255) -> all owned by EE 0 (APPS)
 *   0xb00..0xeff: SPMI_MAPPING_TABLE_REG(0..255)
 */
static uint64_t spmi_cnfg_read(void *opaque, hwaddr off, unsigned size)
{
    if (off >= 0xb00 && off < 0xf00) {
        return g_spmi.map_tbl[(off - 0xb00) >> 2];
    }
    if (off >= 0x700 && off < 0xb00) {
        return 0; /* EE 0 = APPS owns all peripherals */
    }
    return 0;
}

static void spmi_cnfg_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
}

static const MemoryRegionOps spmi_core_ops = {
    .read = spmi_core_read, .write = spmi_core_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};
static const MemoryRegionOps spmi_intr_ops = {
    .read = spmi_intr_read2, .write = spmi_intr_write2,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};
static const MemoryRegionOps spmi_cnfg_ops = {
    .read = spmi_cnfg_read, .write = spmi_cnfg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* ================================================================== */
/* 2. QUP I2C1 (@0xf9925000, SPI 97) + TI BQ27421 Fuel Gauge (0x55)   */
/* ================================================================== */

#define QUP_I2C1_BASE 0xf9925000

typedef struct MsmQupI2c {
    uint32_t cfg, state, io_mode, op, err_flags, err_en;
    uint32_t mx_out, mx_in, mx_rd, mx_wr, i2c_clk, i2c_sts;

    /* I2C transaction parser state */
    uint8_t  cur_addr;
    bool     is_read;
    bool     have_reg;
    bool     xfer_pending;
    uint8_t  reg_addr;
    uint16_t bq_ctrl_subcmd;

    /* IN FIFO of 16-bit tagged words (packed 2 per 32-bit read) */
    uint16_t in_q[256];
    uint32_t in_r, in_w;

    qemu_irq irq;
    bool     trace;
} MsmQupI2c;

static MsmQupI2c g_qup;

/* TI BQ27421 Fuel Gauge register read (0x55) backed live by g_vhw.p */
static uint8_t bq27421_read_byte(uint8_t reg)
{
    uint16_t w = 0;
    uint8_t base = reg & ~1u;
    switch (base) {
    case 0x00: /* Control / ControlStatus */
        if (g_qup.bq_ctrl_subcmd == 0x0001) {
            w = 0x0421; /* DEVICE_TYPE = BQ27421 */
        } else if (g_qup.bq_ctrl_subcmd == 0x0002) {
            w = 0x0109; /* FW_VERSION */
        } else {
            w = 0x2000; /* CONTROL_STATUS: SS (bit 13) = sealed */
        }
        break;
    case 0x02: /* Temperature (0.1 K) */
        w = (uint16_t)(g_vhw.p.batt_temp_x10 + 2731);
        break;
    case 0x04: /* Voltage (mV) */
        w = (uint16_t)g_vhw.p.batt_mv;
        break;
    case 0x06: /* Flags: bit3=BATT_DET, bit0=DSG, bit9=FC */
        w = 0x0008;
        if (!g_vhw.p.batt_charging) { w |= 0x0001; }
        if (g_vhw.p.batt_pct >= 100) { w |= 0x0200; }
        break;
    case 0x08: /* NominalAvailableCapacity (mAh) */
    case 0x0c: /* RemainingCapacity (mAh) */
        w = (uint16_t)((g_vhw.p.batt_pct * 700) / 100);
        break;
    case 0x0a: /* FullAvailableCapacity */
    case 0x0e: /* FullChargeCapacity */
        w = 700;
        break;
    case 0x10: /* AverageCurrent (mA, signed) */
    case 0x26: /* Driver reads 0x26 for current/status */
        w = (uint16_t)(int16_t)(g_vhw.p.batt_charging ? 350 : -120);
        break;
    case 0x1c: /* StateOfCharge (kernel scales raw * 100 / 96, capped at 100) */
        if (g_vhw.p.batt_pct >= 100) {
            w = 96;
        } else if (g_vhw.p.batt_pct <= 0) {
            w = 0;
        } else {
            w = (uint16_t)((g_vhw.p.batt_pct * 96 + 50) / 100);
        }
        break;
    case 0x1e: /* InternalTemperature */
        w = (uint16_t)(g_vhw.p.batt_temp_x10 + 2731);
        break;
    case 0x20: /* StateOfHealth */
        w = 0x0064; /* 100% */
        break;
    default:
        w = 0;
        break;
    }
    return (reg & 1u) ? (uint8_t)(w >> 8) : (uint8_t)(w & 0xff);
}

#include "msm_s3528.inc"

static MsmQupI2c g_touch_qup;

static void pm8226_power_key(bool pressed)
{
    g_spmi.pmic_regs[0][0x810] = pressed;
    spmi_raise_periph_irq(0x008, 1);
}

static void qup_push_in(MsmQupI2c *bus, uint16_t entry)
{
    if (bus->in_w - bus->in_r < ARRAY_SIZE(bus->in_q)) {
        bus->in_q[bus->in_w++ % ARRAY_SIZE(bus->in_q)] = entry;
    }
}

static void qup_process_tag(MsmQupI2c *bus, uint16_t entry)
{
    uint16_t tag = entry & 0xff00;
    uint8_t  dat = (uint8_t)(entry & 0xff);

    switch (tag) {
    case 0x0000: /* NOP */
        break;
    case 0x0100: /* START (addr<<1 | rw) */
        bus->cur_addr = dat >> 1;
        bus->is_read  = (dat & 1) != 0;
        if (!bus->is_read) {
            bus->have_reg = false;
        }
        break;
    case 0x0200: /* DATA */
    case 0x0300: /* STOP (last write byte + STOP) */
        if (bus == &g_touch_qup && bus->cur_addr == 0x20) {
            if (!bus->have_reg) {
                bus->reg_addr = dat;
                bus->have_reg = true;
            } else {
                s3528_write(bus->reg_addr++, dat);
            }
        } else if (bus == &g_qup && bus->cur_addr == 0x55) {
            if (!bus->have_reg) {
                bus->reg_addr = dat;
                bus->have_reg = true;
            } else {
                if (bus->reg_addr == 0x00) {
                    bus->bq_ctrl_subcmd = (bus->bq_ctrl_subcmd & 0xff00) | dat;
                } else if (bus->reg_addr == 0x01) {
                    bus->bq_ctrl_subcmd = (bus->bq_ctrl_subcmd & 0x00ff) | ((uint16_t)dat << 8);
                }
                bus->reg_addr++;
            }
        }
        break;
    case 0x0400: /* REC (read 'dat' bytes, 0 == 256) */
    {
        uint32_t cnt = dat ? dat : 256;
        for (uint32_t i = 0; i < cnt; i++) {
            uint8_t b = 0;
            if (bus == &g_touch_qup && bus->cur_addr == 0x20) {
                b = s3528_read(bus->reg_addr++, i, cnt);
            } else if (bus == &g_qup && bus->cur_addr == 0x55) {
                b = bq27421_read_byte(bus->reg_addr++);
            }
            uint16_t rtag = (i + 1 == cnt) ? 0x0600 : 0x0500; /* STOP vs DATA */
            qup_push_in(bus, rtag | b);
        }
        break;
    }
    }
}

static void qup_update_irq(MsmQupI2c *bus)
{
    if (bus->irq) {
        int lvl = (bus->op & (0x100u | 0x200u | 0x400u | 0x800u)) != 0;
        qemu_set_irq(bus->irq, lvl);
    }
}

static uint64_t qup_i2c_read(void *opaque, hwaddr off, unsigned size)
{
    MsmQupI2c *bus = opaque;
    switch (off) {
    case 0x000: return bus->cfg;
    case 0x004: return bus->state | 0x14u; /* STATE_VALID (0x4) | I2C_MAST_GEN (0x10) */
    case 0x008: return bus->io_mode;
    case 0x018: {
        uint32_t op = bus->op;
        if (bus->in_w == bus->in_r) {
            op &= ~(0x200u | 0x020u); /* clear IN_SVC / IN_NOT_EMPTY */
        } else {
            op |= 0x020u; /* IN_FIFO_NOT_EMPTY */
        }
        op |= 0x010u; /* OUT_FIFO_EMPTY */
        return op;
    }
    case 0x01c: return bus->err_flags;
    case 0x020: return bus->err_en;
    case 0x100: return bus->mx_out;
    case 0x150: return bus->mx_wr;
    case 0x200: return bus->mx_in;
    case 0x208: return bus->mx_rd;
    case 0x218: {
        /* IN_FIFO: pack up to two 16-bit tagged entries into 32-bit word */
        uint32_t lo = 0, hi = 0;
        if (bus->in_r < bus->in_w) {
            lo = bus->in_q[bus->in_r++ % ARRAY_SIZE(bus->in_q)];
        }
        if (bus->in_r < bus->in_w) {
            hi = bus->in_q[bus->in_r++ % ARRAY_SIZE(bus->in_q)];
        }
        return lo | (hi << 16);
    }
    case 0x400: return bus->i2c_clk;
    case 0x404: return bus->i2c_sts; /* 0 = bus clear, no NACK/error */
    default: return 0;
    }
}

static void qup_i2c_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    MsmQupI2c *bus = opaque;
    uint32_t v = (uint32_t)val;
    switch (off) {
    case 0x000: bus->cfg = v; break;
    case 0x004:
        bus->state = v;
        if ((v & 3u) == 0) { /* RESET */
            bus->in_r = bus->in_w = 0;
            bus->op = 0;
            bus->err_flags = 0;
            bus->xfer_pending = false;
            qup_update_irq(bus);
        } else if ((v & 3u) == 1 && bus->xfer_pending) { /* RUN with queued tags */
            bus->xfer_pending = false;
            if (bus->in_w > bus->in_r) {
                bus->op |= 0x200u | 0x800u; /* IN_SVC | MAX_INPUT_DONE */
            } else {
                bus->op |= 0x100u | 0x400u; /* OUT_SVC | MAX_OUTPUT_DONE */
            }
            qup_update_irq(bus);
        }
        break;
    case 0x008: bus->io_mode = v; break;
    case 0x00c: /* SW_RESET */
        bus->state = 0;
        bus->in_r = bus->in_w = 0;
        bus->op = 0;
        bus->err_flags = 0;
        bus->xfer_pending = false;
        qup_update_irq(bus);
        break;
    case 0x018: /* W1C operational flags */
        bus->op &= ~v;
        if (v & 0x200u) { bus->op &= ~0x800u; }
        if (v & 0x100u) { bus->op &= ~0x400u; }
        qup_update_irq(bus);
        break;
    case 0x01c:
        bus->err_flags &= ~v;
        break;
    case 0x020: bus->err_en = v; break;
    case 0x100: bus->mx_out = v; break;
    case 0x110: {
        /* OUT_FIFO: two 16-bit tagged entries packed into 32-bit word */
        uint16_t lo = (uint16_t)(v & 0xffff);
        uint16_t hi = (uint16_t)(v >> 16);
        if (bus->trace) {
            fprintf(stderr, "[qup] OUT_FIFO %08x (lo=%04x hi=%04x)\n", v, lo, hi);
        }
        qup_process_tag(bus, lo);
        if (hi) { qup_process_tag(bus, hi); }
        bus->xfer_pending = true;
        if ((bus->state & 3u) == 1) { /* already RUN */
            bus->xfer_pending = false;
            if (bus->in_w > bus->in_r) {
                bus->op |= 0x200u | 0x800u;
            } else {
                bus->op |= 0x100u | 0x400u;
            }
            qup_update_irq(bus);
        }
        break;
    }
    case 0x150: bus->mx_wr = v; break;
    case 0x200: bus->mx_in = v; break;
    case 0x208: bus->mx_rd = v; break;
    case 0x400: bus->i2c_clk = v; break;
    case 0x404: bus->i2c_sts &= ~v; break;
    }
}

static const MemoryRegionOps qup_i2c_ops = {
    .read = qup_i2c_read, .write = qup_i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void msm_bq_irq_rel_cb(void *opaque)
{
    msm_tlmm_drive_pin(109, 1);
}

/* Called whenever host updates battery via QMP /machine/w120l-hw */
static void msm_spmi_vhw_cb(bool s_chg, bool b_chg, bool r_chg)
{
    if (!b_chg) { return; }
    bool chg_changed = (g_vhw.p.batt_charging != g_spmi.last_batt_chg);
    g_spmi.last_batt_chg = g_vhw.p.batt_charging;
    g_spmi.last_batt_pct = g_vhw.p.batt_pct;

    /* Trigger USB charger plug/unplug + charger state-change SPMI IRQs */
    if (chg_changed) {
        spmi_raise_periph_irq(0x013, 0x03); /* usb-chgpth usbin-valid | coarse-det */
    }
    if (chg_changed) { spmi_raise_periph_irq(0x010, 0x08); }

    /* Pulse the active-low fuel gauge output. */
    msm_tlmm_drive_pin(109, 0);
    if (g_spmi.bq_irq_timer) {
        timer_mod(g_spmi.bq_irq_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000000LL);
    }
}

static void msm_spmi_init(MemoryRegion *sysmem, qemu_irq spmi_irq, qemu_irq qup_irq,
                          qemu_irq touch_irq)
{
    /* All PM8226 interrupt-capable peripherals from dt_emu.dtb */
    static const uint16_t ppids[] = {
        0x008, /* pon */
        0x010, /* chgr */
        0x011, /* buck */
        0x012, /* bat-if */
        0x013, /* usb-chgpth */
        0x015, /* boost */
        0x024, /* temp-alarm */
        0x031, /* vadc */
        0x034, /* adc-tm */
        0x036, /* iadc */
        0x040, /* bms */
        0x061, /* rtc-alarm */
        0x0c0, /* gpio1 */
        0x0c1, /* gpio2 */
        0x0c2, /* gpio3 */
        0x0c3, /* gpio4 */
        0x0c4, /* gpio5 */
        0x0c5, /* gpio6 */
        0x0c6, /* gpio7 */
        0x0c7, /* gpio8 */
        0x0a0, /* mpp1 */
        0x0a1, /* mpp2 */
        0x0a2, /* mpp3 */
        0x0a3, /* mpp4 */
        0x0a4, /* mpp5 */
        0x0a5, /* mpp6 */
        0x0a6, /* mpp7 */
        0x0a7, /* mpp8 */
    };
    uint8_t apids[ARRAY_SIZE(ppids)];
    int next_node = 0;

    memset(&g_spmi, 0, sizeof(g_spmi));
    g_spmi.irq = spmi_irq;
    g_spmi.trace = getenv("MSM_SPMITRACE") != NULL;
    g_spmi.num_apids = (int)ARRAY_SIZE(ppids);
    for (int i = 0; i < g_spmi.num_apids; i++) {
        g_spmi.apid_to_ppid[i] = ppids[i];
        apids[i] = (uint8_t)i;
    }
    spmi_build_tree_rec(ppids, apids, g_spmi.num_apids, 11, g_spmi.map_tbl, &next_node);
    g_spmi.last_batt_chg = g_vhw.p.batt_charging;
    g_spmi.last_batt_pct = g_vhw.p.batt_pct;
    g_spmi.bq_irq_timer  = timer_new_ns(QEMU_CLOCK_VIRTUAL, msm_bq_irq_rel_cb, NULL);

    MemoryRegion *mr_core = g_new0(MemoryRegion, 1);
    MemoryRegion *mr_intr = g_new0(MemoryRegion, 1);
    MemoryRegion *mr_cnfg = g_new0(MemoryRegion, 1);
    memory_region_init_io(mr_core, NULL, &spmi_core_ops, NULL, "msm-spmi-core", 0x1000);
    memory_region_init_io(mr_intr, NULL, &spmi_intr_ops, NULL, "msm-spmi-intr", 0x1000);
    memory_region_init_io(mr_cnfg, NULL, &spmi_cnfg_ops, NULL, "msm-spmi-cnfg", 0x1000);
    memory_region_add_subregion_overlap(sysmem, SPMI_CORE_BASE, mr_core, 15);
    memory_region_add_subregion_overlap(sysmem, SPMI_INTR_BASE, mr_intr, 15);
    memory_region_add_subregion_overlap(sysmem, SPMI_CNFG_BASE, mr_cnfg, 15);

    /* QUP I2C1 @0xf9925000 + BQ27421 fuel gauge */
    memset(&g_qup, 0, sizeof(g_qup));
    g_qup.irq = qup_irq;
    g_qup.trace = getenv("MSM_I2CTRACE") != NULL;
    g_tlmm.in_out[109] = 1; /* BQ27421 SOC IRQ active-low idle HIGH */
    MemoryRegion *mr_qup = g_new0(MemoryRegion, 1);
    memory_region_init_io(mr_qup, NULL, &qup_i2c_ops, &g_qup, "msm-qup-i2c1", 0x1000);
    memory_region_add_subregion_overlap(sysmem, QUP_I2C1_BASE, mr_qup, 15);

    s3528_init();
    g_touch_qup.irq = touch_irq;
    MemoryRegion *touch_bus = g_new0(MemoryRegion, 1);
    memory_region_init_io(touch_bus, NULL, &qup_i2c_ops, &g_touch_qup,
                          "msm-qup-i2c5", 0x1000);
    memory_region_add_subregion_overlap(sysmem, 0xf9927000, touch_bus, 15);

    vhw_register_cb(msm_spmi_vhw_cb);
}
