/*
 * Qualcomm Adreno 3xx (A305, chip id 0x03000510) model for the LG W120L
 * (MSM8226).  Stage 1: register file, GPU MMU walker (ARM short-descriptor
 * page tables programmed into the gfx3d IOMMU context banks), PM4 command
 * processor, timestamps / interrupts, shader+constant+texture state capture.
 *
 * Register/packet definitions come from the freedreno rules-ng-ng database
 * (a3xx.xml.h, adreno_common.xml.h, adreno_pm4.xml.h; MIT licensed).
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "exec/memory.h"
#include "exec/address-spaces.h"
#include "hw/irq.h"
#include "msm_a3xx.h"

#include <stdint.h>
#include <stdbool.h>
static inline uint32_t fui(float f) { union { float f; uint32_t u; } x = { f }; return x.u; }
static inline uint32_t util_float_to_half(float f) { (void)f; return 0; }
#include "adreno_common.xml.h"
#include "adreno_pm4.xml.h"
#include "a3xx.xml.h"
#include "a3xx_regnames.h"

#pragma GCC optimize("O3")

#define GPU_REGS_DW   0x4000          /* 64KB of 32-bit registers */
#define CTX_USER      0xfdb18000u     /* gfx3d_user context bank */
#define CTX_PRIV      0xfdb19000u     /* gfx3d_priv context bank */
#define TRACE_PKTS    (a3->trace)

typedef struct A3xx {
    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t reg[GPU_REGS_DW];
    uint32_t rb_base, rb_cntl, rb_rptr_addr, rptr, wptr;
    uint32_t int_status, int_mask;
    /* shader / constant / texture state captured from CP_LOAD_STATE */
    uint32_t state[8][2][0x4000];     /* [block][type][dword] */
    uint32_t ndraws, npkts, nfaults, frames_resolved;
    bool trace, trace2, trace3;
    bool running;
    uint32_t opseen[128];
} A3xx;

static A3xx g_a3;
static A3xx *a3 = &g_a3;
static uint8_t *g_ram_ptr;
static uint32_t g_ram_size;
static bool g_prof;
static int64_t g_prof_ring_us, g_prof_vs_us, g_prof_fs_us, g_prof_res_us;
static uint64_t g_prof_frags_const, g_prof_frags_tex1, g_prof_frags_texbi, g_prof_frags_pw, g_prof_frags_interp, g_prof_frags_earlyz;
static uint32_t g_prof_rings;
typedef struct ProfShStat {
    uint32_t hash;
    uint32_t ncode;
    uint8_t fast_kind;
    uint8_t blend_fast;
    uint8_t flags;      /* bit0:fast_gmem, bit1:have_color, bit2:ztest, bit3:zwrite, bit4:stencil, bit5:affine, bit6:tex_ok */
    uint64_t frags;
} ProfShStat;
static ProfShStat g_prof_sh[16];
static int g_prof_nsh;
static void a3_tlb_flush(void);

/* ------------------------------------------------------------------ */
/* GPU virtual memory                                                  */
/* ------------------------------------------------------------------ */

static inline uint32_t ram_rd32(hwaddr pa)
{
    if (likely(g_ram_ptr && pa + 4 <= g_ram_size)) {
        uint32_t v;
        memcpy(&v, g_ram_ptr + pa, 4);
        return v;
    }
    uint32_t v = 0;
    address_space_read(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, &v, 4);
    return v;
}

static bool a3_walk(uint32_t ctx, uint32_t va, hwaddr *pa)
{
    uint32_t ttbr0 = msm_regs_peek(ctx + 0x20);
    uint32_t l1, l2;
    hwaddr l1a;

    if (!(ttbr0 & ~0x3fffu)) {
        return false;
    }
    l1a = (ttbr0 & ~0x3fffu) + (va >> 20) * 4;
    l1 = ram_rd32(l1a);
    switch (l1 & 3) {
    case 2:                                    /* section / supersection */
        if (l1 & (1u << 18)) {
            *pa = (l1 & 0xff000000u) | (va & 0x00ffffffu);
        } else {
            *pa = (l1 & 0xfff00000u) | (va & 0x000fffffu);
        }
        return true;
    case 1:                                    /* coarse page table */
        l2 = ram_rd32((l1 & ~0x3ffu) + ((va >> 12) & 0xff) * 4);
        if ((l2 & 3) == 1) {                   /* large page 64K */
            *pa = (l2 & 0xffff0000u) | (va & 0xffffu);
            return true;
        }
        if (l2 & 2) {                          /* small page 4K */
            *pa = (l2 & 0xfffff000u) | (va & 0xfffu);
            return true;
        }
        return false;
    default:
        return false;
    }
}

bool msm_iommu_walk(uint32_t ctx, uint32_t va, hwaddr *pa)
{
    return a3_walk(ctx, va, pa);
}

bool msm_a3xx_translate(uint32_t va, hwaddr *pa)
{
    if (a3_walk(CTX_USER, va, pa)) {
        return true;
    }
    return a3_walk(CTX_PRIV, va, pa);
}

static const char *g_rd_tag = "pm4";

static bool gpu_rd(uint32_t va, void *buf, uint32_t len)
{
    uint8_t *p = buf;

    while (len) {
        hwaddr pa;
        uint32_t n = MIN(len, 0x1000 - (va & 0xfff));
        if (!msm_a3xx_translate(va, &pa)) {
            a3->nfaults++;
            if (a3->nfaults < 20) {
                fprintf(stderr, "[a3xx] MMU read fault (%s) va=%08x draw#%u ttbr_user=%08x ttbr_priv=%08x\n", g_rd_tag, va, a3->ndraws, msm_regs_peek(CTX_USER + 0x20), msm_regs_peek(CTX_PRIV + 0x20));
            }
            return false;
        }
        if (likely(g_ram_ptr && pa + n <= g_ram_size)) {
            memcpy(p, g_ram_ptr + pa, n);
        } else {
            address_space_read(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, p, n);
        }
        va += n; p += n; len -= n;
    }
    return true;
}

static bool gpu_wr(uint32_t va, const void *buf, uint32_t len)
{
    const uint8_t *p = buf;

    while (len) {
        hwaddr pa;
        uint32_t n = MIN(len, 0x1000 - (va & 0xfff));
        if (!msm_a3xx_translate(va, &pa)) {
            a3->nfaults++;
            if (a3->nfaults < 20) {
                fprintf(stderr, "[a3xx] MMU write fault va=%08x draw#%u ttbr_user=%08x ttbr_priv=%08x\n", va, a3->ndraws, msm_regs_peek(CTX_USER + 0x20), msm_regs_peek(CTX_PRIV + 0x20));
            }
            return false;
        }
        if (likely(g_ram_ptr && pa + n <= g_ram_size)) {
            memcpy(g_ram_ptr + pa, p, n);
        } else {
            address_space_write(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, p, n);
            /* MMIO write (e.g. IOMMU TTBR0/TLBIALL): invalidate GPU TLB */
            a3_tlb_flush();
        }
        va += n; p += n; len -= n;
    }
    return true;
}

static bool gpu_rd32(uint32_t va, uint32_t *v) { return gpu_rd(va, v, 4); }
static void gpu_wr32(uint32_t va, uint32_t v) { gpu_wr(va, &v, 4); }

/* ------------------------------------------------------------------ */
/* Interrupts                                                          */
/* ------------------------------------------------------------------ */

static void a3_irq_update(void)
{
    qemu_set_irq(a3->irq, (a3->int_status & a3->int_mask) != 0);
}

static void a3_raise(uint32_t bits)
{
    a3->int_status |= bits;
    a3_irq_update();
}

/* ------------------------------------------------------------------ */
/* PM4 command processor                                               */
/* ------------------------------------------------------------------ */

static const char *a3_regname(uint32_t idx)
{
    int lo = 0, hi = (int)(sizeof(a3_regnames) / sizeof(a3_regnames[0])) - 1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        if (a3_regnames[mid].off == idx) { return a3_regnames[mid].name; }
        if (a3_regnames[mid].off < idx) { lo = mid + 1; } else { hi = mid - 1; }
    }
    return "?";
}

static void a3_reg_write(uint32_t idx, uint32_t val)
{
    if (a3->trace2) {
        fprintf(stderr, "[a3xx] REG %04x %-40s = %08x\n", idx, a3_regname(idx), val);
    }
    if (idx < GPU_REGS_DW) {
        a3->reg[idx] = val;
    }
}

static void a3_load_state(const uint32_t *d, uint32_t cnt, uint32_t va_for_ind)
{
    uint32_t h0 = d[0], h1 = d[1];
    uint32_t dst_off = h0 & 0xffff, src = (h0 >> 16) & 7, block = (h0 >> 19) & 7;
    uint32_t nunit = h0 >> 22, type = h1 & 3, ext = h1 & ~3u;
    uint32_t udw, i, ndw, base;
    uint32_t tmp[1024];

    if (block == 4 || block == 6) {                    /* shader blocks */
        udw = type ? 2 : 8;
    } else if (block == 1 || block == 3) {             /* mip address tables */
        udw = 1;
    } else {                                           /* texture blocks */
        udw = type ? 4 : 2;
    }
    ndw = nunit * udw;
    base = dst_off * udw;
    (void)va_for_ind;
    if (src == 0) {                                   /* SS_DIRECT: inline */
        for (i = 0; i < ndw && i + 2 < cnt && base + i < 0x4000; i++) {
            a3->state[block][type][base + i] = d[2 + i];
        }
    } else if (src == 4 || src == 5 || src == 6) {    /* indirect from memory */
        for (i = 0; i < ndw && base + i < 0x4000; i += 1024) {
            uint32_t n = MIN(1024u, ndw - i);
            if (base + i + n > 0x4000) { n = 0x4000 - (base + i); }
            if (!gpu_rd(ext + i * 4, tmp, n * 4)) { break; }
            memcpy(&a3->state[block][type][base + i], tmp, n * 4);
        }
    }
    if (TRACE_PKTS) {
        fprintf(stderr, "[a3xx] LOAD_STATE blk=%u type=%u src=%u off=%u n=%u\n",
                block, type, src, dst_off, nunit);
    }
}


static uint32_t a3_hash(const uint32_t *p, int n)
{
    uint32_t h = 2166136261u;
    while (n--) { h = (h ^ *p++) * 16777619u; }
    return h;
}

static void a3_dump_shaders(void)
{
    static uint32_t seen[256];
    static int nseen;
    int which, i, k;

    for (which = 0; which < 2; which++) {
        uint32_t *code = a3->state[which ? 6 : 4][0];
        uint32_t h = a3_hash(code, 128);
        bool dup = false;
        for (i = 0; i < nseen; i++) { dup |= seen[i] == h; }
        if (dup) { continue; }
        if (nseen < 256) { seen[nseen++] = h; }
        fprintf(stderr, "[a3xx] SHADER %s hash=%08x:", which ? "FS" : "VS", h);
        for (k = 0; k < 128; k++) { fprintf(stderr, " %08x", code[k]); }
        fprintf(stderr, "\n");
    }
    {   /* sampler + texture-constant + mipaddr state (fragment side) */
        uint32_t h = a3_hash(a3->state[2][1], 16) ^ a3_hash(a3->state[2][0], 8);
        bool dup = false;
        for (i = 0; i < nseen; i++) { dup |= seen[i] == h; }
        if (!dup && nseen < 256) {
            seen[nseen++] = h;
            fprintf(stderr, "[a3xx] TEX samp:");
            for (k = 0; k < 4; k++) { fprintf(stderr, " %08x", a3->state[2][0][k]); }
            fprintf(stderr, " | const:");
            for (k = 0; k < 8; k++) { fprintf(stderr, " %08x", a3->state[2][1][k]); }
            fprintf(stderr, " | mip:");
            for (k = 0; k < 4; k++) { fprintf(stderr, " %08x", a3->state[3][1][k]); }
            fprintf(stderr, "\n");
        }
    }
}

#include "a3xx_gfx.inc"

static void a3_exec(uint32_t va, uint32_t ndw, int depth);

static void a3_type3(uint32_t op, const uint32_t *d, uint32_t cnt, int depth)
{
    uint32_t v;

    if (op < 128) { a3->opseen[op]++; }
    switch (op) {
    case CP_NOP: case CP_ME_INIT: case CP_WAIT_FOR_IDLE: case CP_WAIT_MEM_WRITES:
    case CP_WAIT_FOR_ME: case CP_INVALIDATE_STATE: case CP_SET_PROTECTED_MODE:
    case CP_SET_BIN_SELECT: case CP_SET_BIN_MASK: case CP_RECORD_PFP_TIMESTAMP:
    case CP_CONTEXT_UPDATE: case CP_SET_DRAW_INIT_FLAGS: case CP_SET_BIN:
    case CP_SET_BIN_DATA: case CP_WAIT_UNTIL_READ: case CP_WAIT_IB_PFD_COMPLETE:
        break;
    case CP_INTERRUPT: {
        /* The payload uses the a2xx CP_INT_CNTL layout (RB_INT = bit 31, IB1 = 30, IB2 = 29, SW_INT = 19).
         * RBBM_INT_0_STATUS has its own bits: CP_SW_INT 7, CP_IB2 13, CP_IB1 14, CP_RB_INT 15.
         * Copying the payload verbatim set bits that kgsl never unmasks, so no GPU interrupt was ever delivered
         * and fences only retired by accident (3 s fence timeouts, UI crawling). */
        uint32_t cp = cnt ? d[0] : 0, bits = 0;
        if (cp & 0x80000000u) { bits |= 1u << 15; }
        if (cp & 0x40000000u) { bits |= 1u << 14; }
        if (cp & 0x20000000u) { bits |= 1u << 13; }
        if (cp & (1u << 19))  { bits |= 1u << 7; }
        a3_raise(bits);
        break;
    }
    case CP_MEM_WRITE:
        if (cnt >= 2) { gpu_wr(d[0], &d[1], (cnt - 1) * 4); }
        break;
    case CP_EVENT_WRITE: {
        uint32_t ev = d[0] & 0x3f;
        if (cnt >= 3) {                       /* timestamp write */
            smp_wmb();
            gpu_wr32(d[1], d[2]);
            if ((d[0] & 0x80000000u) && ev == 4) { a3_raise(1u << 20); }   /* CACHE_FLUSH_TS + interrupt flag */
        }
        if (TRACE_PKTS && cnt >= 3) {
            fprintf(stderr, "[a3xx] EVENT_WRITE ev=%u addr=%08x val=%08x\n",
                    ev, d[1], d[2]);
        }
        break;
    }
    case CP_REG_RMW: {
        uint32_t dst = d[0] & 0x3ffff, rot = (d[0] >> 24) & 31;
        uint32_t s0 = (d[0] >> 31) ? a3->reg[d[1] & (GPU_REGS_DW - 1)] : d[1];
        uint32_t s1 = ((d[0] >> 30) & 1) ? a3->reg[d[2] & (GPU_REGS_DW - 1)] : d[2];
        uint32_t x = a3->reg[dst & (GPU_REGS_DW - 1)] & s0;
        x = rot ? (x << rot) | (x >> (32 - rot)) : x;
        a3_reg_write(dst, ((d[0] >> 29) & 1) ? x + s1 : (x | s1));
        break;
    }
    case CP_REG_TO_MEM:
        v = a3->reg[d[0] & (GPU_REGS_DW - 1)];
        gpu_wr32(d[1], v);
        break;
    case CP_WAIT_REG_MEM: case CP_WAIT_REG_EQ: case CP_WAIT_REG_GTE:
        break;                                /* assume condition satisfied */
    case CP_COND_EXEC: case CP_COND_WRITE: case CP_COND_REG_EXEC:
        if (TRACE_PKTS) { fprintf(stderr, "[a3xx] COND op=%u cnt=%u\n", op, cnt); }
        break;
    case CP_INDIRECT_BUFFER: case CP_INDIRECT_BUFFER_PFD:
        if (cnt >= 2 && depth < 4) { a3_exec(d[0], d[1], depth + 1); }
        break;
    case CP_SET_CONSTANT: {
        /* [type|offset, values...]: offsets in the type0-style register space */
        uint32_t t = (d[0] >> 16) & 0xf, off = d[0] & 0xffff, i;
        (void)t;
        for (i = 1; i < cnt; i++) { a3_reg_write(0x2000 + off + i - 1, d[i]); }
        break;
    }
    case CP_LOAD_STATE:
        if (cnt >= 2) { a3_load_state(d, cnt, 0); }
        break;
    case CP_DRAW_INDX: case CP_DRAW_INDX_2: case CP_DRAW_INDX_BIN:
    case CP_DRAW_INDX_2_BIN: case CP_DRAW_INDX_OFFSET: case CP_DRAW_AUTO:
        a3->ndraws++;
        if (a3->trace3) { a3_dump_shaders(); }
        if (a3->trace) {
            fprintf(stderr, "[a3xx] DRAW op=%u cnt=%u n=%u:", op, cnt, a3->ndraws);
            for (v = 0; v < cnt && v < 6; v++) { fprintf(stderr, " %08x", d[v]); }
            fprintf(stderr, "\n");
        }
        a3_tlb_check();
        if (op == CP_DRAW_INDX && cnt >= 3) { a3_do_draw(d[1], d, cnt, 2, true); }
        else if (op == CP_DRAW_INDX_2 && cnt >= 3) { a3_do_draw(d[1], d, cnt, 2, false); }
        else if ((op == CP_DRAW_INDX_BIN || op == CP_DRAW_INDX_2_BIN || op == CP_DRAW_INDX_OFFSET || op == CP_DRAW_AUTO) && a3->opseen[op] <= 4) {
            fprintf(stderr, "[a3xx] unhandled draw op=0x%x cnt=%u d0=%08x d1=%08x d2=%08x\n",
                    op, cnt, cnt > 0 ? d[0] : 0, cnt > 1 ? d[1] : 0, cnt > 2 ? d[2] : 0);
        }
        break;
    default:
        if (op < 128 && a3->opseen[op] == 1) {
            fprintf(stderr, "[a3xx] unhandled PM4 type3 op=0x%x cnt=%u\n", op, cnt);
        }
        break;
    }
}

/* Execute 'ndw' dwords of PM4 from GPU VA 'va' (an IB); ring uses a3_run_ring */
static void a3_exec(uint32_t va, uint32_t ndw, int depth)
{
    uint32_t i = 0, hdr;
    uint32_t buf[0x1100];

    while (i < ndw) {
        uint32_t n = 0;
        if (!gpu_rd32(va + i * 4, &hdr)) { return; }
        a3->npkts++;
        switch (hdr >> 30) {
        case 0: {
            uint32_t cnt = ((hdr >> 16) & 0x3fff) + 1, base = hdr & 0x7fff, k;
            bool one = hdr & (1u << 15);
            for (k = 0; k < cnt; k += 0x1000) {
                uint32_t m = MIN(cnt - k, 0x1000u), j;
                if (!gpu_rd(va + (i + 1 + k) * 4, buf, m * 4)) { return; }
                for (j = 0; j < m; j++) {
                    a3_reg_write(one ? base : base + k + j, buf[j]);
                }
            }
            n = cnt + 1;
            break;
        }
        case 1: n = 3; break;
        case 2: n = 1; break;
        default: {
            uint32_t orig_cnt = ((hdr >> 16) & 0x3fff) + 1, op = (hdr >> 8) & 0xff;
            uint32_t cnt = orig_cnt > 0x1000 ? 0x1000 : orig_cnt;
            if (!gpu_rd(va + (i + 1) * 4, buf, cnt * 4)) { return; }
            a3_type3(op, buf, cnt, depth);
            n = orig_cnt + 1;
            break;
        }
        }
        i += n;
    }
}

static void a3_run_ring(void)
{
    uint32_t size = 2u << (a3->rb_cntl & 0x3f);        /* dwords */
    uint32_t guard = 0;
    int64_t t0 = 0;

    if (a3->running || !a3->rb_base) { return; }
    a3->running = true;
    a3_tlb_flush();
    if (unlikely(g_prof)) { t0 = g_get_monotonic_time(); }
    while (a3->rptr != a3->wptr && guard++ < 1000000) {
        uint32_t hdr, cnt, op, k;
        uint32_t d[0x1100];
        uint32_t rp = a3->rptr % size;

        if (!gpu_rd32(a3->rb_base + rp * 4, &hdr)) { break; }
        a3->npkts++;
        switch (hdr >> 30) {
        case 0: {
            uint32_t c = ((hdr >> 16) & 0x3fff) + 1, base = hdr & 0x7fff;
            bool one = hdr & (1u << 15);
            for (k = 0; k < c; k++) {
                uint32_t v;
                gpu_rd32(a3->rb_base + ((rp + 1 + k) % size) * 4, &v);
                a3_reg_write(one ? base : base + k, v);
            }
            a3->rptr = (rp + 1 + c) % size;
            break;
        }
        case 1: a3->rptr = (rp + 3) % size; break;
        case 2: a3->rptr = (rp + 1) % size; break;
        default: {
            uint32_t orig_cnt = ((hdr >> 16) & 0x3fff) + 1;
            cnt = orig_cnt > 0x1000 ? 0x1000 : orig_cnt;
            op = (hdr >> 8) & 0xff;
            for (k = 0; k < cnt; k++) {
                gpu_rd32(a3->rb_base + ((rp + 1 + k) % size) * 4, &d[k]);
            }
            a3_type3(op, d, cnt, 0);
            a3->rptr = (rp + 1 + orig_cnt) % size;
            break;
        }
        }
    }
    /* write the read pointer shadow */
    if (a3->rb_rptr_addr) { smp_wmb(); gpu_wr32(a3->rb_rptr_addr, a3->rptr); }
    if (unlikely(g_prof)) {
        g_prof_ring_us += g_get_monotonic_time() - t0;
        g_prof_rings++;
        if ((g_prof_rings % 200) == 0) {
            fprintf(stderr, "[a3xx-prof] rings=%u draws=%u frames=%u ring=%.1fms (vs=%.1fms fs=%.1fms res=%.1fms) frags(const=%llu tex1=%llu texbi=%llu pw=%llu interp=%llu earlyz=%llu)\n",
                    g_prof_rings, a3->ndraws, a3->frames_resolved,
                    g_prof_ring_us / 1000.0, g_prof_vs_us / 1000.0,
                    g_prof_fs_us / 1000.0, g_prof_res_us / 1000.0,
                    (unsigned long long)g_prof_frags_const,
                    (unsigned long long)g_prof_frags_tex1,
                    (unsigned long long)g_prof_frags_texbi,
                    (unsigned long long)g_prof_frags_pw,
                    (unsigned long long)g_prof_frags_interp,
                    (unsigned long long)g_prof_frags_earlyz);
            if (g_prof_nsh > 0) {
                int si;
                fprintf(stderr, "[a3xx-prof] interp-top:");
                for (si = 0; si < g_prof_nsh; si++) {
                    if (g_prof_sh[si].frags >= 10000) {
                        fprintf(stderr, " [%08x n=%u fk=%u bf=%u fl=%02x fr=%llu]",
                                g_prof_sh[si].hash, g_prof_sh[si].ncode, g_prof_sh[si].fast_kind,
                                g_prof_sh[si].blend_fast, g_prof_sh[si].flags,
                                (unsigned long long)g_prof_sh[si].frags);
                    }
                }
                fprintf(stderr, "\n");
            }
        }
    }
    a3->running = false;
}

/* ------------------------------------------------------------------ */
/* MMIO                                                                */
/* ------------------------------------------------------------------ */

static uint64_t a3_read(void *opaque, hwaddr off, unsigned size)
{
    uint32_t idx = off / 4;

    switch (idx) {
    case REG_A3XX_RBBM_STATUS:        return 0;                    /* idle */
    case REG_A3XX_RBBM_INT_0_STATUS:  return a3->int_status;
    case REG_A3XX_RBBM_INT_0_MASK:    return a3->int_mask;
    case REG_AXXX_CP_RB_RPTR:         return a3->rptr;
    case REG_AXXX_CP_RB_WPTR:         return a3->wptr;
    case REG_AXXX_CP_RB_BASE:         return a3->rb_base;
    case REG_AXXX_CP_STAT:            return 0;
    default:
        return idx < GPU_REGS_DW ? a3->reg[idx] : 0;
    }
}

static void a3_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    uint32_t idx = off / 4;

    if (a3->trace && idx != REG_AXXX_CP_ME_RAM_DATA && idx < 0x400) {
        fprintf(stderr, "[a3xx] W %05x <- %08x\n", (unsigned)off, (uint32_t)val);
    }
    switch (idx) {
    case REG_A3XX_RBBM_INT_CLEAR_CMD:
        a3->int_status &= ~(uint32_t)val;
        a3_irq_update();
        return;
    case REG_A3XX_RBBM_INT_0_MASK:
        a3->int_mask = val;
        a3_irq_update();
        return;
    case REG_A3XX_RBBM_SW_RESET_CMD:
        if (val) {                           /* GPU soft reset: CP pointers -> 0 */
            a3->rptr = a3->wptr = 0;
            a3->int_status = 0;
            a3_irq_update();
        }
        break;
    case REG_AXXX_CP_RB_BASE:
        a3->rb_base = val;
        a3->rptr = a3->wptr = 0;             /* ring (re)programmed: restart */
        break;
    case REG_AXXX_CP_RB_CNTL:       a3->rb_cntl = val; break;
    case REG_AXXX_CP_RB_RPTR_ADDR:  a3->rb_rptr_addr = val & ~3u; break;
    case REG_AXXX_CP_RB_RPTR_WR:    a3->rptr = val; return;
    case REG_AXXX_CP_RB_WPTR:
        a3->wptr = val;
        a3_run_ring();
        return;
    default:
        break;
    }
    if (idx < GPU_REGS_DW) { a3->reg[idx] = val; }
}

static const MemoryRegionOps a3_ops = {
    .read = a3_read, .write = a3_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

void msm_a3xx_init(MemoryRegion *sysmem, hwaddr base, qemu_irq irq,
                   void *ram_ptr, uint32_t ram_size)
{
    a3->irq = irq;
    g_ram_ptr = (uint8_t *)ram_ptr;
    g_ram_size = ram_size;
    a3->trace = getenv("A3XX_TRACE") != NULL;
    a3->trace2 = getenv("A3XX_TRACE") && strchr(getenv("A3XX_TRACE"), '2');
    a3->trace3 = getenv("A3XX_TRACE") && strchr(getenv("A3XX_TRACE"), '3');
    g_diag = getenv("A3XX_DIAG") != NULL;
    g_prof = getenv("A3XX_PROF") != NULL;
    if (g_diag || a3->trace || g_prof) { setvbuf(stderr, NULL, _IONBF, 0); }
    if (getenv("A3XX_DUMP")) { g_dump_draw = atoi(getenv("A3XX_DUMP")); }
    if (getenv("A3XX_DUMPN")) { g_dump_n = atoi(getenv("A3XX_DUMPN")); }
    if (getenv("A3XX_PIX")) { sscanf(getenv("A3XX_PIX"), "%d,%d", &g_px, &g_py); }
    memory_region_init_io(&a3->iomem, NULL, &a3_ops, a3, "msm-a3xx", 0x10000);
    memory_region_add_subregion_overlap(sysmem, base, &a3->iomem, 8);
}
