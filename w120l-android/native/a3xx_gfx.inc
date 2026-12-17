/*
 * Adreno 3xx rendering core: vertex fetch, pre-decoded ir3 shader interpreter,
 * incremental rasteriser, render-backend (GMEM tile buffer, fast integer blend,
 * depth/stencil, fast resolve/clear), cached direct-RAM texture sampling.
 * Included from msm_a3xx.c.
 */
#include <math.h>

#define RENDER_REG(r)   (a3->reg[r])
#define FLDV(v, NAME)   (((v) & A3XX_##NAME##__MASK) >> A3XX_##NAME##__SHIFT)
#define FLD(r, NAME)    FLDV(a3->reg[r], NAME)
#define GMEM_SIZE       0x40000
#define MAXV            65536
#define NVAR            72
#define INV255          (1.0f / 255.0f)

static uint8_t a3_gmem[GMEM_SIZE];
static uint32_t g_nfrag, g_nnonblack, g_ntri;
static int g_px = -1, g_py = -1;
static uint32_t g_dump_draw, g_dump_n;
static float g_lastcol[4];
static bool g_diag;
static uint32_t g_diag_stencil_draws, g_diag_blend_draws, g_diag_tiled_draws, g_diag_rect_draws;

static inline float u2f(uint32_t u) { union { uint32_t u; float f; } x; x.u = u; return x.f; }
static inline uint32_t f2u(float f) { union { uint32_t u; float f; } x; x.f = f; return x.u; }

static float h2f(uint16_t h)
{
    uint32_t s = (h >> 15) & 1, e = (h >> 10) & 31, m = h & 1023;
    float v;
    if (e == 0) { v = ldexpf((float)m, -24); }
    else if (e == 31) { v = m ? NAN : INFINITY; }
    else { v = ldexpf((float)(m | 1024), (int)e - 25); }
    return s ? -v : v;
}

/* ------------------------------------------------------------------ */
/* GPU virtual memory with 1024-entry direct-host-RAM TLB              */
/* ------------------------------------------------------------------ */

#define A3_TLB_SIZE 1024
#define A3_TLB_MASK (A3_TLB_SIZE - 1)

typedef struct A3TlbEnt {
    uint32_t vpage;
    hwaddr ppage;
    uint8_t *hpage;
    bool ok;
} A3TlbEnt;

static A3TlbEnt a3_tlb[A3_TLB_SIZE];
static uint32_t g_tlb_ttbr_user, g_tlb_ttbr_priv;

static void a3_tlb_flush(void)
{
    memset(a3_tlb, 0, sizeof(a3_tlb));
    g_tlb_ttbr_user = msm_regs_peek(CTX_USER + 0x20);
    g_tlb_ttbr_priv = msm_regs_peek(CTX_PRIV + 0x20);
}

static inline void a3_tlb_check(void)
{
    uint32_t tu = msm_regs_peek(CTX_USER + 0x20);
    uint32_t tp = msm_regs_peek(CTX_PRIV + 0x20);
    if (unlikely(tu != g_tlb_ttbr_user || tp != g_tlb_ttbr_priv)) {
        a3_tlb_flush();
    }
}

static inline bool a3_xlate_ent(uint32_t va, A3TlbEnt **out)
{
    uint32_t vp = va >> 12, slot = vp & A3_TLB_MASK;
    A3TlbEnt *e = &a3_tlb[slot];
    if (likely(e->ok && e->vpage == vp)) {
        *out = e;
        return true;
    }
    hwaddr pa;
    if (!msm_a3xx_translate(va, &pa)) { return false; }
    e->vpage = vp;
    e->ppage = pa & ~0xfffULL;
    e->hpage = (g_ram_ptr && e->ppage + 0x1000 <= g_ram_size) ? (g_ram_ptr + e->ppage) : NULL;
    e->ok = true;
    *out = e;
    return true;
}

static inline uint8_t *a3_xlate_host(uint32_t va)
{
    A3TlbEnt *e;
    if (likely(a3_xlate_ent(va, &e) && e->hpage)) {
        return e->hpage + (va & 0xfff);
    }
    return NULL;
}

static bool a3_xlate(uint32_t va, hwaddr *pa)
{
    A3TlbEnt *e;
    if (!a3_xlate_ent(va, &e)) { return false; }
    *pa = e->ppage | (va & 0xfff);
    return true;
}

static inline bool vm_rd(uint32_t va, void *buf, uint32_t n)
{
    if (likely(((va & 0xfff) + n) <= 0x1000)) {
        A3TlbEnt *e;
        if (likely(a3_xlate_ent(va, &e))) {
            if (likely(e->hpage)) {
                memcpy(buf, e->hpage + (va & 0xfff), n);
                return true;
            }
            address_space_read(&address_space_memory, e->ppage | (va & 0xfff),
                               MEMTXATTRS_UNSPECIFIED, buf, n);
            return true;
        }
    }
    return gpu_rd(va, buf, n);
}

static inline bool vm_wr(uint32_t va, const void *buf, uint32_t n)
{
    if (likely(((va & 0xfff) + n) <= 0x1000)) {
        A3TlbEnt *e;
        if (likely(a3_xlate_ent(va, &e))) {
            if (likely(e->hpage)) {
                memcpy(e->hpage + (va & 0xfff), buf, n);
                return true;
            }
            address_space_write(&address_space_memory, e->ppage | (va & 0xfff),
                                MEMTXATTRS_UNSPECIFIED, buf, n);
            return true;
        }
    }
    return gpu_wr(va, buf, n);
}

/* ------------------------------------------------------------------ */
/* Pre-decoded ir3 shader compiler & interpreter                       */
/* ------------------------------------------------------------------ */

typedef struct Sh {
    uint32_t r[272];            /* full registers, scalar index (num*4+comp) */
    uint32_t h[272];            /* half registers (kept as float32 values)    */
    const uint32_t *cst;        /* constants, dword indexed                   */
    const uint32_t *code;       /* instruction dwords                         */
    uint32_t ncode;             /* number of instructions                     */
    bool p[4];
    int32_t a0;
    bool kill;
    /* fragment context for bary.f / sam */
    const float *vv[3];         /* per-vertex varying arrays                  */
    float bi, bj;
    bool flat;
    bool provoking_last;
    uint32_t unit_base;         /* texture unit offset                        */
    struct A3Tex *tex;
    uint32_t vinterp[4];
    uint32_t vpsrepl[4];
    uint32_t ninstr_exec;
    bool tr;
    bool sam_override;
    float sam_override_val[4];
} Sh;

static float a3_sample_tex(Sh *s, uint32_t samp, uint32_t tex, float u, float v, float out[4]);

typedef struct {
    uint8_t kind;               /* 0 reg 1 const 2 imm 3 relreg 4 relconst */
    uint8_t neg, abs, rinc;
    int32_t idx;
} Opd;

typedef struct Ir3Inst {
    uint8_t cat;
    uint8_t opc;
    uint8_t rpt;
    uint8_t dst;
    uint8_t cond;               /* cat2 cond, cat0 comp, cat5 wrmask */
    uint8_t flags;              /* bit0:dst_half, bit1:src_half/half, bit2:sat, bit3:isf, bit4:out_f, bit5:inv/dst_rel/s2en, bit6:src_c/is_p, bit7:src_im/full */
    uint8_t st, dt;             /* cat1 st/dt, cat5 samp/tex */
    int16_t imm16;              /* cat0 branch offset, cat5 src1 */
    uint32_t d0, d1;            /* raw dwords / pre-computed cat1 im_val */
    Opd a, b, c;
} Ir3Inst;

#define IR3_F_DST_HALF  (1u << 0)
#define IR3_F_HALF      (1u << 1)
#define IR3_F_SAT       (1u << 2)
#define IR3_F_ISF       (1u << 3)
#define IR3_F_OUTF      (1u << 4)
#define IR3_F_AUX1      (1u << 5)   /* cat0:inv, cat1:dst_rel, cat5:s2en */
#define IR3_F_AUX2      (1u << 6)   /* cat1:src_c, cat5:is_p */
#define IR3_F_AUX3      (1u << 7)   /* cat1:src_im, cat5:full */

#define IR3_MAX_INST    512
#define IR3_CACHE_SIZE  64

enum {
    FS_FAST_NONE = 0,
    FS_FAST_VARY_COLOR = 1,     /* bary.f (rpt3) out, inloc; end */
    FS_FAST_TEX = 2,            /* bary.f uv -> [bary.f op] -> sam -> [mul.f] -> end */
    FS_FAST_POINTWISE_TEX = 3,  /* single bary.f uv -> single sam -> arbitrary pointwise ALU (Colorize, HueSat, fonts) */
};

typedef struct Ir3Prog {
    uint32_t hash;
    uint32_t ncode;
    uint32_t sig[4];
    uint32_t len;               /* decoded inst count */
    uint32_t max_r;             /* highest full scalar reg touched + 1 */
    uint32_t max_h;             /* highest half scalar reg touched + 1 */
    bool has_kill;
    bool uses_bary;
    bool uses_sam;
    bool uses_rel;
    uint64_t r_read_lo;         /* bitmask of r[0..63] read */
    uint64_t r_live_in_lo;      /* bitmask of r[0..63] potentially read before written */
    /* Pre-classified fragment shader fast-path metadata */
    uint8_t fast_kind;
    uint8_t fast_uv_inloc;
    uint8_t fast_op_inloc;
    uint8_t fast_samp, fast_tex;
    uint8_t fast_out_reg;
    uint8_t fast_mul_mode;      /* 0=none, 1=const scalar, 2=const vec4, 3=varying scalar */
    uint16_t fast_mul_cidx;
    bool fast_out_half;
    Ir3Inst inst[IR3_MAX_INST];
} Ir3Prog;

static Ir3Prog g_ir3_cache[IR3_CACHE_SIZE];
static uint32_t g_ir3_next_evict;

static inline void dec_src(Opd *o, uint32_t f, bool im, bool neg, bool abs_, bool rinc, bool cflag, bool relflag, bool relc)
{
    o->neg = neg; o->abs = abs_; o->rinc = rinc;
    if (cflag) {
        o->kind = 1; o->idx = f & 0xfff;
    } else if (relflag) {
        int32_t off = (int32_t)(f & 0x3ff); if (off & 0x200) { off -= 0x400; }
        o->kind = relc ? 4 : 3; o->idx = off;
    } else if (im) {
        int32_t v = f & 0x7ff; if (v & 0x400) { v -= 0x800; }
        o->kind = 2; o->idx = v;
    } else {
        o->kind = 0; o->idx = f & 0x7ff;
    }
}

static inline void prog_touch_reg(Ir3Prog *p, int idx, int rpt, bool half, bool is_read)
{
    int hi = idx + rpt;
    if (idx < 0 || idx >= 244) { return; }
    if (hi >= 244) { hi = 243; }
    if (half) {
        if ((uint32_t)(hi + 1) > p->max_h) { p->max_h = (uint32_t)(hi + 1); }
    } else {
        if ((uint32_t)(hi + 1) > p->max_r) { p->max_r = (uint32_t)(hi + 1); }
        if (is_read) {
            int k;
            for (k = idx; k <= hi && k < 64; k++) { p->r_read_lo |= 1ULL << k; }
        }
    }
}

static inline void prog_touch_opd(Ir3Prog *p, const Opd *o, int rpt, bool half)
{
    if (o->kind == 0) {
        prog_touch_reg(p, o->idx, o->rinc ? rpt : 0, half, true);
    } else if (o->kind == 3) {
        p->uses_rel = true;
    }
}

static inline bool opd_reads_reg(const Opd *o, int rpt, int reg)
{
    if (o->kind != 0) { return false; }
    int hi = o->idx + (o->rinc ? rpt : 0);
    return reg >= o->idx && reg <= hi;
}

static inline void mark_opd_live_in(const Opd *o, int rpt, bool half, uint64_t def_lo, uint64_t *live_in_lo)
{
    if (half || o->kind != 0) { return; }
    int k, hi = o->idx + (o->rinc ? rpt : 0);
    for (k = o->idx; k <= hi && k < 64; k++) {
        if (k >= 0 && !(def_lo & (1ULL << k))) { *live_in_lo |= 1ULL << k; }
    }
}

static void ir3_classify_fs(Ir3Prog *p)
{
    uint32_t i;
    const Ir3Inst *ops[8];
    int nops = 0;

    p->fast_kind = FS_FAST_NONE;
    p->r_live_in_lo = 0;

    /* Pass 0: compute r_live_in_lo (full regs read before unconditional write) and
     * check eligibility for FS_FAST_POINTWISE_TEX (1 bary.f uv + 1 sam before any branch,
     * UV regs never read except by that single sam). */
    {
        uint64_t def_lo = 0;
        bool seen_branch = false;
        int n_bary = 0, n_sam = 0;
        bool uv_ok = !p->has_kill && !p->uses_rel;
        uint8_t uv_reg = 0, uv_inloc = 0, sam_samp = 0, sam_tex = 0;
        bool uv_half = false, uv0_live = false, uv1_live = false;

        for (i = 0; i < p->len; i++) {
            const Ir3Inst *in = &p->inst[i];
            if (in->cat == 0) {
                if (in->opc == 1 || in->opc == 2) { seen_branch = true; }
                continue;
            }
            bool check_uv = uv_ok && (uv0_live || uv1_live);
            switch (in->cat) {
            case 1: {
                bool dh = (in->flags & IR3_F_DST_HALF) != 0;
                bool sh = (in->flags & IR3_F_HALF) != 0;
                bool src_r = (in->opc & 1) != 0, rel = (in->opc & 2) != 0;
                bool src_c = (in->flags & IR3_F_AUX2) != 0, src_im = (in->flags & IR3_F_AUX3) != 0;
                if (!src_im && !src_c && !rel) {
                    int sidx = (int)(in->d0 & 0x7ff), shi = sidx + (src_r ? in->rpt : 0), k;
                    if (!sh) {
                        for (k = sidx; k <= shi && k < 64; k++) {
                            if (k >= 0 && !(def_lo & (1ULL << k))) { p->r_live_in_lo |= 1ULL << k; }
                        }
                    }
                    if (check_uv && sh == uv_half) {
                        if (uv0_live && uv_reg >= sidx && uv_reg <= shi) { uv_ok = false; }
                        if (uv1_live && (uv_reg + 1) >= sidx && (uv_reg + 1) <= shi) { uv_ok = false; }
                    }
                }
                if (!seen_branch && !(in->flags & IR3_F_AUX1)) {
                    int k;
                    for (k = in->dst; k <= in->dst + in->rpt; k++) {
                        if (!dh && k < 64) { def_lo |= 1ULL << k; }
                        if (dh == uv_half) {
                            if (k == uv_reg) { uv0_live = false; }
                            if (k == uv_reg + 1) { uv1_live = false; }
                        }
                    }
                }
                break;
            }
            case 2: {
                bool dh = (in->flags & IR3_F_DST_HALF) != 0;
                bool sh = (in->flags & IR3_F_HALF) != 0;
                if (in->opc == 57) {
                    n_bary++;
                    if (n_bary == 1 && !seen_branch && in->rpt == 1 &&
                        in->a.kind == 2 && in->a.rinc && !in->a.neg && !in->a.abs &&
                        in->a.idx >= 0 && in->a.idx < 62) {
                        uv_reg = in->dst; uv_half = dh; uv_inloc = (uint8_t)in->a.idx;
                        uv0_live = true; uv1_live = true;
                    } else {
                        uv_ok = false;
                    }
                } else {
                    mark_opd_live_in(&in->a, in->rpt, sh, def_lo, &p->r_live_in_lo);
                    mark_opd_live_in(&in->b, in->rpt, sh, def_lo, &p->r_live_in_lo);
                    if (check_uv && sh == uv_half) {
                        if (uv0_live && (opd_reads_reg(&in->a, in->rpt, uv_reg) || opd_reads_reg(&in->b, in->rpt, uv_reg))) { uv_ok = false; }
                        if (uv1_live && (opd_reads_reg(&in->a, in->rpt, uv_reg + 1) || opd_reads_reg(&in->b, in->rpt, uv_reg + 1))) { uv_ok = false; }
                    }
                }
                if (!seen_branch) {
                    int k;
                    for (k = in->dst; k <= in->dst + in->rpt; k++) {
                        if (!dh && k < 64) { def_lo |= 1ULL << k; }
                        if (in->opc != 57 && dh == uv_half) {
                            if (k == uv_reg) { uv0_live = false; }
                            if (k == uv_reg + 1) { uv1_live = false; }
                        }
                    }
                }
                break;
            }
            case 3: {
                bool dh = (in->flags & IR3_F_DST_HALF) != 0;
                bool sh = (in->flags & IR3_F_HALF) != 0;
                mark_opd_live_in(&in->a, in->rpt, sh, def_lo, &p->r_live_in_lo);
                mark_opd_live_in(&in->b, in->rpt, sh, def_lo, &p->r_live_in_lo);
                mark_opd_live_in(&in->c, in->rpt, sh, def_lo, &p->r_live_in_lo);
                if (check_uv && sh == uv_half) {
                    if (uv0_live && (opd_reads_reg(&in->a, in->rpt, uv_reg) || opd_reads_reg(&in->b, in->rpt, uv_reg) || opd_reads_reg(&in->c, in->rpt, uv_reg))) { uv_ok = false; }
                    if (uv1_live && (opd_reads_reg(&in->a, in->rpt, uv_reg + 1) || opd_reads_reg(&in->b, in->rpt, uv_reg + 1) || opd_reads_reg(&in->c, in->rpt, uv_reg + 1))) { uv_ok = false; }
                }
                if (!seen_branch) {
                    int k;
                    for (k = in->dst; k <= in->dst + in->rpt; k++) {
                        if (!dh && k < 64) { def_lo |= 1ULL << k; }
                        if (dh == uv_half) {
                            if (k == uv_reg) { uv0_live = false; }
                            if (k == uv_reg + 1) { uv1_live = false; }
                        }
                    }
                }
                break;
            }
            case 4: {
                bool dh = (in->flags & IR3_F_DST_HALF) != 0;
                bool sh = (in->flags & IR3_F_HALF) != 0;
                mark_opd_live_in(&in->a, in->rpt, sh, def_lo, &p->r_live_in_lo);
                if (check_uv && sh == uv_half) {
                    if (uv0_live && opd_reads_reg(&in->a, in->rpt, uv_reg)) { uv_ok = false; }
                    if (uv1_live && opd_reads_reg(&in->a, in->rpt, uv_reg + 1)) { uv_ok = false; }
                }
                if (!seen_branch) {
                    int k;
                    for (k = in->dst; k <= in->dst + in->rpt; k++) {
                        if (!dh && k < 64) { def_lo |= 1ULL << k; }
                        if (dh == uv_half) {
                            if (k == uv_reg) { uv0_live = false; }
                            if (k == uv_reg + 1) { uv1_live = false; }
                        }
                    }
                }
                break;
            }
            case 5: {
                bool dh = (in->flags & IR3_F_DST_HALF) != 0;
                bool sh = !(in->flags & IR3_F_AUX3);
                n_sam++;
                if (n_sam == 1 && n_bary == 1 && !seen_branch && in->opc <= 5 &&
                    !(in->flags & (IR3_F_AUX1 | IR3_F_AUX2)) &&
                    (uint8_t)in->imm16 == uv_reg && sh == uv_half && uv0_live && uv1_live) {
                    sam_samp = in->st; sam_tex = in->dt;
                } else {
                    uv_ok = false;
                }
                if (!seen_branch) {
                    int k;
                    for (k = 0; k < 4; k++) {
                        if (in->cond & (1u << k)) {
                            int r = in->dst + k;
                            if (!dh && r < 64) { def_lo |= 1ULL << r; }
                            if (dh == uv_half) {
                                if (r == uv_reg) { uv0_live = false; }
                                if (r == uv_reg + 1) { uv1_live = false; }
                            }
                        }
                    }
                }
                break;
            }
            default:
                uv_ok = false;
                break;
            }
        }
        if (uv_ok && n_bary == 1 && n_sam == 1) {
            p->fast_kind = FS_FAST_POINTWISE_TEX;
            p->fast_uv_inloc = uv_inloc;
            p->fast_samp = sam_samp;
            p->fast_tex = sam_tex;
        }
    }

    if (p->has_kill || p->uses_rel) { return; }

    for (i = 0; i < p->len; i++) {
        const Ir3Inst *in = &p->inst[i];
        if (in->cat == 0) {
            if (in->opc == 0) { continue; }         /* nop */
            if (in->opc == 6) { break; }            /* end */
            return;                                 /* branch / kill / other */
        }
        if (nops >= 8) { return; }
        ops[nops++] = in;
    }
    if (nops == 0) { return; }

    /* Pattern 1: bary.f (rpt3) out, inloc; end  (pure varying color, e.g. NEW_FS#2) */
    if (nops == 1 && ops[0]->cat == 2 && ops[0]->opc == 57 && ops[0]->rpt == 3 &&
        ops[0]->a.kind == 2 && ops[0]->a.rinc && !ops[0]->a.neg && !ops[0]->a.abs &&
        ops[0]->a.idx >= 0 && ops[0]->a.idx < 60) {
        p->fast_kind = FS_FAST_VARY_COLOR;
        p->fast_uv_inloc = (uint8_t)ops[0]->a.idx;
        p->fast_out_reg = ops[0]->dst;
        p->fast_out_half = (ops[0]->flags & IR3_F_DST_HALF) != 0;
        return;
    }

    /* Pattern 2: bary.f uv -> [bary.f op] -> sam -> [mul.f] -> end
     * Matches NEW_FS#3 (plain tex), NEW_FS#7 (tex * const opacity),
     * NEW_FS#6 (tex * varying opacity), and tex * const RGBA tint. */
    {
        int idx = 0;
        bool has_uv = false, has_op = false;
        uint8_t uv_reg = 0, uv_inloc = 0, op_reg = 0, op_inloc = 0;
        bool uv_half = false, op_half = false;

        while (idx < nops && ops[idx]->cat == 2 && ops[idx]->opc == 57) {
            const Ir3Inst *b = ops[idx++];
            if (b->a.kind != 2 || b->a.neg || b->a.abs || b->a.idx < 0) { return; }
            if (b->rpt == 1 && b->a.rinc && !has_uv && b->a.idx < 62) {
                has_uv = true;
                uv_reg = b->dst;
                uv_half = (b->flags & IR3_F_DST_HALF) != 0;
                uv_inloc = (uint8_t)b->a.idx;
            } else if (b->rpt == 0 && !has_op && b->a.idx < 64) {
                has_op = true;
                op_reg = b->dst;
                op_half = (b->flags & IR3_F_DST_HALF) != 0;
                op_inloc = (uint8_t)b->a.idx;
            } else {
                return;
            }
        }
        if (!has_uv || idx >= nops) { return; }
        if (has_op && op_half == uv_half && (op_reg == uv_reg || op_reg == uv_reg + 1)) { return; }

        const Ir3Inst *sam = ops[idx++];
        if (sam->cat != 5 || sam->opc > 5 || sam->cond != 0xf ||
            (sam->flags & (IR3_F_AUX1 | IR3_F_AUX2))) {
            return;
        }
        bool sam_src_half = !(sam->flags & IR3_F_AUX3);
        if ((uint8_t)sam->imm16 != uv_reg || sam_src_half != uv_half) { return; }

        uint8_t sam_dst = sam->dst;
        bool sam_dst_half = (sam->flags & IR3_F_DST_HALF) != 0;

        if (idx == nops) {
            if (has_op) { return; }
            p->fast_kind = FS_FAST_TEX;
            p->fast_uv_inloc = uv_inloc;
            p->fast_samp = sam->st;
            p->fast_tex = sam->dt;
            p->fast_out_reg = sam_dst;
            p->fast_out_half = sam_dst_half;
            p->fast_mul_mode = 0;
            return;
        }

        if (idx + 1 != nops) { return; }
        const Ir3Inst *mul = ops[idx];
        if (mul->cat != 2 || mul->opc != 3 || mul->rpt != 3 ||
            mul->a.neg || mul->a.abs || mul->b.neg || mul->b.abs) {
            return;
        }
        bool mul_src_half = (mul->flags & IR3_F_HALF) != 0;
        const Opd *other = NULL;
        if (mul->a.kind == 0 && mul->a.idx == sam_dst && mul->a.rinc && mul_src_half == sam_dst_half) {
            other = &mul->b;
        } else if (mul->b.kind == 0 && mul->b.idx == sam_dst && mul->b.rinc && mul_src_half == sam_dst_half) {
            other = &mul->a;
        } else {
            return;
        }

        if (other->kind == 1 && !has_op) {
            p->fast_kind = FS_FAST_TEX;
            p->fast_uv_inloc = uv_inloc;
            p->fast_samp = sam->st;
            p->fast_tex = sam->dt;
            p->fast_out_reg = mul->dst;
            p->fast_out_half = (mul->flags & IR3_F_DST_HALF) != 0;
            p->fast_mul_mode = other->rinc ? 2 : 1;
            p->fast_mul_cidx = (uint16_t)(other->idx & 0x3fff);
            return;
        }
        if (other->kind == 0 && has_op && !other->rinc && other->idx == op_reg && mul_src_half == op_half) {
            if (sam_dst_half == op_half && op_reg >= sam_dst && op_reg <= sam_dst + 3) { return; }
            p->fast_kind = FS_FAST_TEX;
            p->fast_uv_inloc = uv_inloc;
            p->fast_op_inloc = op_inloc;
            p->fast_samp = sam->st;
            p->fast_tex = sam->dt;
            p->fast_out_reg = mul->dst;
            p->fast_out_half = (mul->flags & IR3_F_DST_HALF) != 0;
            p->fast_mul_mode = 3;
            return;
        }
    }
}

static const Ir3Prog *ir3_compile(const uint32_t *code, uint32_t ncode)
{
    uint32_t n = ncode < IR3_MAX_INST ? ncode : IR3_MAX_INST;
    uint32_t h = a3_hash(code, MIN(n * 2, 128u));
    uint32_t s0 = n > 0 ? code[0] : 0, s1 = n > 0 ? code[1] : 0;
    uint32_t s2 = n > 1 ? code[2] : 0, s3 = n > 1 ? code[3] : 0;
    uint32_t i;

    for (i = 0; i < IR3_CACHE_SIZE; i++) {
        Ir3Prog *p = &g_ir3_cache[i];
        if (p->len && p->hash == h && p->ncode == n &&
            p->sig[0] == s0 && p->sig[1] == s1 && p->sig[2] == s2 && p->sig[3] == s3) {
            return p;
        }
    }

    Ir3Prog *p = &g_ir3_cache[g_ir3_next_evict++ & (IR3_CACHE_SIZE - 1)];
    p->hash = h; p->ncode = n;
    p->sig[0] = s0; p->sig[1] = s1; p->sig[2] = s2; p->sig[3] = s3;
    p->len = n;
    p->max_r = 4; p->max_h = 4;
    p->has_kill = false; p->uses_bary = false; p->uses_sam = false; p->uses_rel = false;
    p->r_read_lo = 0;

    for (i = 0; i < n; i++) {
        uint32_t d0 = code[i * 2], d1 = code[i * 2 + 1];
        Ir3Inst *in = &p->inst[i];
        int cat = (d1 >> 29) & 7;
        in->cat = (uint8_t)cat;
        in->d0 = d0; in->d1 = d1;
        in->flags = 0; in->rpt = 0; in->dst = 0; in->opc = 0; in->cond = 0;
        in->st = 0; in->dt = 0; in->imm16 = 0;

        switch (cat) {
        case 0: {
            int opc = (d1 >> 23) & 15, comp = (d1 >> 21) & 3;
            bool inv = (d1 >> 20) & 1;
            in->opc = (uint8_t)opc;
            in->cond = (uint8_t)comp;
            in->imm16 = (int16_t)(d0 & 0xffff);
            if (inv) { in->flags |= IR3_F_AUX1; }
            if (opc == 5) { p->has_kill = true; }
            break;
        }
        case 1: {
            int rpt = (d1 >> 8) & 3, dst = d1 & 0xff;
            int dt = (d1 >> 14) & 7, st = (d1 >> 18) & 7;
            bool dst_rel = (d1 >> 17) & 1;
            bool src_r = (d1 >> 11) & 1, src_c = (d1 >> 21) & 1, src_im = (d1 >> 22) & 1;
            bool dst_half = (dt != 1 && dt != 3 && dt != 5);
            bool src_half = (st != 1 && st != 3 && st != 5);
            bool rel = (d0 & (1u << 11)) && !src_im && !src_c;
            in->rpt = (uint8_t)rpt; in->dst = (uint8_t)dst;
            in->st = (uint8_t)st; in->dt = (uint8_t)dt;
            in->opc = (uint8_t)((src_r ? 1 : 0) | (rel ? 2 : 0));
            if (dst_half) { in->flags |= IR3_F_DST_HALF; }
            if (src_half) { in->flags |= IR3_F_HALF; }
            if (dst_rel)  { in->flags |= IR3_F_AUX1; p->uses_rel = true; }
            if (src_c)    { in->flags |= IR3_F_AUX2; }
            if (src_im) {
                uint32_t v = d0;
                if (st == 0) { v = f2u(h2f((uint16_t)d0)); }
                else if (st == 2) { v = d0 & 0xffffu; }
                else if (st == 4) { v = (uint32_t)(int32_t)(int16_t)d0; }
                else if (st == 6) { v = d0 & 0xffu; }
                else if (st == 7) { v = (uint32_t)(int32_t)(int8_t)d0; }
                in->d0 = v;
                in->flags |= IR3_F_AUX3;
            } else if (rel) {
                p->uses_rel = true;
            } else if (!src_c) {
                prog_touch_reg(p, (int)(d0 & 0x7ff), src_r ? rpt : 0, src_half, true);
            }
            if (!dst_rel) { prog_touch_reg(p, dst, rpt, dst_half, false); }
            break;
        }
        case 2: {
            int rpt = (d1 >> 8) & 3, dst = d1 & 0xff, cond = (d1 >> 16) & 7, opc = (d1 >> 21) & 0x3f;
            bool dst_half_mod = (d1 >> 14) & 1, full = (d1 >> 20) & 1;
            bool dst_is_half = (!full) ^ dst_half_mod;
            bool sat = ((d1 >> 10) & 1) && (opc != 57);
            bool src1_r = (d1 >> 11) & 1, src2_r = (d1 >> 19) & 1;
            bool isf = (opc <= 13);
            bool out_f = (opc <= 13 && opc != 5 && opc != 7) || opc == 57;
            in->rpt = (uint8_t)rpt; in->dst = (uint8_t)dst;
            in->cond = (uint8_t)cond; in->opc = (uint8_t)opc;
            if (dst_is_half) { in->flags |= IR3_F_DST_HALF; }
            if (!full)       { in->flags |= IR3_F_HALF; }
            if (sat)         { in->flags |= IR3_F_SAT; }
            if (isf)         { in->flags |= IR3_F_ISF; }
            if (out_f)       { in->flags |= IR3_F_OUTF; }
            dec_src(&in->a, d0 & 0xffff, (d0 >> 13) & 1, (d0 >> 14) & 1, (d0 >> 15) & 1, src1_r,
                    (d0 >> 12) & 1, (d0 >> 11) & 1, (d0 >> 10) & 1);
            dec_src(&in->b, (d0 >> 16) & 0xffff, (d0 >> 29) & 1, (d0 >> 30) & 1, (d0 >> 31) & 1, src2_r,
                    (d0 >> 28) & 1, (d0 >> 27) & 1, (d0 >> 26) & 1);
            if (opc == 57) { p->uses_bary = true; }
            prog_touch_opd(p, &in->a, rpt, !full);
            prog_touch_opd(p, &in->b, rpt, !full);
            prog_touch_reg(p, dst, rpt, dst_is_half, false);
            break;
        }
        case 3: {
            int rpt = (d1 >> 8) & 3, dst = d1 & 0xff, opc = (d1 >> 23) & 15;
            bool sat = (d1 >> 10) & 1;
            bool dst_half_mod = (d1 >> 14) & 1, src1_r = (d1 >> 11) & 1;
            uint32_t src2f = (d1 >> 15) & 0xff;
            bool src2_c = (d0 >> 13) & 1, src2_r = (d0 >> 15) & 1, src3_r = (d0 >> 29) & 1;
            bool n1 = (d0 >> 14) & 1, n2 = (d0 >> 30) & 1, n3 = (d0 >> 31) & 1;
            bool half = (opc == 0 || opc == 2 || opc == 6 || opc == 8 || opc == 10 || opc == 12 || opc == 14);
            bool dst_is_half = half ^ dst_half_mod;
            bool isf = (opc == 6 || opc == 7 || opc == 12 || opc == 13);
            in->rpt = (uint8_t)rpt; in->dst = (uint8_t)dst; in->opc = (uint8_t)opc;
            if (dst_is_half) { in->flags |= IR3_F_DST_HALF; }
            if (half)        { in->flags |= IR3_F_HALF; }
            if (sat)         { in->flags |= IR3_F_SAT; }
            if (isf)         { in->flags |= IR3_F_ISF; }
            dec_src(&in->a, d0 & 0xfff, false, n1, false, src1_r, (d0 >> 12) & 1, (d0 >> 11) & 1, (d0 >> 10) & 1);
            in->b.kind = src2_c ? 1 : 0; in->b.idx = (int32_t)src2f; in->b.neg = n2; in->b.abs = 0; in->b.rinc = src2_r;
            dec_src(&in->c, (d0 >> 16) & 0xfff, false, n3, false, src3_r, (d0 >> 28) & 1, (d0 >> 27) & 1, (d0 >> 26) & 1);
            prog_touch_opd(p, &in->a, rpt, half);
            prog_touch_opd(p, &in->b, rpt, half);
            prog_touch_opd(p, &in->c, rpt, half);
            prog_touch_reg(p, dst, rpt, dst_is_half, false);
            break;
        }
        case 4: {
            int rpt = (d1 >> 8) & 3, dst = d1 & 0xff, opc = (d1 >> 21) & 0x3f;
            bool dst_half_mod = (d1 >> 14) & 1, full = (d1 >> 20) & 1, src_r = (d1 >> 11) & 1;
            bool dst_is_half = (!full) ^ dst_half_mod;
            bool sat = (d1 >> 10) & 1;
            in->rpt = (uint8_t)rpt; in->dst = (uint8_t)dst; in->opc = (uint8_t)opc;
            if (dst_is_half) { in->flags |= IR3_F_DST_HALF; }
            if (!full)       { in->flags |= IR3_F_HALF; }
            if (sat)         { in->flags |= IR3_F_SAT; }
            dec_src(&in->a, d0 & 0xffff, (d0 >> 13) & 1, (d0 >> 14) & 1, (d0 >> 15) & 1, src_r,
                    (d0 >> 12) & 1, (d0 >> 11) & 1, (d0 >> 10) & 1);
            prog_touch_opd(p, &in->a, rpt, !full);
            prog_touch_reg(p, dst, rpt, dst_is_half, false);
            break;
        }
        case 5: {
            int opc = (d1 >> 22) & 31;
            uint32_t dst = d1 & 0xff, wrmask = (d1 >> 8) & 15, type = (d1 >> 12) & 7;
            bool dst_half = (type != 1 && type != 3 && type != 5);
            bool full = d0 & 1;
            bool is_p = (d1 >> 21) & 1;
            bool s2en = (d1 & (1u << 19)) != 0;
            uint32_t src1 = (d0 >> 1) & 0xff, samp = (d0 >> 21) & 15, tex = (d0 >> 25) & 127;
            in->opc = (uint8_t)opc; in->dst = (uint8_t)dst; in->cond = (uint8_t)wrmask;
            in->imm16 = (int16_t)src1;
            in->st = (uint8_t)(s2en ? ((d0 >> 21) & 0xff) : samp);
            in->dt = (uint8_t)tex;
            if (dst_half) { in->flags |= IR3_F_DST_HALF; }
            if (s2en)     { in->flags |= IR3_F_AUX1; }
            if (is_p)     { in->flags |= IR3_F_AUX2; }
            if (full)     { in->flags |= IR3_F_AUX3; }
            p->uses_sam = true;
            prog_touch_reg(p, (int)src1, is_p ? 2 : 1, !full, true);
            if (s2en) { prog_touch_reg(p, in->st, 1, true, true); }
            prog_touch_reg(p, (int)dst, 3, dst_half, false);
            break;
        }
        default:
            break;
        }
        if (cat == 0 && in->opc == 6) {
            /* Keep decoding in case of branches past an early end */
        }
    }
    if (p->uses_rel) { p->max_r = 272; p->max_h = 272; }
    if (p->max_r > 272) { p->max_r = 272; }
    if (p->max_h > 272) { p->max_h = 272; }
    ir3_classify_fs(p);
    return p;
}

static inline uint32_t opd_get(Sh *s, const Opd *o, int rpt, bool half, bool isfloat)
{
    uint32_t v = 0;
    int i = o->idx + (o->rinc ? rpt : 0);
    switch (o->kind) {
    case 0:
        if (likely(i < 244)) { v = half ? s->h[i] : s->r[i]; }
        else if (i >= 248 && i < 252) { v = s->p[i - 248]; }
        else if (i >= 244 && i < 248) { v = s->a0; }
        else if (i < 272) { v = half ? s->h[i] : s->r[i]; }
        break;
    case 1: v = s->cst[i & 0x3fff]; break;
    case 2:
        if (isfloat) {
            static const float fim_lut[16] = {
                0.0f, 0.5f, 1.0f, 2.0f, 2.7182818f, 3.1415926f, 0.3183099f,
                0.6931472f, 1.4426950f, 0.3010300f, 3.3219281f, 4.0f,
                0.0f, 0.0f, 0.0f, 0.0f
            };
            v = f2u((o->idx >= 0 && o->idx < 12) ? fim_lut[o->idx] : (float)o->idx);
        } else {
            v = (uint32_t)o->idx;
        }
        break;
    case 3: i = s->a0 + o->idx + (o->rinc ? rpt : 0);
        v = (i >= 0 && i < 272) ? (half ? s->h[i] : s->r[i]) : 0; break;
    case 4: i = s->a0 + o->idx + (o->rinc ? rpt : 0);
        v = s->cst[i & 0x3fff]; break;
    }
    if (unlikely(o->abs || o->neg)) {
        if (isfloat) {
            float f = u2f(v);
            if (o->abs) { f = fabsf(f); }
            if (o->neg) { f = -f; }
            v = f2u(f);
        } else {
            int32_t x = (int32_t)v;
            if (o->abs && x < 0) { x = -x; }
            if (o->neg) { x = -x; }
            v = (uint32_t)x;
        }
    }
    return v;
}

static inline void reg_put(Sh *s, int idx, bool half, uint32_t v)
{
    if (likely(idx >= 0 && idx < 244)) {
        if (half) { s->h[idx] = v; } else { s->r[idx] = v; }
        return;
    }
    if (idx >= 248 && idx < 252) { s->p[idx - 248] = v != 0; return; }
    if (idx >= 244 && idx < 248) { s->a0 = (int32_t)v; return; }
    if (idx >= 0 && idx < 272) {
        if (half) { s->h[idx] = v; } else { s->r[idx] = v; }
    }
}

static uint32_t type_conv(uint32_t v, int st, int dt)
{
    bool sf = st <= 1, df = dt <= 1;
    bool ss = (st == 4 || st == 5 || st == 7);
    float f;
    if (sf == df && ((st & 1) == (dt & 1) || (sf && df))) {
        if (!sf && (st >> 1) != (dt >> 1)) { goto numeric; }
        return v;
    }
numeric:
    if (sf) { f = u2f(v); }
    else if (ss) {
        int32_t x = (int32_t)v;
        if (st == 4) { x = (int16_t)v; } else if (st == 7) { x = (int8_t)v; }
        f = (float)x;
        if (!df) { return (uint32_t)x; }
    } else { f = (float)v; if (!df) { return v; } }
    if (df) { return f2u(f); }
    if (f != f) { return 0; }
    return (dt == 3 || dt == 2 || dt == 6) ? (f < 0 ? 0 : (uint32_t)f) : (uint32_t)(int32_t)f;
}

static inline bool cmp_op(int cond, double a, double b)
{
    switch (cond) {
    case 0: return a < b; case 1: return a <= b; case 2: return a > b;
    case 3: return a >= b; case 4: return a == b; default: return a != b;
    }
}

static void sh_run_prog(Sh *s, const Ir3Prog *prog)
{
    uint32_t pc = 0, guard = 0, len = prog->len;
    const Ir3Inst *insts = prog->inst;

    while (pc < len && guard++ < 4000) {
        const Ir3Inst *in = &insts[pc];
        switch (in->cat) {
        case 0: {
            bool pv = s->p[in->cond] ^ ((in->flags & IR3_F_AUX1) != 0);
            if (in->opc == 6) { return; }
            if (in->opc == 5) { if (pv) { s->kill = true; return; } }
            if (in->opc == 1) { if (pv) { pc += in->imm16; continue; } }
            if (in->opc == 2) { pc += in->imm16; continue; }
            break;
        }
        case 1: {
            int rpt = in->rpt, dst = in->dst, st = in->st, dt = in->dt, i;
            bool dst_half = (in->flags & IR3_F_DST_HALF) != 0;
            bool src_half = (in->flags & IR3_F_HALF) != 0;
            bool dst_rel = (in->flags & IR3_F_AUX1) != 0;
            bool src_c = (in->flags & IR3_F_AUX2) != 0;
            bool src_im = (in->flags & IR3_F_AUX3) != 0;
            bool src_r = (in->opc & 1) != 0, rel = (in->opc & 2) != 0;
            uint32_t lv = 0;
            for (i = 0; i <= rpt; i++) {
                uint32_t v;
                int didx = dst_rel ? (s->a0 + (int8_t)dst + i) : (dst + i);
                if (i > 0 && !src_r && !src_im) {
                    v = lv;
                    if (st != dt) { v = type_conv(v, st, dt); }
                    reg_put(s, didx, dst_half, v);
                    continue;
                }
                if (src_im) {
                    v = in->d0;
                } else if (src_c) {
                    v = s->cst[((in->d0 & 0xfff) + (src_r ? i : 0)) & 0x3fff];
                } else if (rel) {
                    int32_t off = in->d0 & 0x3ff; if (off & 0x200) { off -= 0x400; }
                    int idx = s->a0 + off + (src_r ? i : 0);
                    v = (in->d0 & (1u << 10)) ? s->cst[idx & 0x3fff] : (src_half ? s->h[idx & 255] : s->r[idx & 255]);
                } else {
                    int idx = (in->d0 & 0x7ff) + (src_r ? i : 0);
                    if (likely(idx < 244)) { v = src_half ? s->h[idx] : s->r[idx]; }
                    else if (idx >= 248 && idx < 252) { v = s->p[idx - 248]; }
                    else if (idx >= 244 && idx < 248) { v = s->a0; }
                    else { v = src_half ? s->h[idx & 255] : s->r[idx & 255]; }
                }
                lv = v;
                if (st != dt) { v = type_conv(v, st, dt); }
                reg_put(s, didx, dst_half, v);
            }
            break;
        }
        case 2: {
            int rpt = in->rpt, dst = in->dst, opc = in->opc, i;
            bool dst_is_half = (in->flags & IR3_F_DST_HALF) != 0;
            bool half = (in->flags & IR3_F_HALF) != 0;
            bool sat = (in->flags & IR3_F_SAT) != 0;
            bool isf = (in->flags & IR3_F_ISF) != 0;
            bool out_is_float = (in->flags & IR3_F_OUTF) != 0;
            if (opc == 57) {
                /* Fast path for bary.f */
                const float *v0p = s->vv[0], *v1p = s->vv[1], *v2p = s->vv[2];
                for (i = 0; i <= rpt; i++) {
                    uint32_t inloc;
                    if (likely(in->a.kind == 2)) {
                        inloc = (uint32_t)(in->a.idx + (in->a.rinc ? i : 0));
                    } else {
                        inloc = opd_get(s, &in->a, i, half, false) & 0xff;
                    }
                    uint32_t loc = inloc + 8;
                    uint32_t imode = (inloc < 64) ? ((s->vinterp[inloc >> 4] >> ((inloc & 15) * 2)) & 3) : 0;
                    if (loc >= NVAR) { loc = NVAR - 1; }
                    float rf;
                    if (imode == 2) { rf = 0.0f; }
                    else if (imode == 3) { rf = 1.0f; }
                    else {
                        float v0 = v0p ? v0p[loc] : 0, v1 = v1p ? v1p[loc] : 0, v2 = v2p ? v2p[loc] : 0;
                        bool is_flat = s->flat || (imode == 1);
                        rf = is_flat ? (s->provoking_last ? v2 : v0) : (v0 + s->bi * (v1 - v0) + s->bj * (v2 - v0));
                    }
                    reg_put(s, dst + i, dst_is_half, f2u(rf));
                }
                break;
            }
            uint32_t latch_a = 0, latch_b = 0;
            for (i = 0; i <= rpt; i++) {
                uint32_t ua = (i == 0 || in->a.rinc) ? opd_get(s, &in->a, i, half, isf) : latch_a;
                uint32_t ub = (i == 0 || in->b.rinc) ? opd_get(s, &in->b, i, half, isf) : latch_b;
                uint32_t r = 0;
                if (i == 0) { latch_a = ua; latch_b = ub; }
                float fa = u2f(ua), fb = u2f(ub);
                int32_t sa = (int32_t)ua, sb = (int32_t)ub;
                switch (opc) {
                case 0: r = f2u(fa + fb); break;
                case 1: r = f2u(fminf(fa, fb)); break;
                case 2: r = f2u(fmaxf(fa, fb)); break;
                case 3: r = f2u(fa * fb); break;
                case 4: r = f2u(fa > 0 ? 1.0f : (fa < 0 ? -1.0f : 0.0f)); break;
                case 5: case 7: r = cmp_op(in->cond, fa, fb); break;
                case 6: r = ua; break;
                case 9: r = f2u(floorf(fa)); break;
                case 10: r = f2u(ceilf(fa)); break;
                case 11: r = f2u(rintf(fa)); break;
                case 12: r = f2u(roundf(fa)); break;
                case 13: r = f2u(truncf(fa)); break;
                case 16: case 17: r = ua + ub; break;
                case 18: case 19: r = ua - ub; break;
                case 20: case 33: r = cmp_op(in->cond, (double)ua, (double)ub); break;
                case 21: case 34: r = cmp_op(in->cond, (double)sa, (double)sb); break;
                case 22: r = ua < ub ? ua : ub; break;
                case 23: r = sa < sb ? ua : ub; break;
                case 24: r = ua > ub ? ua : ub; break;
                case 25: r = sa > sb ? ua : ub; break;
                case 26: r = ua; break;
                case 28: r = ua & ub; break;
                case 29: r = ua | ub; break;
                case 30: r = ~ua; break;
                case 31: r = ua ^ ub; break;
                case 48: r = (ua & 0xffffffu) * (ub & 0xffffffu); break;
                case 49: {
                    int32_t s24a = ((int32_t)(ua << 8)) >> 8, s24b = ((int32_t)(ub << 8)) >> 8;
                    r = (uint32_t)(s24a * s24b);
                    break;
                }
                case 50: r = ua * ub; break;
                case 54: r = ua << (ub & 31); break;
                case 55: r = ua >> (ub & 31); break;
                case 56: r = (uint32_t)(sa >> (ub & 31)); break;
                default: {
                    static uint64_t seen_cat2;
                    if (!(seen_cat2 & (1ULL << opc))) {
                        seen_cat2 |= 1ULL << opc;
                        fprintf(stderr, "[a3xx] unhandled cat2 opc=%d d0=%08x d1=%08x\n", opc, in->d0, in->d1);
                    }
                    break;
                }
                }
                if (sat && out_is_float) {
                    float fr = u2f(r);
                    if (fr < 0.0f) { fr = 0.0f; } else if (fr > 1.0f) { fr = 1.0f; }
                    r = f2u(fr);
                }
                if (opc == 5 || opc == 7 || opc == 20 || opc == 21 || opc == 33 || opc == 34) {
                    if (dst >= 248 && dst < 252) { s->p[dst - 248 + i] = r != 0; continue; }
                }
                reg_put(s, dst + i, dst_is_half, r);
            }
            break;
        }
        case 3: {
            int rpt = in->rpt, dst = in->dst, opc = in->opc, i;
            bool dst_is_half = (in->flags & IR3_F_DST_HALF) != 0;
            bool half = (in->flags & IR3_F_HALF) != 0;
            bool sat = (in->flags & IR3_F_SAT) != 0;
            bool isf = (in->flags & IR3_F_ISF) != 0;
            uint32_t la = 0, lb = 0, lc = 0;
            for (i = 0; i <= rpt; i++) {
                uint32_t ua = (i == 0 || in->a.rinc) ? opd_get(s, &in->a, i, half, isf) : la;
                uint32_t ub = (i == 0 || in->b.rinc) ? opd_get(s, &in->b, i, half, isf) : lb;
                uint32_t uc = (i == 0 || in->c.rinc) ? opd_get(s, &in->c, i, half, isf) : lc;
                uint32_t r = 0;
                if (i == 0) { la = ua; lb = ub; lc = uc; }
                switch (opc) {
                case 6: case 7: r = f2u(u2f(ua) * u2f(ub) + u2f(uc)); break;
                case 4: r = ((ua & 0xffffffu) * (ub & 0xffffffu)) + uc; break;
                case 5: {
                    int32_t s24a = ((int32_t)(ua << 8)) >> 8, s24b = ((int32_t)(ub << 8)) >> 8;
                    r = (uint32_t)(s24a * s24b + (int32_t)uc);
                    break;
                }
                case 0: r = (ua & 0xffffu) * (ub & 0xffffu) + uc; break;
                case 2: r = (uint32_t)((int32_t)(int16_t)ua * (int32_t)(int16_t)ub + (int32_t)uc); break;
                case 8: case 9: r = (ub != 0) ? ua : uc; break;
                case 10: r = ((int16_t)ub >= 0) ? ua : uc; break;
                case 11: r = ((int32_t)ub >= 0) ? ua : uc; break;
                case 12: case 13: r = (u2f(ub) >= 0.0f) ? ua : uc; break;
                default: {
                    static uint32_t seen_cat3;
                    if (!(seen_cat3 & (1u << opc))) {
                        seen_cat3 |= 1u << opc;
                        fprintf(stderr, "[a3xx] unhandled cat3 opc=%d d0=%08x d1=%08x\n", opc, in->d0, in->d1);
                    }
                    break;
                }
                }
                if (sat && isf) {
                    float fr = u2f(r);
                    if (fr < 0.0f) { fr = 0.0f; } else if (fr > 1.0f) { fr = 1.0f; }
                    r = f2u(fr);
                }
                reg_put(s, dst + i, dst_is_half, r);
            }
            break;
        }
        case 4: {
            int rpt = in->rpt, dst = in->dst, opc = in->opc, i;
            bool dst_is_half = (in->flags & IR3_F_DST_HALF) != 0;
            bool half = (in->flags & IR3_F_HALF) != 0;
            bool sat = (in->flags & IR3_F_SAT) != 0;
            uint32_t lx = 0;
            for (i = 0; i <= rpt; i++) {
                uint32_t ux = (i == 0 || in->a.rinc) ? opd_get(s, &in->a, i, half, true) : lx;
                if (i == 0) { lx = ux; }
                float x = u2f(ux), r = 0;
                switch (opc) {
                case 0: r = 1.0f / x; break;
                case 1: r = 1.0f / sqrtf(x); break;
                case 2: r = log2f(x); break;
                case 3: r = exp2f(x); break;
                case 4: r = sinf(x); break;
                case 5: r = cosf(x); break;
                case 6: r = sqrtf(x); break;
                default: break;
                }
                if (sat) {
                    if (r < 0.0f) { r = 0.0f; } else if (r > 1.0f) { r = 1.0f; }
                }
                reg_put(s, dst + i, dst_is_half, f2u(r));
            }
            break;
        }
        case 5: {
            int opc = in->opc, k;
            uint32_t dst = in->dst, wrmask = in->cond;
            bool dst_half = (in->flags & IR3_F_DST_HALF) != 0;
            bool s2en = (in->flags & IR3_F_AUX1) != 0;
            bool is_p = (in->flags & IR3_F_AUX2) != 0;
            bool full = (in->flags & IR3_F_AUX3) != 0;
            uint32_t src1 = (uint32_t)in->imm16;
            uint32_t samp = in->st, tex = in->dt;
            float c0, c1, out[4];
            if (s2en) {
                uint32_t sv = s->h[in->st];
                samp = sv & 0xff; tex = (sv >> 8) & 0xff;
            }
            c0 = u2f(full ? s->r[src1 & 255] : s->h[src1 & 255]);
            c1 = u2f(full ? s->r[(src1 + 1) & 255] : s->h[(src1 + 1) & 255]);
            if (unlikely(is_p)) {
                float pw = u2f(full ? s->r[(src1 + 2) & 255] : s->h[(src1 + 2) & 255]);
                if (pw != 0.0f) { c0 /= pw; c1 /= pw; }
            }
            if (likely(opc <= 5)) {
                a3_sample_tex(s, samp, tex, c0, c1, out);
                for (k = 0; k < 4; k++) {
                    if (wrmask & (1u << k)) {
                        reg_put(s, (int)(dst + k), dst_half, f2u(out[k]));
                    }
                }
            } else {
                static uint32_t seen_cat5;
                if (!(seen_cat5 & (1u << opc))) {
                    seen_cat5 |= 1u << opc;
                    fprintf(stderr, "[a3xx] unhandled cat5 opc=%d d0=%08x d1=%08x\n", opc, in->d0, in->d1);
                }
            }
            break;
        }
        default: {
            static uint32_t seen_cat;
            if (!(seen_cat & (1u << in->cat))) {
                seen_cat |= 1u << in->cat;
                fprintf(stderr, "[a3xx] unhandled cat%d instr %08x %08x\n", in->cat, in->d0, in->d1);
            }
            break;
        }
        }
        if (unlikely(s->tr)) {
            int q;
            fprintf(stderr, "[a3xx] TR pc=%u %08x %08x | h:", pc, in->d0, in->d1);
            for (q = 0; q < 8; q++) { fprintf(stderr, " %g", u2f(s->h[q])); }
            fprintf(stderr, " | r:");
            for (q = 0; q < 8; q++) { fprintf(stderr, " %g", u2f(s->r[q])); }
            fprintf(stderr, " | p:%d%d%d%d\n", s->p[0], s->p[1], s->p[2], s->p[3]);
        }
        pc++;
    }
}

/* ------------------------------------------------------------------ */
/* Textures (per-draw descriptor cache + direct host-RAM sampling)     */
/* ------------------------------------------------------------------ */

typedef struct A3Tex { int dummy; } A3Tex;

static float srgb2lin(float c) { return c <= 0.04045f ? c / 12.92f : powf((c + 0.055f) / 1.055f, 2.4f); }

static inline void apply_swap_read(int swap, float c[4])
{
    float r = c[0], g = c[1], b = c[2], a = c[3];
    switch (swap) {
    case WXYZ: c[0] = b; c[1] = g; c[2] = r; c[3] = a; break;
    case ZYXW: c[0] = g; c[1] = b; c[2] = a; c[3] = r; break;
    case XYZW: c[0] = a; c[1] = b; c[2] = g; c[3] = r; break;
    default: break; /* WZYX */
    }
}

static inline void apply_swap_write(int swap, float c[4])
{
    float r = c[0], g = c[1], b = c[2], a = c[3];
    switch (swap) {
    case WXYZ: c[0] = b; c[1] = g; c[2] = r; c[3] = a; break;
    case ZYXW: c[0] = a; c[1] = r; c[2] = g; c[3] = b; break;
    case XYZW: c[0] = a; c[1] = b; c[2] = g; c[3] = r; break;
    default: break; /* WZYX */
    }
}

#define TEX_MAX_PAGES 512

typedef struct A3TexSlot {
    uint32_t gen;
    uint32_t key;
    uint32_t w, h, pitch, base, bpp;
    int fmt, swap, wrs, wrt;
    bool tiled, linear, unnorm, srgb;
    uint8_t sw[4];
    uint8_t chan_map[4];        /* 0..3 = byte offset in RGBA8888, 4 = 0.0f, 5 = 1.0f */
    uint8_t fast_kind;          /* 0 = generic, 1 = RGBA8888 !srgb (tiled or linear), 2 = A8 !srgb */
    uint32_t base_off;          /* base & 0xfff */
    uint32_t n_pages;           /* >0 iff all texture pages are pre-resolved in pages[] */
    const uint8_t *pages[TEX_MAX_PAGES];
} A3TexSlot;

#define TEX_CACHE_SLOTS 8
static A3TexSlot g_tex_cache[TEX_CACHE_SLOTS];
static uint32_t g_tex_gen = 1;

static inline int wrap_coord(int c, int n, int mode)
{
    if (likely(mode == A3XX_TEX_CLAMP_TO_EDGE || mode == A3XX_TEX_CLAMP_TO_BORDER)) {
        return c < 0 ? 0 : (c >= n ? n - 1 : c);
    }
    if (mode == A3XX_TEX_REPEAT) {
        c %= n;
        return c < 0 ? c + n : c;
    }
    if (mode == A3XX_TEX_MIRROR_REPEAT) {
        int m = c % (2 * n);
        if (m < 0) { m += 2 * n; }
        return m < n ? m : 2 * n - 1 - m;
    }
    return c < 0 ? 0 : (c >= n ? n - 1 : c);
}

static const A3TexSlot *a3_get_tex_slot(uint32_t samp, uint32_t tex)
{
    uint32_t key = (samp << 8) | tex;
    uint32_t idx = (samp + tex) & (TEX_CACHE_SLOTS - 1);
    A3TexSlot *ts = &g_tex_cache[idx];
    if (likely(ts->gen == g_tex_gen && ts->key == key)) {
        return ts;
    }
    uint32_t tpl = a3->reg[REG_A3XX_TPL1_TP_FS_TEX_OFFSET];
    uint32_t soff = (tpl & 0xff) + samp, toff = ((tpl >> 8) & 0xff) + tex;
    const uint32_t *sm = &a3->state[2][0][soff * 2];
    const uint32_t *tc = &a3->state[2][1][toff * 4];
    uint32_t indx = FLDV(tc[2], TEX_CONST_2_INDX);
    int k;

    ts->gen = g_tex_gen;
    ts->key = key;
    ts->w = FLDV(tc[1], TEX_CONST_1_WIDTH);
    ts->h = FLDV(tc[1], TEX_CONST_1_HEIGHT);
    ts->pitch = FLDV(tc[2], TEX_CONST_2_PITCH);
    ts->fmt = FLDV(tc[0], TEX_CONST_0_FMT);
    ts->swap = FLDV(tc[2], TEX_CONST_2_SWAP);
    ts->tiled = (tc[0] & A3XX_TEX_CONST_0_TILED) != 0;
    ts->base = a3->state[3][1][(((tpl >> 16) & 0xffff) + indx) & 0x3fff] & ~0x1fu;
    ts->wrs = FLDV(sm[0], TEX_SAMP_0_WRAP_S);
    ts->wrt = FLDV(sm[0], TEX_SAMP_0_WRAP_T);
    ts->linear = FLDV(sm[0], TEX_SAMP_0_XY_MAG) == A3XX_TEX_LINEAR;
    ts->unnorm = (sm[0] & A3XX_TEX_SAMP_0_UNNORM_COORDS) != 0;
    ts->srgb = (tc[0] & A3XX_TEX_CONST_0_SRGB) != 0;
    ts->sw[0] = (uint8_t)FLDV(tc[0], TEX_CONST_0_SWIZ_X);
    ts->sw[1] = (uint8_t)FLDV(tc[0], TEX_CONST_0_SWIZ_Y);
    ts->sw[2] = (uint8_t)FLDV(tc[0], TEX_CONST_0_SWIZ_Z);
    ts->sw[3] = (uint8_t)FLDV(tc[0], TEX_CONST_0_SWIZ_W);

    switch (ts->fmt) {
    case TFMT_8_8_8_8_UNORM: case TFMT_8_8_8_8_SNORM: case TFMT_8_8_8_8_UINT: case TFMT_8_8_8_8_SINT:
    case TFMT_10_10_10_2_UNORM: case TFMT_2_10_10_10_UNORM: case TFMT_32_FLOAT: case TFMT_16_16_FLOAT:
    case TFMT_X8Z24_UNORM: case TFMT_Z32_FLOAT: ts->bpp = 4; break;
    case TFMT_5_6_5_UNORM: case TFMT_4_4_4_4_UNORM: case TFMT_5_5_5_1_UNORM:
    case TFMT_L8_A8_UNORM: case TFMT_8_8_UNORM: case TFMT_16_FLOAT: case TFMT_Z16_UNORM: ts->bpp = 2; break;
    case TFMT_A8_UNORM: case TFMT_L8_UNORM: case TFMT_8_UNORM: case TFMT_8_SNORM:
    case TFMT_8_UINT: case TFMT_8_SINT: ts->bpp = 1; break;
    case TFMT_8_8_8_UNORM: ts->bpp = 3; break;
    case TFMT_16_16_16_16_FLOAT: ts->bpp = 8; break;
    default: ts->bpp = 4; break;
    }

    static const uint8_t swap_lut[4][4] = {
        { 0, 1, 2, 3 }, /* WZYX */
        { 2, 1, 0, 3 }, /* WXYZ */
        { 1, 2, 3, 0 }, /* ZYXW */
        { 3, 2, 1, 0 }, /* XYZW */
    };
    const uint8_t *sl = swap_lut[ts->swap & 3];
    for (k = 0; k < 4; k++) {
        if (ts->sw[k] < 4) { ts->chan_map[k] = sl[ts->sw[k]]; }
        else if (ts->sw[k] == A3XX_TEX_ONE) { ts->chan_map[k] = 5; }
        else { ts->chan_map[k] = 4; }
    }

    if (!ts->srgb && ts->fmt == TFMT_8_8_8_8_UNORM) {
        ts->fast_kind = 1;
    } else if (!ts->srgb && ts->fmt == TFMT_A8_UNORM) {
        ts->fast_kind = 2;
    } else {
        ts->fast_kind = 0;
    }

    ts->base_off = ts->base & 0xfffu;
    ts->n_pages = 0;
    if (ts->fast_kind != 0 && ts->w && ts->h && ts->base && ts->pitch) {
        uint32_t rows = ts->tiled ? ((ts->h + 3u) >> 2) : ts->h;
        uint64_t row_bytes = ts->tiled ? ((uint64_t)((ts->w + 3u) >> 2) * 16u * ts->bpp)
                                       : ((uint64_t)ts->w * ts->bpp);
        uint64_t ext1 = (uint64_t)rows * ts->pitch;
        uint64_t ext2 = (rows > 0 ? (uint64_t)(rows - 1u) * ts->pitch : 0) + row_bytes;
        uint64_t extent = ext1 > ext2 ? ext1 : ext2;
        uint64_t np = ((uint64_t)ts->base_off + extent + 0xfffu) >> 12;
        if (np > 0 && np <= TEX_MAX_PAGES) {
            uint32_t pbase = ts->base & ~0xfffu;
            uint32_t pi;
            bool all_ok = true;
            for (pi = 0; pi < (uint32_t)np; pi++) {
                uint8_t *hp = a3_xlate_host(pbase + (pi << 12));
                if (!hp) { all_ok = false; break; }
                ts->pages[pi] = hp;
            }
            if (all_ok) { ts->n_pages = (uint32_t)np; }
        }
    }

    if (unlikely(g_diag)) {
        static uint32_t seen_tex[64];
        static int nseen_tex;
        uint32_t dkey = (ts->w ^ (ts->h << 11) ^ (ts->pitch << 17) ^ (ts->fmt << 24) ^ (ts->tiled << 30) ^ (ts->swap << 28));
        int j; bool dup = false;
        for (j = 0; j < nseen_tex; j++) { if (seen_tex[j] == dkey) { dup = true; break; } }
        if (!dup && nseen_tex < 64) {
            seen_tex[nseen_tex++] = dkey;
            fprintf(stderr, "[a3xx-diag] TEX w=%u h=%u pitch=%u fmt=%d tiled=%d swap=%d swiz=%u,%u,%u,%u srgb=%d base=%08x\n",
                    ts->w, ts->h, ts->pitch, ts->fmt, ts->tiled, ts->swap,
                    ts->sw[0], ts->sw[1], ts->sw[2], ts->sw[3], ts->srgb, ts->base);
        }
    }
    return ts;
}

static bool tex_texel_generic(const A3TexSlot *ts, int x, int y, float out[4])
{
    uint8_t px[16] = { 0 };
    uint32_t va;
    if (ts->tiled) {
        va = ts->base + (uint32_t)(y >> 2) * ts->pitch + (uint32_t)(x >> 2) * 16 * ts->bpp
             + (uint32_t)(((y & 3) * 4) + (x & 3)) * ts->bpp;
    } else {
        va = ts->base + (uint32_t)y * ts->pitch + (uint32_t)x * ts->bpp;
    }
    if (!vm_rd(va, px, ts->bpp)) {
        out[0] = out[1] = out[2] = out[3] = 0;
        return false;
    }
    switch (ts->fmt) {
    case TFMT_8_8_8_8_UNORM:
        out[0] = px[0] * INV255; out[1] = px[1] * INV255; out[2] = px[2] * INV255; out[3] = px[3] * INV255; break;
    case TFMT_8_8_8_UNORM:
        out[0] = px[0] * INV255; out[1] = px[1] * INV255; out[2] = px[2] * INV255; out[3] = 1; break;
    case TFMT_5_6_5_UNORM: {
        uint16_t v = px[0] | (px[1] << 8);
        out[0] = (v & 31) * (1.0f / 31.f); out[1] = ((v >> 5) & 63) * (1.0f / 63.f);
        out[2] = (v >> 11) * (1.0f / 31.f); out[3] = 1;
        break; }
    case TFMT_4_4_4_4_UNORM: {
        uint16_t v = px[0] | (px[1] << 8);
        out[0] = (v & 15) * (1.0f / 15.f); out[1] = ((v >> 4) & 15) * (1.0f / 15.f);
        out[2] = ((v >> 8) & 15) * (1.0f / 15.f); out[3] = (v >> 12) * (1.0f / 15.f);
        break; }
    case TFMT_5_5_5_1_UNORM: {
        uint16_t v = px[0] | (px[1] << 8);
        out[0] = (v & 31) * (1.0f / 31.f); out[1] = ((v >> 5) & 31) * (1.0f / 31.f);
        out[2] = ((v >> 10) & 31) * (1.0f / 31.f); out[3] = (v >> 15) & 1;
        break; }
    case TFMT_A8_UNORM: out[0] = out[1] = out[2] = 0; out[3] = px[0] * INV255; break;
    case TFMT_L8_UNORM: out[0] = out[1] = out[2] = px[0] * INV255; out[3] = 1; break;
    case TFMT_8_UNORM: out[0] = px[0] * INV255; out[1] = out[2] = 0; out[3] = 1; break;
    case TFMT_L8_A8_UNORM: out[0] = out[1] = out[2] = px[0] * INV255; out[3] = px[1] * INV255; break;
    case TFMT_8_8_UNORM: out[0] = px[0] * INV255; out[1] = px[1] * INV255; out[2] = 0; out[3] = 1; break;
    case TFMT_16_16_16_16_FLOAT:
        out[0] = h2f(px[0] | (px[1] << 8)); out[1] = h2f(px[2] | (px[3] << 8));
        out[2] = h2f(px[4] | (px[5] << 8)); out[3] = h2f(px[6] | (px[7] << 8)); break;
    case TFMT_16_FLOAT:
        out[0] = h2f(px[0] | (px[1] << 8)); out[1] = out[2] = 0; out[3] = 1; break;
    case TFMT_32_FLOAT: {
        uint32_t u; memcpy(&u, px, 4); out[0] = u2f(u); out[1] = out[2] = 0; out[3] = 1; break; }
    default:
        out[0] = px[0] * INV255; out[1] = px[1] * INV255; out[2] = px[2] * INV255; out[3] = px[3] * INV255; break;
    }
    if (ts->bpp >= 2 && ts->swap != WZYX) {
        apply_swap_read(ts->swap, out);
    }
    return true;
}

static inline const uint8_t *tex_ptr4(uint32_t va, uint8_t fallback[4])
{
    uint8_t *p = a3_xlate_host(va);
    if (likely(p && ((va & 0xfff) <= 0xffc))) { return p; }
    if (!vm_rd(va, fallback, 4)) { fallback[0] = fallback[1] = fallback[2] = fallback[3] = 0; }
    return fallback;
}

static inline uint8_t tex_byte1(uint32_t va)
{
    uint8_t *p = a3_xlate_host(va);
    if (likely(p)) { return *p; }
    uint8_t b = 0;
    vm_rd(va, &b, 1);
    return b;
}

static inline const uint8_t *tex_rgba_tiled_ptr(const A3TexSlot *ts, int x, int y)
{
    uint32_t off = ts->base_off + (uint32_t)(y >> 2) * ts->pitch
                 + ((uint32_t)(x >> 2) << 6)
                 + ((((uint32_t)y & 3u) << 4) | (((uint32_t)x & 3u) << 2));
    return ts->pages[off >> 12] + (off & 0xfffu);
}

static inline const uint8_t *tex_rgba_lin_ptr(const A3TexSlot *ts, int x, int y)
{
    uint32_t off = ts->base_off + (uint32_t)y * ts->pitch + ((uint32_t)x << 2);
    return ts->pages[off >> 12] + (off & 0xfffu);
}

static inline uint8_t tex_a8_tiled_byte(const A3TexSlot *ts, int x, int y)
{
    uint32_t off = ts->base_off + (uint32_t)(y >> 2) * ts->pitch
                 + ((uint32_t)(x >> 2) << 4)
                 + ((((uint32_t)y & 3u) << 2) | ((uint32_t)x & 3u));
    return ts->pages[off >> 12][off & 0xfffu];
}

static inline uint8_t tex_a8_lin_byte(const A3TexSlot *ts, int x, int y)
{
    uint32_t off = ts->base_off + (uint32_t)y * ts->pitch + (uint32_t)x;
    return ts->pages[off >> 12][off & 0xfffu];
}

static inline const uint8_t *tex_rgba_any(const A3TexSlot *ts, int x, int y, uint8_t fb[4])
{
    if (likely(ts->n_pages)) {
        return ts->tiled ? tex_rgba_tiled_ptr(ts, x, y) : tex_rgba_lin_ptr(ts, x, y);
    }
    uint32_t va = ts->tiled
        ? (ts->base + (uint32_t)(y >> 2) * ts->pitch + ((uint32_t)(x >> 2) << 6)
           + ((((uint32_t)y & 3u) << 4) | (((uint32_t)x & 3u) << 2)))
        : (ts->base + (uint32_t)y * ts->pitch + ((uint32_t)x << 2));
    return tex_ptr4(va, fb);
}

static inline uint8_t tex_a8_any(const A3TexSlot *ts, int x, int y)
{
    if (likely(ts->n_pages)) {
        return ts->tiled ? tex_a8_tiled_byte(ts, x, y) : tex_a8_lin_byte(ts, x, y);
    }
    uint32_t va = ts->tiled
        ? (ts->base + (uint32_t)(y >> 2) * ts->pitch + ((uint32_t)(x >> 2) << 4)
           + ((((uint32_t)y & 3u) << 2) | ((uint32_t)x & 3u)))
        : (ts->base + (uint32_t)y * ts->pitch + (uint32_t)x);
    return tex_byte1(va);
}

static float a3_sample_tex(Sh *s, uint32_t samp, uint32_t tex, float u, float v, float out[4])
{
    if (unlikely(s->sam_override)) {
        out[0] = s->sam_override_val[0]; out[1] = s->sam_override_val[1];
        out[2] = s->sam_override_val[2]; out[3] = s->sam_override_val[3];
        return 0;
    }
    const A3TexSlot *ts = a3_get_tex_slot(samp, tex);
    int k;
    (void)s;

    if (unlikely(!ts->w || !ts->h || !ts->base)) {
        out[0] = out[1] = out[2] = 0; out[3] = 1;
        return 0;
    }
    if (!ts->unnorm) { u *= (float)ts->w; v *= (float)ts->h; }

    /* Ultra-fast path 1: RGBA8888 (tiled or linear), non-sRGB */
    if (likely(ts->fast_kind == 1)) {
        if (!ts->linear) {
            int x = wrap_coord((int)floorf(u), (int)ts->w, ts->wrs);
            int y = wrap_coord((int)floorf(v), (int)ts->h, ts->wrt);
            uint8_t fb[4];
            const uint8_t *p = tex_rgba_any(ts, x, y, fb);
            for (k = 0; k < 4; k++) {
                uint8_t cm = ts->chan_map[k];
                out[k] = cm < 4 ? (p[cm] * INV255) : (cm == 5 ? 1.0f : 0.0f);
            }
            return 0;
        }
        float fx = u - 0.5f, fy = v - 0.5f;
        int x0 = (int)floorf(fx), y0 = (int)floorf(fy);
        float ax = fx - (float)x0, ay = fy - (float)y0;
        float omx = 1.0f - ax, omy = 1.0f - ay;
        float w00 = omx * omy * INV255, w10 = ax * omy * INV255;
        float w01 = omx * ay * INV255,  w11 = ax * ay * INV255;
        uint8_t fb00[4], fb10[4], fb01[4], fb11[4];
        const uint8_t *p00, *p10, *p01, *p11;

        if (likely(x0 >= 0 && x0 + 1 < (int)ts->w && y0 >= 0 && y0 + 1 < (int)ts->h)) {
            if (likely(ts->n_pages)) {
                if (ts->tiled) {
                    p00 = tex_rgba_tiled_ptr(ts, x0, y0);
                    p10 = tex_rgba_tiled_ptr(ts, x0 + 1, y0);
                    p01 = tex_rgba_tiled_ptr(ts, x0, y0 + 1);
                    p11 = tex_rgba_tiled_ptr(ts, x0 + 1, y0 + 1);
                } else {
                    p00 = tex_rgba_lin_ptr(ts, x0, y0);
                    p10 = tex_rgba_lin_ptr(ts, x0 + 1, y0);
                    p01 = tex_rgba_lin_ptr(ts, x0, y0 + 1);
                    p11 = tex_rgba_lin_ptr(ts, x0 + 1, y0 + 1);
                }
            } else {
                p00 = tex_rgba_any(ts, x0, y0, fb00);
                p10 = tex_rgba_any(ts, x0 + 1, y0, fb10);
                p01 = tex_rgba_any(ts, x0, y0 + 1, fb01);
                p11 = tex_rgba_any(ts, x0 + 1, y0 + 1, fb11);
            }
        } else {
            int cx0 = wrap_coord(x0, (int)ts->w, ts->wrs), cx1 = wrap_coord(x0 + 1, (int)ts->w, ts->wrs);
            int cy0 = wrap_coord(y0, (int)ts->h, ts->wrt), cy1 = wrap_coord(y0 + 1, (int)ts->h, ts->wrt);
            p00 = tex_rgba_any(ts, cx0, cy0, fb00);
            p10 = tex_rgba_any(ts, cx1, cy0, fb10);
            p01 = tex_rgba_any(ts, cx0, cy1, fb01);
            p11 = tex_rgba_any(ts, cx1, cy1, fb11);
        }
        for (k = 0; k < 4; k++) {
            uint8_t cm = ts->chan_map[k];
            if (cm < 4) {
                out[k] = p00[cm] * w00 + p10[cm] * w10 + p01[cm] * w01 + p11[cm] * w11;
            } else {
                out[k] = (cm == 5) ? 1.0f : 0.0f;
            }
        }
        return 0;
    }

    /* Ultra-fast path 2: A8 (fonts/glyph masks, tiled or linear), non-sRGB */
    if (ts->fast_kind == 2) {
        float a;
        if (!ts->linear) {
            int x = wrap_coord((int)floorf(u), (int)ts->w, ts->wrs);
            int y = wrap_coord((int)floorf(v), (int)ts->h, ts->wrt);
            a = tex_a8_any(ts, x, y) * INV255;
        } else {
            float fx = u - 0.5f, fy = v - 0.5f;
            int x0 = (int)floorf(fx), y0 = (int)floorf(fy);
            float ax = fx - (float)x0, ay = fy - (float)y0;
            uint8_t b00, b10, b01, b11;
            if (likely(x0 >= 0 && x0 + 1 < (int)ts->w && y0 >= 0 && y0 + 1 < (int)ts->h)) {
                b00 = tex_a8_any(ts, x0, y0);
                b10 = tex_a8_any(ts, x0 + 1, y0);
                b01 = tex_a8_any(ts, x0, y0 + 1);
                b11 = tex_a8_any(ts, x0 + 1, y0 + 1);
            } else {
                int cx0 = wrap_coord(x0, (int)ts->w, ts->wrs), cx1 = wrap_coord(x0 + 1, (int)ts->w, ts->wrs);
                int cy0 = wrap_coord(y0, (int)ts->h, ts->wrt), cy1 = wrap_coord(y0 + 1, (int)ts->h, ts->wrt);
                b00 = tex_a8_any(ts, cx0, cy0);
                b10 = tex_a8_any(ts, cx1, cy0);
                b01 = tex_a8_any(ts, cx0, cy1);
                b11 = tex_a8_any(ts, cx1, cy1);
            }
            a = ((b00 * (1.0f - ax) + b10 * ax) * (1.0f - ay) +
                 (b01 * (1.0f - ax) + b11 * ax) * ay) * INV255;
        }
        for (k = 0; k < 4; k++) {
            uint8_t swk = ts->sw[k];
            out[k] = (swk == 3) ? a : (swk == A3XX_TEX_ONE ? 1.0f : 0.0f);
        }
        return 0;
    }

    /* Generic fallback (tiled, sRGB, 565/4444/5551/L8/L8A8/FP16/etc.) */
    float res[4];
    if (!ts->linear) {
        int x = wrap_coord((int)floorf(u), (int)ts->w, ts->wrs);
        int y = wrap_coord((int)floorf(v), (int)ts->h, ts->wrt);
        tex_texel_generic(ts, x, y, res);
    } else {
        float fx = u - 0.5f, fy = v - 0.5f;
        int x0 = (int)floorf(fx), y0 = (int)floorf(fy);
        float ax = fx - (float)x0, ay = fy - (float)y0, c00[4], c10[4], c01[4], c11[4];
        tex_texel_generic(ts, wrap_coord(x0, (int)ts->w, ts->wrs), wrap_coord(y0, (int)ts->h, ts->wrt), c00);
        tex_texel_generic(ts, wrap_coord(x0 + 1, (int)ts->w, ts->wrs), wrap_coord(y0, (int)ts->h, ts->wrt), c10);
        tex_texel_generic(ts, wrap_coord(x0, (int)ts->w, ts->wrs), wrap_coord(y0 + 1, (int)ts->h, ts->wrt), c01);
        tex_texel_generic(ts, wrap_coord(x0 + 1, (int)ts->w, ts->wrs), wrap_coord(y0 + 1, (int)ts->h, ts->wrt), c11);
        for (k = 0; k < 4; k++) {
            res[k] = (c00[k] * (1.0f - ax) + c10[k] * ax) * (1.0f - ay) +
                     (c01[k] * (1.0f - ax) + c11[k] * ax) * ay;
        }
    }
    if (ts->srgb) { for (k = 0; k < 3; k++) { res[k] = srgb2lin(res[k]); } }
    for (k = 0; k < 4; k++) {
        out[k] = ts->sw[k] < 4 ? res[ts->sw[k]] : (ts->sw[k] == A3XX_TEX_ONE ? 1.0f : 0.0f);
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* Vertex fetch + vertex shader                                        */
/* ------------------------------------------------------------------ */

typedef struct GVtx { float pos[4]; float var[NVAR]; } GVtx;

static uint32_t a3_shader_code(int block, uint32_t objoff_reg, uint32_t ctrl0_reg, uint32_t start_reg,
                               uint32_t length_reg, const uint32_t **code)
{
    uint32_t off = FLDV(a3->reg[objoff_reg], SP_VS_OBJ_OFFSET_REG_SHADEROBJOFFSET);
    uint32_t len = (a3->reg[length_reg] & 0x1ff);
    /* SP_VS/FS_OBJ_START_REG low 5 bits (0x1f) are BURSTLEN; shader VA is 32-byte aligned */
    uint32_t va = a3->reg[start_reg] & ~0x1fu;
    bool is_cache = !(a3->reg[ctrl0_reg] & A3XX_SP_VS_CTRL_REG0_INSTRBUFFERMODE__MASK);
    static uint32_t cbuf[2][4096];
    hwaddr pa;

    if (va && (is_cache || a3_xlate(va, &pa))) {
        uint32_t n = (len ? len : 64) * 8;
        if (n > 4096) { n = 4096; }
        (g_rd_tag="shader",vm_rd)(va, cbuf[block == 6], n * 4);
        *code = cbuf[block == 6];
        return n / 2;
    }
    *code = &a3->state[block][0][off * 8];
    return (off * 4 < 512) ? (512 - off * 4) : 0;
}

static inline int fmt_ncomp(int f)
{
    return (f & 3) + 1 > 4 ? 4 : (f & 3) + 1;
}

static void fetch_attr(uint32_t fmt, uint32_t swap, bool is_int, const uint8_t *p, uint32_t out[4])
{
    int n = fmt_ncomp(fmt), k;
    float f[4] = { 0, 0, 0, 1 };
    if (is_int) {
        out[0] = out[1] = out[2] = 0; out[3] = 1;
        if (fmt >= VFMT_16_SINT && fmt <= VFMT_16_16_16_16_SINT) {
            for (k = 0; k < n; k++) { int16_t u; memcpy(&u, p + 2 * k, 2); out[k] = (uint32_t)(int32_t)u; }
        } else if (fmt >= VFMT_16_UINT && fmt <= VFMT_16_16_16_16_UINT) {
            for (k = 0; k < n; k++) { uint16_t u; memcpy(&u, p + 2 * k, 2); out[k] = u; }
        } else if (fmt >= VFMT_32_UINT && fmt <= VFMT_32_32_32_32_UINT) {
            for (k = 0; k < n; k++) { uint32_t u; memcpy(&u, p + 4 * k, 4); out[k] = u; }
        } else if (fmt >= VFMT_32_SINT && fmt <= VFMT_32_32_32_32_SINT) {
            for (k = 0; k < n; k++) { int32_t u; memcpy(&u, p + 4 * k, 4); out[k] = (uint32_t)u; }
        } else if (fmt >= VFMT_8_UINT && fmt <= VFMT_8_8_8_8_UINT) {
            for (k = 0; k < n; k++) { out[k] = p[k]; }
        } else if (fmt >= VFMT_8_SINT && fmt <= VFMT_8_8_8_8_SINT) {
            for (k = 0; k < n; k++) { out[k] = (uint32_t)(int32_t)(int8_t)p[k]; }
        }
        return;
    }
    if (fmt <= VFMT_32_32_32_32_FLOAT) {
        for (k = 0; k < n; k++) { uint32_t u; memcpy(&u, p + 4 * k, 4); f[k] = u2f(u); }
    } else if (fmt <= VFMT_16_16_16_16_FLOAT) {
        for (k = 0; k < n; k++) { uint16_t u; memcpy(&u, p + 2 * k, 2); f[k] = h2f(u); }
    } else if (fmt <= VFMT_32_32_32_32_FIXED) {
        for (k = 0; k < n; k++) { int32_t u; memcpy(&u, p + 4 * k, 4); f[k] = u / 65536.f; }
    } else if (fmt >= VFMT_16_SINT && fmt <= VFMT_16_16_16_16_SINT) {
        for (k = 0; k < n; k++) { int16_t u; memcpy(&u, p + 2 * k, 2); f[k] = u; }
    } else if (fmt >= VFMT_16_UINT && fmt <= VFMT_16_16_16_16_UINT) {
        for (k = 0; k < n; k++) { uint16_t u; memcpy(&u, p + 2 * k, 2); f[k] = u; }
    } else if (fmt >= VFMT_16_SNORM && fmt <= VFMT_16_16_16_16_SNORM) {
        for (k = 0; k < n; k++) { int16_t u; memcpy(&u, p + 2 * k, 2); f[k] = fmaxf(u / 32767.f, -1.f); }
    } else if (fmt >= VFMT_16_UNORM && fmt <= VFMT_16_16_16_16_UNORM) {
        for (k = 0; k < n; k++) { uint16_t u; memcpy(&u, p + 2 * k, 2); f[k] = u / 65535.f; }
    } else if (fmt >= VFMT_32_UINT && fmt <= VFMT_32_32_32_32_UINT) {
        for (k = 0; k < n; k++) { uint32_t u; memcpy(&u, p + 4 * k, 4); f[k] = (float)u; }
    } else if (fmt >= VFMT_32_SINT && fmt <= VFMT_32_32_32_32_SINT) {
        for (k = 0; k < n; k++) { int32_t u; memcpy(&u, p + 4 * k, 4); f[k] = (float)u; }
    } else if (fmt >= VFMT_8_UINT && fmt <= VFMT_8_8_8_8_UINT) {
        for (k = 0; k < n; k++) { f[k] = p[k]; }
    } else if (fmt >= VFMT_8_UNORM && fmt <= VFMT_8_8_8_8_UNORM) {
        for (k = 0; k < n; k++) { f[k] = p[k] * INV255; }
    } else if (fmt >= VFMT_8_SINT && fmt <= VFMT_8_8_8_8_SINT) {
        for (k = 0; k < n; k++) { f[k] = (int8_t)p[k]; }
    } else if (fmt >= VFMT_8_SNORM && fmt <= VFMT_8_8_8_8_SNORM) {
        for (k = 0; k < n; k++) { f[k] = fmaxf((int8_t)p[k] / 127.f, -1.f); }
    }
    if (swap != WZYX) { apply_swap_read(swap, f); }
    for (k = 0; k < 4; k++) { out[k] = f2u(f[k]); }
}

typedef struct VsCtx {
    const Ir3Prog *prog;
    const uint32_t *code;
    uint32_t ncode;
    uint32_t nfetch, ndec, posreg, idx_off, regid4vtx;
    bool has_regid4vtx;
    struct { uint32_t f1, stride, fsz; bool instanced; } fetch[16];
    struct { uint32_t fmt, regid, wm, swap, shift; bool is_int; } dec[16];
    struct { uint32_t regid, cm, loc; } vout[16];
    uint32_t nvout;
    uint32_t clear_r, clear_h;
} VsCtx;

static void vs_prepare(VsCtx *vc)
{
    uint32_t i;
    vc->ncode = a3_shader_code(4, REG_A3XX_SP_VS_OBJ_OFFSET_REG, REG_A3XX_SP_VS_CTRL_REG0,
                               REG_A3XX_SP_VS_OBJ_START_REG, REG_A3XX_SP_VS_LENGTH_REG, &vc->code);
    vc->prog = ir3_compile(vc->code, vc->ncode);
    vc->nfetch = MIN(FLD(REG_A3XX_VFD_CONTROL_0, VFD_CONTROL_0_STRMFETCHINSTRCNT), 16u);
    vc->ndec = MIN(FLD(REG_A3XX_VFD_CONTROL_0, VFD_CONTROL_0_STRMDECINSTRCNT), 16u);
    vc->posreg = FLDV(a3->reg[REG_A3XX_SP_VS_PARAM_REG], SP_VS_PARAM_REG_POSREGID);
    vc->idx_off = a3->reg[REG_A3XX_VFD_INDEX_OFFSET];
    vc->has_regid4vtx = (a3->reg[REG_A3XX_VFD_CONTROL_1] & A3XX_VFD_CONTROL_1_REGID4VTX__MASK) != 0;
    vc->regid4vtx = FLD(REG_A3XX_VFD_CONTROL_1, VFD_CONTROL_1_REGID4VTX);
    vc->clear_r = MAX(vc->prog->max_r, vc->posreg + 4);
    vc->clear_h = vc->prog->max_h;

    for (i = 0; i < vc->nfetch; i++) {
        uint32_t f0 = a3->reg[REG_A3XX_VFD_FETCH_INSTR_0(i)];
        vc->fetch[i].f1 = a3->reg[REG_A3XX_VFD_FETCH_INSTR_1(i)];
        vc->fetch[i].stride = FLDV(f0, VFD_FETCH_INSTR_0_BUFSTRIDE);
        vc->fetch[i].fsz = FLDV(f0, VFD_FETCH_INSTR_0_FETCHSIZE) + 1;
        vc->fetch[i].instanced = (f0 & A3XX_VFD_FETCH_INSTR_0_INSTANCED) != 0;
    }
    for (i = 0; i < vc->ndec; i++) {
        uint32_t dc = a3->reg[REG_A3XX_VFD_DECODE_INSTR(i)];
        vc->dec[i].fmt = FLDV(dc, VFD_DECODE_INSTR_FORMAT);
        vc->dec[i].regid = FLDV(dc, VFD_DECODE_INSTR_REGID);
        vc->dec[i].wm = FLDV(dc, VFD_DECODE_INSTR_WRITEMASK);
        vc->dec[i].swap = FLDV(dc, VFD_DECODE_INSTR_SWAP);
        vc->dec[i].shift = FLDV(dc, VFD_DECODE_INSTR_SHIFTCNT);
        vc->dec[i].is_int = (dc & A3XX_VFD_DECODE_INSTR_INT) != 0;
        if (vc->dec[i].regid + 4 > vc->clear_r) { vc->clear_r = vc->dec[i].regid + 4; }
    }
    vc->nvout = 0;
    for (i = 0; i < 16; i++) {
        uint32_t outr = a3->reg[REG_A3XX_SP_VS_OUT_REG(i / 2)];
        uint32_t cm = (i & 1) ? FLDV(outr, SP_VS_OUT_REG_B_COMPMASK) : FLDV(outr, SP_VS_OUT_REG_A_COMPMASK);
        if (!cm) { continue; }
        uint32_t regid = (i & 1) ? FLDV(outr, SP_VS_OUT_REG_B_REGID) : FLDV(outr, SP_VS_OUT_REG_A_REGID);
        uint32_t vr = a3->reg[REG_A3XX_SP_VS_VPC_DST_REG(i / 4)];
        vc->vout[vc->nvout].regid = regid;
        vc->vout[vc->nvout].cm = cm;
        vc->vout[vc->nvout].loc = (vr >> (8 * (i & 3))) & 0x7f;
        vc->nvout++;
        if (regid + 4 > vc->clear_r) { vc->clear_r = regid + 4; }
    }
    if (vc->clear_r > 272) { vc->clear_r = 272; }
    if (vc->clear_h > 272) { vc->clear_h = 272; }
}

static void run_vs_fast(const VsCtx *vc, Sh *s, uint32_t vindex, GVtx *vt)
{
    uint32_t vtx_id = vindex + vc->idx_off;
    uint8_t fifo[512];
    uint32_t fifo_len = 0, fifo_pos = 0, i, k;

    memset(s->r, 0, vc->clear_r * 4);
    memset(s->h, 0, vc->clear_h * 4);
    s->p[0] = s->p[1] = s->p[2] = s->p[3] = false;
    s->a0 = 0; s->kill = false; s->tr = false; s->sam_override = false;

    for (i = 0; i < vc->nfetch; i++) {
        uint32_t fsz = vc->fetch[i].fsz;
        uint32_t idx = vc->fetch[i].instanced ? 0 : vtx_id;
        if (fifo_len + fsz <= sizeof(fifo)) {
            if (vc->fetch[i].f1) {
                (g_rd_tag="vertex",vm_rd)(vc->fetch[i].f1 + idx * vc->fetch[i].stride, fifo + fifo_len, fsz);
            } else {
                memset(fifo + fifo_len, 0, fsz);
            }
            fifo_len += fsz;
        }
    }
    for (i = 0; i < vc->ndec; i++) {
        uint32_t attr[4];
        if (fifo_pos < sizeof(fifo) - 16) {
            fetch_attr(vc->dec[i].fmt, vc->dec[i].swap, vc->dec[i].is_int, fifo + fifo_pos, attr);
        } else {
            attr[0] = attr[1] = attr[2] = 0; attr[3] = vc->dec[i].is_int ? 1 : f2u(1.0f);
        }
        fifo_pos += vc->dec[i].shift;
        for (k = 0; k < 4; k++) {
            if (vc->dec[i].wm & (1u << k)) { s->r[vc->dec[i].regid + k] = attr[k]; }
        }
    }
    if (vc->has_regid4vtx && vc->regid4vtx < 250) { s->r[vc->regid4vtx] = vtx_id; }

    sh_run_prog(s, vc->prog);

    for (k = 0; k < 4; k++) { vt->pos[k] = u2f(s->r[vc->posreg + k]); }
    memset(vt->var, 0, sizeof(vt->var));
    for (i = 0; i < vc->nvout; i++) {
        uint32_t cm = vc->vout[i].cm, regid = vc->vout[i].regid, loc = vc->vout[i].loc, n = 0;
        for (k = 0; k < 4; k++) {
            if (cm & (1u << k)) {
                if (loc + n < NVAR) { vt->var[loc + n] = u2f(s->r[regid + k]); }
                n++;
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Render backend                                                      */
/* ------------------------------------------------------------------ */

typedef struct Surf {
    bool gmem;
    uint32_t base;          /* gmem byte offset or GPU VA */
    uint32_t pitch;         /* bytes */
    int fmt, cpp, swap;
    bool tiled;             /* TILE_4X4: 4x4 texel micro tiles, pitch = bytes per row of tiles */
} Surf;

static inline int fmt_cpp(int f)
{
    switch (f) {
    case RB_R8G8B8A8_UNORM: case RB_R8G8B8A8_SNORM: case RB_R10G10B10A2_UNORM: case RB_R32_FLOAT: return 4;
    case RB_R5G6B5_UNORM: case RB_R5G5B5A1_UNORM: case RB_R4G4B4A4_UNORM: case RB_R8G8_UNORM: return 2;
    case RB_A8_UNORM: case RB_R8_UNORM: return 1;
    case RB_R8G8B8_UNORM: return 3;
    default: return 4;
    }
}

static inline int64_t surf_off(const Surf *sf, int x, int y)
{
    if (unlikely(sf->tiled && !sf->gmem)) {
        return (int64_t)sf->base + (int64_t)(y >> 2) * sf->pitch + (int64_t)(x >> 2) * 16 * sf->cpp
               + (int64_t)(((y & 3) * 4) + (x & 3)) * sf->cpp;
    }
    return (int64_t)sf->base + (int64_t)y * sf->pitch + (int64_t)x * sf->cpp;
}

static void px_read(const Surf *sf, int x, int y, float c[4])
{
    uint8_t b[4] = { 0 };
    int64_t o64 = surf_off(sf, x, y);
    uint32_t off = (uint32_t)o64;
    c[0] = c[1] = c[2] = 0; c[3] = 1;
    if (o64 < 0 || x < 0 || y < 0) { return; }
    if (sf->gmem) { if (o64 + sf->cpp <= GMEM_SIZE) { memcpy(b, a3_gmem + off, sf->cpp); } else { return; } }
    else { (g_rd_tag="rt-readback",vm_rd)(off, b, sf->cpp); }
    switch (sf->fmt) {
    case RB_R5G6B5_UNORM: { uint16_t v = b[0] | (b[1] << 8);
        c[0] = (v & 31) * (1.0f / 31.f); c[1] = ((v >> 5) & 63) * (1.0f / 63.f); c[2] = (v >> 11) * (1.0f / 31.f); c[3] = 1; break; }
    case RB_R4G4B4A4_UNORM: { uint16_t v = b[0] | (b[1] << 8);
        c[0] = (v & 15) * (1.0f / 15.f); c[1] = ((v >> 4) & 15) * (1.0f / 15.f); c[2] = ((v >> 8) & 15) * (1.0f / 15.f); c[3] = (v >> 12) * (1.0f / 15.f); break; }
    case RB_R5G5B5A1_UNORM: { uint16_t v = b[0] | (b[1] << 8);
        c[0] = (v & 31) * (1.0f / 31.f); c[1] = ((v >> 5) & 31) * (1.0f / 31.f); c[2] = ((v >> 10) & 31) * (1.0f / 31.f); c[3] = (v >> 15) & 1; break; }
    case RB_A8_UNORM: c[0] = c[1] = c[2] = 0; c[3] = b[0] * INV255; break;
    case RB_R8_UNORM: c[0] = b[0] * INV255; c[1] = c[2] = 0; c[3] = 1; break;
    case RB_R8G8_UNORM: c[0] = b[0] * INV255; c[1] = b[1] * INV255; c[2] = 0; c[3] = 1; break;
    case RB_R8G8B8_UNORM: c[0] = b[0] * INV255; c[1] = b[1] * INV255; c[2] = b[2] * INV255; c[3] = 1; break;
    default: c[0] = b[0] * INV255; c[1] = b[1] * INV255; c[2] = b[2] * INV255; c[3] = b[3] * INV255; break;
    }
    if (sf->cpp >= 2 && sf->swap != WZYX) {
        apply_swap_read(sf->swap, c);
    }
}

static inline uint8_t q8(float v) { v = v < 0 ? 0 : (v > 1 ? 1 : v); return (uint8_t)(v * 255.0f + 0.5f); }
static inline uint8_t div255_round(uint32_t x) { uint32_t t = x + 128; return (uint8_t)((t + (t >> 8)) >> 8); }

static void px_write(const Surf *sf, int x, int y, const float cin[4], uint32_t mask)
{
    uint8_t b[4] = { 0 };
    int64_t o64 = surf_off(sf, x, y);
    uint32_t off = (uint32_t)o64;
    float c[4] = { cin[0], cin[1], cin[2], cin[3] };
    float old[4];
    int k;
    if (o64 < 0 || x < 0 || y < 0) { return; }
    if (mask != 0xf) { px_read(sf, x, y, old); for (k = 0; k < 4; k++) { if (!(mask & (1u << k))) { c[k] = old[k]; } } }
    if (sf->cpp >= 2 && sf->swap != WZYX) {
        apply_swap_write(sf->swap, c);
    }
    switch (sf->fmt) {
    case RB_R5G6B5_UNORM: {
        uint16_t v = (uint16_t)((uint32_t)(q8(c[0]) >> 3) | ((uint32_t)(q8(c[1]) >> 2) << 5) | ((uint32_t)(q8(c[2]) >> 3) << 11));
        b[0] = v & 0xff; b[1] = v >> 8; break; }
    case RB_R4G4B4A4_UNORM: {
        uint16_t v = (uint16_t)((q8(c[0]) >> 4) | ((q8(c[1]) >> 4) << 4) | ((q8(c[2]) >> 4) << 8) | ((q8(c[3]) >> 4) << 12));
        b[0] = v & 0xff; b[1] = v >> 8; break; }
    case RB_R5G5B5A1_UNORM: {
        uint16_t v = (uint16_t)((q8(c[0]) >> 3) | ((q8(c[1]) >> 3) << 5) | ((q8(c[2]) >> 3) << 10) | ((c[3] >= 0.5f ? 1u : 0u) << 15));
        b[0] = v & 0xff; b[1] = v >> 8; break; }
    case RB_A8_UNORM: b[0] = q8(c[3]); break;
    case RB_R8_UNORM: b[0] = q8(c[0]); break;
    case RB_R8G8_UNORM: b[0] = q8(c[0]); b[1] = q8(c[1]); break;
    case RB_R8G8B8_UNORM: b[0] = q8(c[0]); b[1] = q8(c[1]); b[2] = q8(c[2]); break;
    default: b[0] = q8(c[0]); b[1] = q8(c[1]); b[2] = q8(c[2]); b[3] = q8(c[3]); break;
    }
    if (sf->gmem) { if (o64 + sf->cpp <= GMEM_SIZE) { memcpy(a3_gmem + off, b, sf->cpp); } }
    else { vm_wr(off, b, sf->cpp); }
}

static float bf(int f, const float s[4], const float d[4], const float k[4], int comp, bool alpha)
{
    switch (f) {
    case FACTOR_ZERO: return 0; case FACTOR_ONE: return 1;
    case FACTOR_SRC_COLOR: return s[comp]; case FACTOR_ONE_MINUS_SRC_COLOR: return 1 - s[comp];
    case FACTOR_SRC_ALPHA: return s[3]; case FACTOR_ONE_MINUS_SRC_ALPHA: return 1 - s[3];
    case FACTOR_DST_COLOR: return d[comp]; case FACTOR_ONE_MINUS_DST_COLOR: return 1 - d[comp];
    case FACTOR_DST_ALPHA: return d[3]; case FACTOR_ONE_MINUS_DST_ALPHA: return 1 - d[3];
    case FACTOR_CONSTANT_COLOR: return k[comp]; case FACTOR_ONE_MINUS_CONSTANT_COLOR: return 1 - k[comp];
    case FACTOR_CONSTANT_ALPHA: return k[3]; case FACTOR_ONE_MINUS_CONSTANT_ALPHA: return 1 - k[3];
    case FACTOR_SRC_ALPHA_SATURATE: return alpha ? 1 : fminf(s[3], 1 - d[3]);
    default: return 1;
    }
}

static float bop(int op, float s, float d)
{
    switch (op) {
    case BLEND_DST_PLUS_SRC: return s + d; case BLEND_SRC_MINUS_DST: return s - d;
    case BLEND_DST_MINUS_SRC: return d - s; case BLEND_MIN_DST_SRC: return fminf(s, d);
    default: return fmaxf(s, d);
    }
}

enum {
    BLEND_FAST_GENERIC = 0,
    BLEND_FAST_NONE = 1,
    BLEND_FAST_PREMUL_OVER = 2,     /* ONE, 1-SA, PLUS (RGB & A) */
    BLEND_FAST_SRC_OVER_AONE = 3,   /* RGB: SA, 1-SA, PLUS; A: ONE, 1-SA, PLUS */
    BLEND_FAST_SRC_OVER_ASA = 4,    /* RGB: SA, 1-SA, PLUS; A: SA, 1-SA, PLUS */
};

typedef struct DrawCtx {
    Surf color;
    bool have_color;
    bool fast_gmem_rgba;
    uint8_t blend_fast;
    uint8_t r_off, g_off, b_off, a_off;
    int tile_ox, tile_oy, bin_w, bin_h;
    int sx0, sy0, sx1, sy1;
    bool blend, ztest, zwrite;
    int zfunc;
    uint32_t cmask;
    int bsrc, bdst, bop, asrc, adst, aop;
    float bconst[4];
    uint32_t depth_base, depth_pitch, depth_fmt;
    bool stencil_en, stencil_bf, stencil_ro;
    uint32_t stencil_base, stencil_pitch;
    int sfunc[2], sfail[2], szpass[2], szfail[2];
    uint8_t sref[2], smask[2], swmask[2];
    Sh *fs;
    const Ir3Prog *fs_prog;
    uint32_t fs_clear_r, fs_clear_h;
    bool fs_const_color;
    bool fs_fast_vary_color;
    bool fs_fast_tex;
    bool fs_fast_pw;            /* single-texel pointwise shader memoized via LUT */
    bool pw_zero_noop;          /* pw_zero_val == 0 and blend skips transparent */
    uint32_t pw_zero_val;
    bool fs_no_kill;
    const A3TexSlot *fast_tex_slot;
    uint8_t fast_tex_mul_mode;  /* 0=none, 1=scalar u8, 2=rgba u8, 3=per-tri varying scalar */
    uint8_t fast_tex_mul[4];
    uint8_t const_rgba[4];
    uint32_t fs_mrt_reg;
    uint32_t fs_mrt_rid;
    bool fs_half;
    uint32_t fragcoord_reg;
    uint32_t pos_regid;
    bool cull_front, cull_back, front_cw;
} DrawCtx;

static inline bool zcmp(int f, float z, float old)
{
    switch (f) {
    case FUNC_NEVER: return false; case FUNC_LESS: return z < old; case FUNC_EQUAL: return z == old;
    case FUNC_LEQUAL: return z <= old; case FUNC_GREATER: return z > old;
    case FUNC_NOTEQUAL: return z != old; case FUNC_GEQUAL: return z >= old; default: return true;
    }
}

static inline bool scmp(int f, uint8_t ref, uint8_t val)
{
    switch (f) {
    case FUNC_NEVER: return false; case FUNC_LESS: return ref < val; case FUNC_EQUAL: return ref == val;
    case FUNC_LEQUAL: return ref <= val; case FUNC_GREATER: return ref > val;
    case FUNC_NOTEQUAL: return ref != val; case FUNC_GEQUAL: return ref >= val; default: return true;
    }
}

static inline uint8_t sop(int op, uint8_t val, uint8_t ref)
{
    switch (op) {
    case STENCIL_ZERO: return 0;
    case STENCIL_REPLACE: return ref;
    case STENCIL_INCR_CLAMP: return val < 255 ? val + 1 : 255;
    case STENCIL_DECR_CLAMP: return val > 0 ? val - 1 : 0;
    case STENCIL_INVERT: return ~val;
    case STENCIL_INCR_WRAP: return (uint8_t)(val + 1);
    case STENCIL_DECR_WRAP: return (uint8_t)(val - 1);
    default: return val;
    }
}

static inline uint8_t stencil_read(const DrawCtx *dc, int lx, int ly)
{
    if (dc->stencil_pitch) {
        uint32_t off = dc->stencil_base + ly * dc->stencil_pitch + lx;
        return off < GMEM_SIZE ? a3_gmem[off] : 0;
    }
    if (dc->depth_pitch && dc->depth_fmt == DEPTHX_24_8) {
        uint32_t off = dc->depth_base + ly * dc->depth_pitch + lx * 4;
        return (off + 4 <= GMEM_SIZE) ? a3_gmem[off + 3] : 0;
    }
    return 0;
}

static inline void stencil_write(const DrawCtx *dc, int lx, int ly, uint8_t newv, uint8_t wmask)
{
    if (!wmask) { return; }
    if (dc->stencil_pitch) {
        uint32_t off = dc->stencil_base + ly * dc->stencil_pitch + lx;
        if (off < GMEM_SIZE) { a3_gmem[off] = (a3_gmem[off] & ~wmask) | (newv & wmask); }
    } else if (dc->depth_pitch && dc->depth_fmt == DEPTHX_24_8) {
        uint32_t off = dc->depth_base + ly * dc->depth_pitch + lx * 4;
        if (off + 4 <= GMEM_SIZE) { a3_gmem[off + 3] = (a3_gmem[off + 3] & ~wmask) | (newv & wmask); }
    }
}

static inline float depth_read(const DrawCtx *dc, int lx, int ly)
{
    if (!dc->depth_pitch) { return 1.0f; }
    if (dc->depth_fmt == DEPTHX_16) {
        uint32_t off = dc->depth_base + ly * dc->depth_pitch + lx * 2;
        if (off + 2 <= GMEM_SIZE) {
            uint16_t v; memcpy(&v, a3_gmem + off, 2); return v * (1.0f / 65535.0f);
        }
    } else if (dc->depth_fmt == DEPTHX_24_8) {
        uint32_t off = dc->depth_base + ly * dc->depth_pitch + lx * 4;
        if (off + 4 <= GMEM_SIZE) {
            uint32_t v; memcpy(&v, a3_gmem + off, 4); return (v & 0xffffffu) * (1.0f / 16777215.0f);
        }
    } else {
        uint32_t off = dc->depth_base + ly * dc->depth_pitch + lx * 4;
        if (off + 4 <= GMEM_SIZE) {
            float v; memcpy(&v, a3_gmem + off, 4); return v;
        }
    }
    return 1.0f;
}

static inline void depth_write(const DrawCtx *dc, int lx, int ly, float z)
{
    float zc = z < 0.0f ? 0.0f : (z > 1.0f ? 1.0f : z);
    if (!dc->depth_pitch) { return; }
    if (dc->depth_fmt == DEPTHX_16) {
        uint32_t off = dc->depth_base + ly * dc->depth_pitch + lx * 2;
        if (off + 2 <= GMEM_SIZE) {
            uint16_t v = (uint16_t)(zc * 65535.0f + 0.5f); memcpy(a3_gmem + off, &v, 2);
        }
    } else if (dc->depth_fmt == DEPTHX_24_8) {
        uint32_t off = dc->depth_base + ly * dc->depth_pitch + lx * 4;
        if (off + 4 <= GMEM_SIZE) {
            uint32_t old; memcpy(&old, a3_gmem + off, 4);
            uint32_t zv = (uint32_t)((double)zc * 16777215.0 + 0.5);
            if (zv > 0xffffffu) { zv = 0xffffffu; }
            uint32_t v = (old & 0xff000000u) | zv;
            memcpy(a3_gmem + off, &v, 4);
        }
    } else {
        uint32_t off = dc->depth_base + ly * dc->depth_pitch + lx * 4;
        if (off + 4 <= GMEM_SIZE) { memcpy(a3_gmem + off, &z, 4); }
    }
}

static inline bool zcmp_u32(int f, uint32_t z, uint32_t old)
{
    switch (f) {
    case FUNC_NEVER: return false; case FUNC_LESS: return z < old; case FUNC_EQUAL: return z == old;
    case FUNC_LEQUAL: return z <= old; case FUNC_GREATER: return z > old;
    case FUNC_NOTEQUAL: return z != old; case FUNC_GEQUAL: return z >= old; default: return true;
    }
}

static inline bool zs_test_update(const DrawCtx *dc, int lx, int ly, float z, int sf,
                                  bool fast_d24s8, uint32_t zv24)
{
    if (likely(fast_d24s8)) {
        uint32_t off = dc->depth_base + (uint32_t)ly * dc->depth_pitch + ((uint32_t)lx << 2);
        if (unlikely(off + 4 > GMEM_SIZE)) { return true; }
        uint32_t *zp = (uint32_t *)(a3_gmem + off);
        uint32_t dval = *zp;
        if (dc->stencil_en) {
            uint8_t sv = (uint8_t)(dval >> 24);
            if (!scmp(dc->sfunc[0], dc->sref[0] & dc->smask[0], sv & dc->smask[0])) {
                return false;
            }
        }
        if (dc->ztest) {
            if (!zcmp_u32(dc->zfunc, zv24, dval & 0xffffffu)) {
                return false;
            }
        }
        if (dc->zwrite) {
            *zp = (dval & 0xff000000u) | zv24;
        }
        return true;
    }
    if (dc->stencil_en) {
        uint8_t sv = stencil_read(dc, lx, ly);
        if (!scmp(dc->sfunc[sf], dc->sref[sf] & dc->smask[sf], sv & dc->smask[sf])) {
            if (dc->sfail[sf] != STENCIL_KEEP) {
                stencil_write(dc, lx, ly, sop(dc->sfail[sf], sv, dc->sref[sf]), dc->swmask[sf]);
            }
            return false;
        }
    }
    if (dc->ztest && dc->depth_pitch) {
        float old = depth_read(dc, lx, ly);
        if (!zcmp(dc->zfunc, z, old)) {
            if (dc->stencil_en && dc->szfail[sf] != STENCIL_KEEP) {
                uint8_t sv = stencil_read(dc, lx, ly);
                stencil_write(dc, lx, ly, sop(dc->szfail[sf], sv, dc->sref[sf]), dc->swmask[sf]);
            }
            return false;
        }
    }
    if (dc->stencil_en && dc->szpass[sf] != STENCIL_KEEP) {
        uint8_t sv = stencil_read(dc, lx, ly);
        stencil_write(dc, lx, ly, sop(dc->szpass[sf], sv, dc->sref[sf]), dc->swmask[sf]);
    }
    if (dc->zwrite && dc->depth_pitch) {
        depth_write(dc, lx, ly, z);
    }
    return true;
}

#define PW_LUT_SIZE 4096
#define PW_LUT_MASK (PW_LUT_SIZE - 1)
typedef struct PwEnt { uint32_t gen, key, val; } PwEnt;
static PwEnt g_pw_lut[PW_LUT_SIZE];
static uint32_t g_pw_a8_gen[256], g_pw_a8_val[256];
static uint32_t g_pw_gen = 1;

static inline uint32_t pw_eval_rgba(DrawCtx *dc, uint8_t sr, uint8_t sg, uint8_t sb, uint8_t sa)
{
    Sh *s = dc->fs;
    memset(s->r, 0, dc->fs_clear_r * 4);
    memset(s->h, 0, dc->fs_clear_h * 4);
    s->p[0] = s->p[1] = s->p[2] = s->p[3] = false;
    s->kill = false; s->a0 = 0; s->tr = false;
    s->sam_override = true;
    s->sam_override_val[0] = sr * INV255;
    s->sam_override_val[1] = sg * INV255;
    s->sam_override_val[2] = sb * INV255;
    s->sam_override_val[3] = sa * INV255;
    sh_run_prog(s, dc->fs_prog);
    s->sam_override = false;
    const uint32_t *outregs = dc->fs_half ? (s->h + dc->fs_mrt_rid) : (s->r + dc->fs_mrt_rid);
    return (uint32_t)q8(u2f(outregs[0])) | ((uint32_t)q8(u2f(outregs[1])) << 8) |
           ((uint32_t)q8(u2f(outregs[2])) << 16) | ((uint32_t)q8(u2f(outregs[3])) << 24);
}

static inline uint32_t pw_eval_a8(DrawCtx *dc, const A3TexSlot *ts, uint8_t a8)
{
    Sh *s = dc->fs;
    float af = a8 * INV255;
    int k;
    memset(s->r, 0, dc->fs_clear_r * 4);
    memset(s->h, 0, dc->fs_clear_h * 4);
    s->p[0] = s->p[1] = s->p[2] = s->p[3] = false;
    s->kill = false; s->a0 = 0; s->tr = false;
    s->sam_override = true;
    for (k = 0; k < 4; k++) {
        uint8_t swk = ts->sw[k];
        s->sam_override_val[k] = (swk == 3) ? af : (swk == A3XX_TEX_ONE ? 1.0f : 0.0f);
    }
    sh_run_prog(s, dc->fs_prog);
    s->sam_override = false;
    const uint32_t *outregs = dc->fs_half ? (s->h + dc->fs_mrt_rid) : (s->r + dc->fs_mrt_rid);
    return (uint32_t)q8(u2f(outregs[0])) | ((uint32_t)q8(u2f(outregs[1])) << 8) |
           ((uint32_t)q8(u2f(outregs[2])) << 16) | ((uint32_t)q8(u2f(outregs[3])) << 24);
}

static inline uint32_t pw_lookup_rgba(DrawCtx *dc, uint8_t sr, uint8_t sg, uint8_t sb, uint8_t sa)
{
    uint32_t key = (uint32_t)sr | ((uint32_t)sg << 8) | ((uint32_t)sb << 16) | ((uint32_t)sa << 24);
    if (key == 0) { return dc->pw_zero_val; }
    uint32_t slot = ((key * 2654435761u) >> 20) & PW_LUT_MASK;
    PwEnt *e = &g_pw_lut[slot];
    if (likely(e->gen == g_pw_gen && e->key == key)) { return e->val; }
    uint32_t val = pw_eval_rgba(dc, sr, sg, sb, sa);
    e->gen = g_pw_gen; e->key = key; e->val = val;
    return val;
}

static inline uint32_t pw_lookup_a8(DrawCtx *dc, const A3TexSlot *ts, uint8_t a8)
{
    if (likely(g_pw_a8_gen[a8] == g_pw_gen)) { return g_pw_a8_val[a8]; }
    uint32_t val = pw_eval_a8(dc, ts, a8);
    g_pw_a8_gen[a8] = g_pw_gen;
    g_pw_a8_val[a8] = val;
    return val;
}

static void prof_record_interp(const DrawCtx *dc, bool affine, uint64_t nfrags)
{
    uint32_t h = dc->fs_prog ? dc->fs_prog->hash : 0;
    int i;
    for (i = 0; i < g_prof_nsh; i++) {
        if (g_prof_sh[i].hash == h) {
            g_prof_sh[i].frags += nfrags;
            return;
        }
    }
    if (g_prof_nsh < 16) {
        ProfShStat *ps = &g_prof_sh[g_prof_nsh++];
        ps->hash = h;
        ps->ncode = dc->fs_prog ? dc->fs_prog->ncode : 0;
        ps->fast_kind = dc->fs_prog ? dc->fs_prog->fast_kind : 0;
        ps->blend_fast = dc->blend_fast;
        ps->flags = (dc->fast_gmem_rgba ? 1 : 0) | (dc->have_color ? 2 : 0) |
                    (dc->ztest ? 4 : 0) | (dc->zwrite ? 8 : 0) |
                    (dc->stencil_en ? 16 : 0) | (affine ? 32 : 0) |
                    (dc->fs_fast_tex ? 64 : 0);
        ps->frags = nfrags;
    }
}

static inline void blend_store_gmem_fast(const DrawCtx *dc, int lx, int ly, uint8_t sr, uint8_t sg, uint8_t sb, uint8_t sa)
{
    uint32_t off = dc->color.base + (uint32_t)ly * dc->color.pitch + (uint32_t)lx * 4;
    if (unlikely(off + 4 > GMEM_SIZE)) { return; }
    uint8_t *p = a3_gmem + off;
    uint32_t ro = dc->r_off, go = dc->g_off, bo = dc->b_off, ao = dc->a_off;

    switch (dc->blend_fast) {
    case BLEND_FAST_NONE:
        p[ro] = sr; p[go] = sg; p[bo] = sb; p[ao] = sa;
        return;
    case BLEND_FAST_PREMUL_OVER:
        if (sa == 255) {
            p[ro] = sr; p[go] = sg; p[bo] = sb; p[ao] = 255;
            return;
        }
        if (sa == 0 && (sr | sg | sb) == 0) { return; }
        {
            uint32_t inv = 255 - sa;
            uint32_t nr = sr + div255_round(p[ro] * inv);
            uint32_t ng = sg + div255_round(p[go] * inv);
            uint32_t nb = sb + div255_round(p[bo] * inv);
            uint32_t na = sa + div255_round(p[ao] * inv);
            p[ro] = nr > 255 ? 255 : (uint8_t)nr;
            p[go] = ng > 255 ? 255 : (uint8_t)ng;
            p[bo] = nb > 255 ? 255 : (uint8_t)nb;
            p[ao] = na > 255 ? 255 : (uint8_t)na;
        }
        return;
    case BLEND_FAST_SRC_OVER_AONE:
        if (sa == 0) { return; }
        if (sa == 255) {
            p[ro] = sr; p[go] = sg; p[bo] = sb; p[ao] = 255;
            return;
        }
        {
            uint32_t inv = 255 - sa;
            p[ro] = div255_round(sr * sa + p[ro] * inv);
            p[go] = div255_round(sg * sa + p[go] * inv);
            p[bo] = div255_round(sb * sa + p[bo] * inv);
            uint32_t na = sa + div255_round(p[ao] * inv);
            p[ao] = na > 255 ? 255 : (uint8_t)na;
        }
        return;
    case BLEND_FAST_SRC_OVER_ASA:
        if (sa == 0) { return; }
        if (sa == 255) {
            p[ro] = sr; p[go] = sg; p[bo] = sb; p[ao] = 255;
            return;
        }
        {
            uint32_t inv = 255 - sa;
            p[ro] = div255_round(sr * sa + p[ro] * inv);
            p[go] = div255_round(sg * sa + p[go] * inv);
            p[bo] = div255_round(sb * sa + p[bo] * inv);
            p[ao] = div255_round(sa * sa + p[ao] * inv);
        }
        return;
    default:
        return;
    }
}

static inline void emit_fragment(DrawCtx *dc, int x, int y, float z, float wcl, float b1, float b2, bool flat, bool is_front)
{
    int lx = x - dc->tile_ox, ly = y - dc->tile_oy;
    Sh *s = dc->fs;
    float col[4] = { 0, 0, 0, 1 }, d[4];
    uint32_t k;
    int sf = (!is_front && dc->stencil_bf) ? 1 : 0;
    bool early_zs = !dc->fs_prog || !dc->fs_prog->has_kill;

    if (unlikely(lx < 0 || ly < 0 || lx >= dc->bin_w || ly >= dc->bin_h)) { return; }

    /* Early stencil & depth test when shader cannot kill */
    if (early_zs) {
        if (unlikely(dc->stencil_en)) {
            uint8_t sv = stencil_read(dc, lx, ly);
            if (!scmp(dc->sfunc[sf], dc->sref[sf] & dc->smask[sf], sv & dc->smask[sf])) {
                stencil_write(dc, lx, ly, sop(dc->sfail[sf], sv, dc->sref[sf]), dc->swmask[sf]);
                if (unlikely(g_prof)) { g_prof_frags_earlyz++; }
                return;
            }
        }
        if (unlikely(dc->ztest && dc->depth_pitch)) {
            float old = depth_read(dc, lx, ly);
            if (!zcmp(dc->zfunc, z, old)) {
                if (dc->stencil_en) {
                    uint8_t sv = stencil_read(dc, lx, ly);
                    stencil_write(dc, lx, ly, sop(dc->szfail[sf], sv, dc->sref[sf]), dc->swmask[sf]);
                }
                if (unlikely(g_prof)) { g_prof_frags_earlyz++; }
                return;
            }
        }
    }

    if (likely(s && dc->fs_prog)) {
        memset(s->r, 0, dc->fs_clear_r * 4);
        memset(s->h, 0, dc->fs_clear_h * 4);
        s->p[0] = s->p[1] = s->p[2] = s->p[3] = false;
        s->kill = false; s->a0 = 0; s->bi = b1; s->bj = b2; s->flat = flat;
        s->tr = false; s->sam_override = false;
        s->r[dc->pos_regid] = f2u(b1); s->r[dc->pos_regid + 1] = f2u(b2);
        s->h[dc->pos_regid] = f2u(b1); s->h[dc->pos_regid + 1] = f2u(b2);
        if (unlikely(dc->fragcoord_reg < 250)) {
            s->r[dc->fragcoord_reg] = f2u(x + 0.5f); s->r[dc->fragcoord_reg + 1] = f2u(y + 0.5f);
            s->r[dc->fragcoord_reg + 2] = f2u(z); s->r[dc->fragcoord_reg + 3] = f2u(1.0f / wcl);
        }
        sh_run_prog(s, dc->fs_prog);
        if (unlikely(s->kill)) { return; }
        {
            const uint32_t *outregs = dc->fs_half ? (s->h + dc->fs_mrt_rid) : (s->r + dc->fs_mrt_rid);
            col[0] = u2f(outregs[0]); col[1] = u2f(outregs[1]);
            col[2] = u2f(outregs[2]); col[3] = u2f(outregs[3]);
        }
    }

    if (unlikely(!early_zs)) {
        if (dc->stencil_en) {
            uint8_t sv = stencil_read(dc, lx, ly);
            if (!scmp(dc->sfunc[sf], dc->sref[sf] & dc->smask[sf], sv & dc->smask[sf])) {
                stencil_write(dc, lx, ly, sop(dc->sfail[sf], sv, dc->sref[sf]), dc->swmask[sf]);
                return;
            }
        }
        if (dc->ztest && dc->depth_pitch) {
            float old = depth_read(dc, lx, ly);
            if (!zcmp(dc->zfunc, z, old)) {
                if (dc->stencil_en) {
                    uint8_t sv = stencil_read(dc, lx, ly);
                    stencil_write(dc, lx, ly, sop(dc->szfail[sf], sv, dc->sref[sf]), dc->swmask[sf]);
                }
                return;
            }
        }
    }
    if (unlikely(dc->stencil_en)) {
        uint8_t sv = stencil_read(dc, lx, ly);
        stencil_write(dc, lx, ly, sop(dc->szpass[sf], sv, dc->sref[sf]), dc->swmask[sf]);
    }

    g_nfrag++;
    if (unlikely(g_prof)) { g_prof_frags_interp++; }
    if (unlikely(a3->trace || g_diag)) {
        if (col[0] > 0.01f || col[1] > 0.01f || col[2] > 0.01f) { g_nnonblack++; }
        g_lastcol[0] = col[0]; g_lastcol[1] = col[1]; g_lastcol[2] = col[2]; g_lastcol[3] = col[3];
    }

    if (likely(dc->have_color)) {
        if (likely(dc->fast_gmem_rgba)) {
            blend_store_gmem_fast(dc, lx, ly, q8(col[0]), q8(col[1]), q8(col[2]), q8(col[3]));
        } else {
            if (dc->blend) {
                float sc[4] = { col[0], col[1], col[2], col[3] }, r[4];
                px_read(&dc->color, lx, ly, d);
                for (k = 0; k < 3; k++) {
                    r[k] = bop(dc->bop, sc[k] * bf(dc->bsrc, sc, d, dc->bconst, k, false),
                                        d[k] * bf(dc->bdst, sc, d, dc->bconst, k, false));
                }
                r[3] = bop(dc->aop, sc[3] * bf(dc->asrc, sc, d, dc->bconst, 3, true),
                                    d[3] * bf(dc->adst, sc, d, dc->bconst, 3, true));
                col[0] = r[0]; col[1] = r[1]; col[2] = r[2]; col[3] = r[3];
            }
            px_write(&dc->color, lx, ly, col, dc->cmask);
        }
    }
    if (unlikely(dc->zwrite && dc->depth_pitch)) {
        depth_write(dc, lx, ly, z);
    }
}

static void raster_tri(DrawCtx *dc, const GVtx *g0, const GVtx *g1, const GVtx *g2,
                       const float vp[6], bool clipdisable)
{
    const GVtx *g[3] = { g0, g1, g2 };
    float X[3], Y[3], Z[3], W[3];
    int i, minx, maxx, miny, maxy, x, y;
    int64_t sx[3], sy[3], area64;
    bool front;

    for (i = 0; i < 3; i++) {
        float w = g[i]->pos[3];
        if (w == 0) { w = 1; }
        W[i] = w;
        float invw = 1.0f / w;
        X[i] = vp[0] + vp[1] * (g[i]->pos[0] * invw);
        Y[i] = vp[2] + vp[3] * (g[i]->pos[1] * invw);
        Z[i] = vp[4] + vp[5] * (g[i]->pos[2] * invw);
        if (w < 0 && !clipdisable) { return; }
        sx[i] = (int64_t)llroundf(X[i] * 256.0f);
        sy[i] = (int64_t)llroundf(Y[i] * 256.0f);
    }
    g_ntri++;
    area64 = (sx[1] - sx[0]) * (sy[2] - sy[0]) - (sx[2] - sx[0]) * (sy[1] - sy[0]);
    if (area64 == 0) { return; }
    {
        bool cw = area64 > 0;
        front = dc->front_cw ? cw : !cw;
        if ((front && dc->cull_front) || (!front && dc->cull_back)) { return; }
    }
    minx = (int)floorf(fminf(X[0], fminf(X[1], X[2])));
    maxx = (int)ceilf(fmaxf(X[0], fmaxf(X[1], X[2])));
    miny = (int)floorf(fminf(Y[0], fminf(Y[1], Y[2])));
    maxy = (int)ceilf(fmaxf(Y[0], fmaxf(Y[1], Y[2])));
    if (minx < dc->sx0) { minx = dc->sx0; } if (maxx > dc->sx1) { maxx = dc->sx1; }
    if (miny < dc->sy0) { miny = dc->sy0; } if (maxy > dc->sy1) { maxy = dc->sy1; }
    if (minx < dc->tile_ox) { minx = dc->tile_ox; }
    if (miny < dc->tile_oy) { miny = dc->tile_oy; }
    if (maxx >= dc->tile_ox + dc->bin_w) { maxx = dc->tile_ox + dc->bin_w - 1; }
    if (maxy >= dc->tile_oy + dc->bin_h) { maxy = dc->tile_oy + dc->bin_h - 1; }
    if (minx > maxx || miny > maxy) { return; }

    /* Incremental edge equations (sign-flipped when area64 < 0 so inside is always >= 0) */
    int64_t sgn = area64 < 0 ? -1 : 1;
    int64_t a0 = sgn * -(sy[2] - sy[1]), b0 = sgn * (sx[2] - sx[1]);
    int64_t a1 = sgn * -(sy[0] - sy[2]), b1 = sgn * (sx[0] - sx[2]);
    int64_t a2 = sgn * -(sy[1] - sy[0]), b2 = sgn * (sx[1] - sx[0]);
    int64_t de0_dx = a0 * 256, de0_dy = b0 * 256;
    int64_t de1_dx = a1 * 256, de1_dy = b1 * 256;
    int64_t de2_dx = a2 * 256, de2_dy = b2 * 256;
    int64_t px0 = (int64_t)minx * 256 + 128, py0 = (int64_t)miny * 256 + 128;
    int64_t row_e0 = sgn * ((sx[2] - sx[1]) * (py0 - sy[1]) - (sy[2] - sy[1]) * (px0 - sx[1]));
    int64_t row_e1 = sgn * ((sx[0] - sx[2]) * (py0 - sy[2]) - (sy[0] - sy[2]) * (px0 - sx[2]));
    int64_t row_e2 = sgn * ((sx[1] - sx[0]) * (py0 - sy[0]) - (sy[1] - sy[0]) * (px0 - sx[0]));
    double abs_area = (double)(area64 < 0 ? -area64 : area64);
    float inv_area = (float)(1.0 / abs_area);

    int sf = (!front && dc->stencil_bf) ? 1 : 0;
    bool zs_en = dc->stencil_en || ((dc->ztest || dc->zwrite) && dc->depth_pitch);
    float dz1 = Z[1] - Z[0], dz2 = Z[2] - Z[0];
    bool z_const = (fabsf(dz1) < 1e-6f) && (fabsf(dz2) < 1e-6f);
    bool fast_d24s8 = zs_en && z_const && dc->depth_pitch && dc->depth_fmt == DEPTHX_24_8 &&
                      !dc->stencil_pitch && (!dc->stencil_en || dc->stencil_ro) &&
                      Z[0] >= 0.0f && Z[0] <= 1.0f;
    uint32_t zv24 = fast_d24s8 ? (uint32_t)((double)Z[0] * 16777215.0 + 0.5) : 0;
    if (zv24 > 0xffffffu) { zv24 = 0xffffffu; }
    double dz_dx = 0.0, dz_dy = 0.0, row_z0 = (double)Z[0];
    if (zs_en && !z_const) {
        dz_dx = ((double)de1_dx * dz1 + (double)de2_dx * dz2) / abs_area;
        dz_dy = ((double)de1_dy * dz1 + (double)de2_dy * dz2) / abs_area;
        row_z0 = (double)Z[0] + ((double)row_e1 * dz1 + (double)row_e2 * dz2) / abs_area;
    }

    /* Fast path 0: Depth/Stencil-only draw (no color write, e.g. circular watch bezel clip mask) */
    if (!dc->have_color && zs_en && dc->fs_no_kill && (z_const || (fabsf(W[0] - W[1]) < 1e-5f && fabsf(W[0] - W[2]) < 1e-5f))) {
        double row_z = row_z0;
        for (y = miny; y <= maxy; y++, row_e0 += de0_dy, row_e1 += de1_dy, row_e2 += de2_dy, row_z += dz_dy) {
            int64_t e0 = row_e0, e1 = row_e1, e2 = row_e2;
            double zcur = row_z;
            bool entered = false;
            int ly = y - dc->tile_oy;
            for (x = minx; x <= maxx; x++, e0 += de0_dx, e1 += de1_dx, e2 += de2_dx, zcur += dz_dx) {
                if ((e0 | e1 | e2) < 0) {
                    if (entered) { break; }
                    continue;
                }
                entered = true;
                zs_test_update(dc, x - dc->tile_ox, ly, (float)zcur, sf, fast_d24s8, zv24);
                g_nfrag++;
                if (unlikely(g_prof)) { g_prof_frags_const++; }
            }
        }
        return;
    }

    bool affine = (fabsf(W[0] - W[1]) < 1e-5f) && (fabsf(W[0] - W[2]) < 1e-5f);

    /* Fast path 1: Constant-color or flat-varying-color span (with optional depth & stencil) */
    {
        bool use_const = dc->fs_const_color;
        uint8_t sr = dc->const_rgba[0], sg = dc->const_rgba[1], sb = dc->const_rgba[2], sa = dc->const_rgba[3];
        if (!use_const && dc->fs_fast_vary_color) {
            uint32_t loc = (uint32_t)dc->fs_prog->fast_uv_inloc + 8;
            if (loc + 3 < NVAR &&
                fabsf(g0->var[loc] - g1->var[loc]) < 1e-5f && fabsf(g0->var[loc] - g2->var[loc]) < 1e-5f &&
                fabsf(g0->var[loc + 1] - g1->var[loc + 1]) < 1e-5f && fabsf(g0->var[loc + 1] - g2->var[loc + 1]) < 1e-5f &&
                fabsf(g0->var[loc + 2] - g1->var[loc + 2]) < 1e-5f && fabsf(g0->var[loc + 2] - g2->var[loc + 2]) < 1e-5f &&
                fabsf(g0->var[loc + 3] - g1->var[loc + 3]) < 1e-5f && fabsf(g0->var[loc + 3] - g2->var[loc + 3]) < 1e-5f) {
                use_const = true;
                sr = q8(g0->var[loc]); sg = q8(g0->var[loc + 1]);
                sb = q8(g0->var[loc + 2]); sa = q8(g0->var[loc + 3]);
            }
        }
        if (use_const && dc->fast_gmem_rgba && dc->have_color && (!zs_en || z_const || affine)) {
            double row_z = row_z0;
            for (y = miny; y <= maxy; y++, row_e0 += de0_dy, row_e1 += de1_dy, row_e2 += de2_dy, row_z += dz_dy) {
                int64_t e0 = row_e0, e1 = row_e1, e2 = row_e2;
                double zcur = row_z;
                bool entered = false;
                int ly = y - dc->tile_oy;
                for (x = minx; x <= maxx; x++, e0 += de0_dx, e1 += de1_dx, e2 += de2_dx, zcur += dz_dx) {
                    if ((e0 | e1 | e2) < 0) {
                        if (entered) { break; }
                        continue;
                    }
                    entered = true;
                    int lx = x - dc->tile_ox;
                    if (zs_en && !zs_test_update(dc, lx, ly, (float)zcur, sf, fast_d24s8, zv24)) {
                        if (unlikely(g_prof)) { g_prof_frags_earlyz++; }
                        continue;
                    }
                    blend_store_gmem_fast(dc, lx, ly, sr, sg, sb, sa);
                    g_nfrag++;
                    if (unlikely(g_prof)) { g_prof_frags_const++; }
                }
            }
            return;
        }
    }

    if (dc->fs) {
        dc->fs->vv[0] = g0->var; dc->fs->vv[1] = g1->var; dc->fs->vv[2] = g2->var;
    }

    /* Fast path 2: Specialized RGBA8888 textured span (NEW_FS#3, #6, #7) AND
     * memoized single-texel pointwise effects (Colorize, HueSaturation, ColorOverlay, A8 fonts) */
    if ((dc->fs_fast_tex || dc->fs_fast_pw) && affine) {
        const A3TexSlot *ts = dc->fast_tex_slot;
        bool pw_mode = dc->fs_fast_pw;
        bool pw_znoop = pw_mode && dc->pw_zero_noop;
        uint8_t mul_mode = pw_mode ? 0 : dc->fast_tex_mul_mode;
        uint8_t m0 = dc->fast_tex_mul[0], m1 = dc->fast_tex_mul[1];
        uint8_t m2 = dc->fast_tex_mul[2], m3 = dc->fast_tex_mul[3];
        bool ok_tex = true;

        if (!pw_mode && mul_mode == 3) {
            uint32_t oloc = (uint32_t)dc->fs_prog->fast_op_inloc + 8;
            float op0 = g0->var[oloc], op1 = g1->var[oloc], op2 = g2->var[oloc];
            if (fabsf(op0 - op1) < 1e-5f && fabsf(op0 - op2) < 1e-5f && op0 >= 0.0f && op0 <= 1.0f) {
                uint8_t op8 = q8(op0);
                if (op8 == 255) { mul_mode = 0; }
                else { mul_mode = 1; m0 = op8; }
            } else {
                ok_tex = false;
            }
        }
        /* Transparent no-op skip: opacity == 0 with additive alpha blend and no depth/stencil writes */
        if (ok_tex && !pw_mode && mul_mode == 1 && m0 == 0 && dc->blend_fast != BLEND_FAST_NONE &&
            !dc->zwrite && (!dc->stencil_en || dc->stencil_ro)) {
            return;
        }

        if (ok_tex) {
            uint32_t uloc = (uint32_t)dc->fs_prog->fast_uv_inloc + 8;
            double sx_scale = ts->unnorm ? 1.0 : (double)ts->w;
            double sy_scale = ts->unnorm ? 1.0 : (double)ts->h;
            double u0 = (double)g0->var[uloc] * sx_scale;
            double u1 = (double)g1->var[uloc] * sx_scale;
            double u2 = (double)g2->var[uloc] * sx_scale;
            double v0 = (double)g0->var[uloc + 1] * sy_scale;
            double v1 = (double)g1->var[uloc + 1] * sy_scale;
            double v2 = (double)g2->var[uloc + 1] * sy_scale;
            double du1 = u1 - u0, du2 = u2 - u0, dv1 = v1 - v0, dv2 = v2 - v0;
            double du_dx = ((double)de1_dx * du1 + (double)de2_dx * du2) / abs_area;
            double dv_dx = ((double)de1_dx * dv1 + (double)de2_dx * dv2) / abs_area;
            double du_dy = ((double)de1_dy * du1 + (double)de2_dy * du2) / abs_area;
            double dv_dy = ((double)de1_dy * dv1 + (double)de2_dy * dv2) / abs_area;
            double row_u = u0 + ((double)row_e1 * du1 + (double)row_e2 * du2) / abs_area;
            double row_v = v0 + ((double)row_e1 * dv1 + (double)row_e2 * dv2) / abs_area;

            if (fabs(row_u) < 1e6 && fabs(row_v) < 1e6 &&
                fabs(du_dx) < 1e4 && fabs(dv_dx) < 1e4 && fabs(du_dy) < 1e4 && fabs(dv_dy) < 1e4) {
                int tw = (int)ts->w, th = (int)ts->h;
                int wrs = ts->wrs, wrt = ts->wrt;
                bool tiled = ts->tiled;

                /* Sub-path A: Pointwise A8 font/glyph shader (256-entry exact LUT) */
                if (pw_mode && ts->fast_kind == 2) {
                    int64_t row_ufp = llround((ts->linear ? (row_u - 0.5) : row_u) * 65536.0);
                    int64_t row_vfp = llround((ts->linear ? (row_v - 0.5) : row_v) * 65536.0);
                    int64_t dufp_dx = llround(du_dx * 65536.0), dvfp_dx = llround(dv_dx * 65536.0);
                    int64_t dufp_dy = llround(du_dy * 65536.0), dvfp_dy = llround(dv_dy * 65536.0);
                    uint32_t tw1 = (uint32_t)(tw - 1), th1 = (uint32_t)(th - 1);
                    double row_z = row_z0;
                    for (y = miny; y <= maxy; y++, row_e0 += de0_dy, row_e1 += de1_dy, row_e2 += de2_dy,
                                              row_ufp += dufp_dy, row_vfp += dvfp_dy, row_z += dz_dy) {
                        int64_t e0 = row_e0, e1 = row_e1, e2 = row_e2;
                        int64_t ufp = row_ufp, vfp = row_vfp;
                        double zcur = row_z;
                        bool entered = false;
                        int ly = y - dc->tile_oy;
                        for (x = minx; x <= maxx; x++, e0 += de0_dx, e1 += de1_dx, e2 += de2_dx,
                                                  ufp += dufp_dx, vfp += dvfp_dx, zcur += dz_dx) {
                            if ((e0 | e1 | e2) < 0) { if (entered) { break; } continue; }
                            entered = true;
                            int lx = x - dc->tile_ox;
                            if (zs_en && !zs_test_update(dc, lx, ly, (float)zcur, sf, fast_d24s8, zv24)) {
                                if (unlikely(g_prof)) { g_prof_frags_earlyz++; }
                                continue;
                            }
                            uint8_t a8;
                            if (!ts->linear) {
                                int cx = (int)(ufp >> 16), cy = (int)(vfp >> 16);
                                if (unlikely((unsigned)cx >= (unsigned)tw)) { cx = wrap_coord(cx, tw, wrs); }
                                if (unlikely((unsigned)cy >= (unsigned)th)) { cy = wrap_coord(cy, th, wrt); }
                                a8 = tiled ? tex_a8_tiled_byte(ts, cx, cy) : tex_a8_lin_byte(ts, cx, cy);
                            } else {
                                int x0 = (int)(ufp >> 16), y0 = (int)(vfp >> 16);
                                uint32_t fx = (uint32_t)((ufp >> 8) & 0xffu), fy = (uint32_t)((vfp >> 8) & 0xffu);
                                uint32_t omx = 256u - fx, omy = 256u - fy;
                                uint8_t b00, b10, b01, b11;
                                if (likely((uint32_t)x0 < tw1 && (uint32_t)y0 < th1)) {
                                    if (tiled) {
                                        b00 = tex_a8_tiled_byte(ts, x0, y0); b10 = tex_a8_tiled_byte(ts, x0 + 1, y0);
                                        b01 = tex_a8_tiled_byte(ts, x0, y0 + 1); b11 = tex_a8_tiled_byte(ts, x0 + 1, y0 + 1);
                                    } else {
                                        b00 = tex_a8_lin_byte(ts, x0, y0); b10 = tex_a8_lin_byte(ts, x0 + 1, y0);
                                        b01 = tex_a8_lin_byte(ts, x0, y0 + 1); b11 = tex_a8_lin_byte(ts, x0 + 1, y0 + 1);
                                    }
                                } else {
                                    int cx0 = wrap_coord(x0, tw, wrs), cx1 = wrap_coord(x0 + 1, tw, wrs);
                                    int cy0 = wrap_coord(y0, th, wrt), cy1 = wrap_coord(y0 + 1, th, wrt);
                                    b00 = tiled ? tex_a8_tiled_byte(ts, cx0, cy0) : tex_a8_lin_byte(ts, cx0, cy0);
                                    b10 = tiled ? tex_a8_tiled_byte(ts, cx1, cy0) : tex_a8_lin_byte(ts, cx1, cy0);
                                    b01 = tiled ? tex_a8_tiled_byte(ts, cx0, cy1) : tex_a8_lin_byte(ts, cx0, cy1);
                                    b11 = tiled ? tex_a8_tiled_byte(ts, cx1, cy1) : tex_a8_lin_byte(ts, cx1, cy1);
                                }
                                a8 = (uint8_t)((b00 * omx * omy + b10 * fx * omy + b01 * omx * fy + b11 * fx * fy + 32768u) >> 16);
                            }
                            if (pw_znoop && a8 == 0) {
                                g_nfrag++;
                                if (unlikely(g_prof)) { g_prof_frags_pw++; }
                                continue;
                            }
                            uint32_t outp = pw_lookup_a8(dc, ts, a8);
                            blend_store_gmem_fast(dc, lx, ly, outp & 0xff, (outp >> 8) & 0xff, (outp >> 16) & 0xff, (outp >> 24) & 0xff);
                            g_nfrag++;
                            if (unlikely(g_prof)) { g_prof_frags_pw++; }
                        }
                    }
                    return;
                }

                uint8_t cm0 = ts->chan_map[0], cm1 = ts->chan_map[1];
                uint8_t cm2 = ts->chan_map[2], cm3 = ts->chan_map[3];
                double ru_c = row_u - 0.5, rv_c = row_v - 0.5;
                double ru_i = floor(ru_c + 0.5), rv_i = floor(rv_c + 0.5);
                bool is_1to1 = (fabs(du_dx - 1.0) < 1e-4) && (fabs(dv_dx) < 1e-4) &&
                               (fabs(du_dy) < 1e-4) && (fabs(dv_dy - 1.0) < 1e-4) &&
                               (fabs(ru_c - ru_i) < 2e-3) && (fabs(rv_c - rv_i) < 2e-3);

                if (is_1to1) {
                    int tx0 = (int)ru_i, ty0 = (int)rv_i;
                    uint32_t tpitch = ts->pitch, tboff = ts->base_off;
                    double row_z = row_z0;
                    for (y = miny; y <= maxy; y++, row_e0 += de0_dy, row_e1 += de1_dy, row_e2 += de2_dy, row_z += dz_dy) {
                        int64_t e0 = row_e0, e1 = row_e1, e2 = row_e2;
                        double zcur = row_z;
                        bool entered = false;
                        int ly = y - dc->tile_oy;
                        int cy = ty0 + (y - miny);
                        if (unlikely((unsigned)cy >= (unsigned)th)) { cy = wrap_coord(cy, th, wrt); }
                        uint32_t row_base = tiled
                            ? (tboff + (uint32_t)(cy >> 2) * tpitch + (((uint32_t)cy & 3u) << 4))
                            : (tboff + (uint32_t)cy * tpitch);
                        for (x = minx; x <= maxx; x++, e0 += de0_dx, e1 += de1_dx, e2 += de2_dx, zcur += dz_dx) {
                            if ((e0 | e1 | e2) < 0) {
                                if (entered) { break; }
                                continue;
                            }
                            entered = true;
                            int lx = x - dc->tile_ox;
                            if (zs_en && !zs_test_update(dc, lx, ly, (float)zcur, sf, fast_d24s8, zv24)) {
                                if (unlikely(g_prof)) { g_prof_frags_earlyz++; }
                                continue;
                            }
                            int cx = tx0 + (x - minx);
                            if (unlikely((unsigned)cx >= (unsigned)tw)) { cx = wrap_coord(cx, tw, wrs); }
                            uint32_t off = tiled
                                ? (row_base + ((uint32_t)(cx >> 2) << 6) + (((uint32_t)cx & 3u) << 2))
                                : (row_base + ((uint32_t)cx << 2));
                            const uint8_t *p = ts->pages[off >> 12] + (off & 0xfffu);
                            uint8_t sr = p[cm0], sg = p[cm1], sb = p[cm2];
                            uint8_t sa = cm3 < 4 ? p[cm3] : (cm3 == 5 ? 255 : 0);
                            if (pw_mode) {
                                if (pw_znoop && (sr | sg | sb | sa) == 0) {
                                    g_nfrag++;
                                    if (unlikely(g_prof)) { g_prof_frags_pw++; }
                                    continue;
                                }
                                uint32_t outp = pw_lookup_rgba(dc, sr, sg, sb, sa);
                                sr = outp & 0xff; sg = (outp >> 8) & 0xff;
                                sb = (outp >> 16) & 0xff; sa = (outp >> 24) & 0xff;
                                blend_store_gmem_fast(dc, lx, ly, sr, sg, sb, sa);
                                g_nfrag++;
                                if (unlikely(g_prof)) { g_prof_frags_pw++; }
                                continue;
                            }
                            if (mul_mode == 1) {
                                sr = div255_round(sr * m0); sg = div255_round(sg * m0);
                                sb = div255_round(sb * m0); sa = div255_round(sa * m0);
                            } else if (mul_mode == 2) {
                                sr = div255_round(sr * m0); sg = div255_round(sg * m1);
                                sb = div255_round(sb * m2); sa = div255_round(sa * m3);
                            }
                            blend_store_gmem_fast(dc, lx, ly, sr, sg, sb, sa);
                            g_nfrag++;
                            if (unlikely(g_prof)) { g_prof_frags_tex1++; }
                        }
                    }
                    return;
                } else if (!ts->linear) {
                    /* Nearest-neighbor 1-tap with 16.16 fixed point */
                    int64_t row_ufp = llround(row_u * 65536.0);
                    int64_t row_vfp = llround(row_v * 65536.0);
                    int64_t dufp_dx = llround(du_dx * 65536.0);
                    int64_t dvfp_dx = llround(dv_dx * 65536.0);
                    int64_t dufp_dy = llround(du_dy * 65536.0);
                    int64_t dvfp_dy = llround(dv_dy * 65536.0);
                    double row_z = row_z0;
                    for (y = miny; y <= maxy; y++, row_e0 += de0_dy, row_e1 += de1_dy, row_e2 += de2_dy,
                                              row_ufp += dufp_dy, row_vfp += dvfp_dy, row_z += dz_dy) {
                        int64_t e0 = row_e0, e1 = row_e1, e2 = row_e2;
                        int64_t ufp = row_ufp, vfp = row_vfp;
                        double zcur = row_z;
                        bool entered = false;
                        int ly = y - dc->tile_oy;
                        for (x = minx; x <= maxx; x++, e0 += de0_dx, e1 += de1_dx, e2 += de2_dx,
                                                  ufp += dufp_dx, vfp += dvfp_dx, zcur += dz_dx) {
                            if ((e0 | e1 | e2) < 0) {
                                if (entered) { break; }
                                continue;
                            }
                            entered = true;
                            int lx = x - dc->tile_ox;
                            if (zs_en && !zs_test_update(dc, lx, ly, (float)zcur, sf, fast_d24s8, zv24)) {
                                if (unlikely(g_prof)) { g_prof_frags_earlyz++; }
                                continue;
                            }
                            int cx = (int)(ufp >> 16), cy = (int)(vfp >> 16);
                            if (unlikely((unsigned)cx >= (unsigned)tw)) { cx = wrap_coord(cx, tw, wrs); }
                            if (unlikely((unsigned)cy >= (unsigned)th)) { cy = wrap_coord(cy, th, wrt); }
                            const uint8_t *p = tiled ? tex_rgba_tiled_ptr(ts, cx, cy) : tex_rgba_lin_ptr(ts, cx, cy);
                            uint8_t sr = p[cm0], sg = p[cm1], sb = p[cm2];
                            uint8_t sa = cm3 < 4 ? p[cm3] : (cm3 == 5 ? 255 : 0);
                            if (pw_mode) {
                                if (pw_znoop && (sr | sg | sb | sa) == 0) {
                                    g_nfrag++;
                                    if (unlikely(g_prof)) { g_prof_frags_pw++; }
                                    continue;
                                }
                                uint32_t outp = pw_lookup_rgba(dc, sr, sg, sb, sa);
                                sr = outp & 0xff; sg = (outp >> 8) & 0xff;
                                sb = (outp >> 16) & 0xff; sa = (outp >> 24) & 0xff;
                                blend_store_gmem_fast(dc, lx, ly, sr, sg, sb, sa);
                                g_nfrag++;
                                if (unlikely(g_prof)) { g_prof_frags_pw++; }
                                continue;
                            }
                            if (mul_mode == 1) {
                                sr = div255_round(sr * m0); sg = div255_round(sg * m0);
                                sb = div255_round(sb * m0); sa = div255_round(sa * m0);
                            } else if (mul_mode == 2) {
                                sr = div255_round(sr * m0); sg = div255_round(sg * m1);
                                sb = div255_round(sb * m2); sa = div255_round(sa * m3);
                            }
                            blend_store_gmem_fast(dc, lx, ly, sr, sg, sb, sa);
                            g_nfrag++;
                            if (unlikely(g_prof)) { g_prof_frags_tex1++; }
                        }
                    }
                    return;
                } else {
                    /* Bilinear 4-tap with 16.16 fixed point (rotated/scaled sprites, clock hands) */
                    int64_t row_ufp = llround((row_u - 0.5) * 65536.0);
                    int64_t row_vfp = llround((row_v - 0.5) * 65536.0);
                    int64_t dufp_dx = llround(du_dx * 65536.0);
                    int64_t dvfp_dx = llround(dv_dx * 65536.0);
                    int64_t dufp_dy = llround(du_dy * 65536.0);
                    int64_t dvfp_dy = llround(dv_dy * 65536.0);
                    uint32_t tw1 = (uint32_t)(tw - 1), th1 = (uint32_t)(th - 1);
                    uint32_t tpitch = ts->pitch, tboff = ts->base_off;
                    double row_z = row_z0;
                    for (y = miny; y <= maxy; y++, row_e0 += de0_dy, row_e1 += de1_dy, row_e2 += de2_dy,
                                              row_ufp += dufp_dy, row_vfp += dvfp_dy, row_z += dz_dy) {
                        int64_t e0 = row_e0, e1 = row_e1, e2 = row_e2;
                        int64_t ufp = row_ufp, vfp = row_vfp;
                        double zcur = row_z;
                        bool entered = false;
                        int ly = y - dc->tile_oy;
                        for (x = minx; x <= maxx; x++, e0 += de0_dx, e1 += de1_dx, e2 += de2_dx,
                                                  ufp += dufp_dx, vfp += dvfp_dx, zcur += dz_dx) {
                            if ((e0 | e1 | e2) < 0) {
                                if (entered) { break; }
                                continue;
                            }
                            entered = true;
                            int lx = x - dc->tile_ox;
                            if (zs_en && !zs_test_update(dc, lx, ly, (float)zcur, sf, fast_d24s8, zv24)) {
                                if (unlikely(g_prof)) { g_prof_frags_earlyz++; }
                                continue;
                            }
                            int x0 = (int)(ufp >> 16), y0 = (int)(vfp >> 16);
                            uint32_t fx = (uint32_t)((ufp >> 8) & 0xffu);
                            uint32_t fy = (uint32_t)((vfp >> 8) & 0xffu);
                            uint32_t omx = 256u - fx, omy = 256u - fy;
                            uint32_t w00 = omx * omy, w10 = fx * omy, w01 = omx * fy, w11 = fx * fy;
                            const uint8_t *p00, *p10, *p01, *p11;
                            if (likely((uint32_t)x0 < tw1 && (uint32_t)y0 < th1)) {
                                if (tiled) {
                                    uint32_t off = tboff + (uint32_t)(y0 >> 2) * tpitch
                                                 + ((uint32_t)(x0 >> 2) << 6)
                                                 + ((((uint32_t)y0 & 3u) << 4) | (((uint32_t)x0 & 3u) << 2));
                                    if (likely(((x0 & 3) != 3) && ((y0 & 3) != 3) && ((off & 0xfffu) <= 0xfe8u))) {
                                        p00 = ts->pages[off >> 12] + (off & 0xfffu);
                                        p10 = p00 + 4;
                                        p01 = p00 + 16;
                                        p11 = p00 + 20;
                                    } else {
                                        p00 = ts->pages[off >> 12] + (off & 0xfffu);
                                        p10 = tex_rgba_tiled_ptr(ts, x0 + 1, y0);
                                        p01 = tex_rgba_tiled_ptr(ts, x0, y0 + 1);
                                        p11 = tex_rgba_tiled_ptr(ts, x0 + 1, y0 + 1);
                                    }
                                } else {
                                    p00 = tex_rgba_lin_ptr(ts, x0, y0);
                                    p10 = tex_rgba_lin_ptr(ts, x0 + 1, y0);
                                    p01 = tex_rgba_lin_ptr(ts, x0, y0 + 1);
                                    p11 = tex_rgba_lin_ptr(ts, x0 + 1, y0 + 1);
                                }
                            } else {
                                int cx0 = wrap_coord(x0, tw, wrs), cx1 = wrap_coord(x0 + 1, tw, wrs);
                                int cy0 = wrap_coord(y0, th, wrt), cy1 = wrap_coord(y0 + 1, th, wrt);
                                if (tiled) {
                                    p00 = tex_rgba_tiled_ptr(ts, cx0, cy0);
                                    p10 = tex_rgba_tiled_ptr(ts, cx1, cy0);
                                    p01 = tex_rgba_tiled_ptr(ts, cx0, cy1);
                                    p11 = tex_rgba_tiled_ptr(ts, cx1, cy1);
                                } else {
                                    p00 = tex_rgba_lin_ptr(ts, cx0, cy0);
                                    p10 = tex_rgba_lin_ptr(ts, cx1, cy0);
                                    p01 = tex_rgba_lin_ptr(ts, cx0, cy1);
                                    p11 = tex_rgba_lin_ptr(ts, cx1, cy1);
                                }
                            }
                            if (pw_znoop && ((*(const uint32_t *)p00 | *(const uint32_t *)p10 |
                                              *(const uint32_t *)p01 | *(const uint32_t *)p11) == 0)) {
                                g_nfrag++;
                                if (unlikely(g_prof)) { g_prof_frags_pw++; }
                                continue;
                            }
                            uint8_t sr = (uint8_t)((p00[cm0] * w00 + p10[cm0] * w10 + p01[cm0] * w01 + p11[cm0] * w11 + 32768u) >> 16);
                            uint8_t sg = (uint8_t)((p00[cm1] * w00 + p10[cm1] * w10 + p01[cm1] * w01 + p11[cm1] * w11 + 32768u) >> 16);
                            uint8_t sb = (uint8_t)((p00[cm2] * w00 + p10[cm2] * w10 + p01[cm2] * w01 + p11[cm2] * w11 + 32768u) >> 16);
                            uint8_t sa = cm3 < 4
                                ? (uint8_t)((p00[cm3] * w00 + p10[cm3] * w10 + p01[cm3] * w01 + p11[cm3] * w11 + 32768u) >> 16)
                                : (cm3 == 5 ? 255 : 0);
                            if (pw_mode) {
                                uint32_t outp = pw_lookup_rgba(dc, sr, sg, sb, sa);
                                sr = outp & 0xff; sg = (outp >> 8) & 0xff;
                                sb = (outp >> 16) & 0xff; sa = (outp >> 24) & 0xff;
                                blend_store_gmem_fast(dc, lx, ly, sr, sg, sb, sa);
                                g_nfrag++;
                                if (unlikely(g_prof)) { g_prof_frags_pw++; }
                                continue;
                            }
                            if (mul_mode == 1) {
                                sr = div255_round(sr * m0); sg = div255_round(sg * m0);
                                sb = div255_round(sb * m0); sa = div255_round(sa * m0);
                            } else if (mul_mode == 2) {
                                sr = div255_round(sr * m0); sg = div255_round(sg * m1);
                                sb = div255_round(sb * m2); sa = div255_round(sa * m3);
                            }
                            blend_store_gmem_fast(dc, lx, ly, sr, sg, sb, sa);
                            g_nfrag++;
                            if (unlikely(g_prof)) { g_prof_frags_texbi++; }
                        }
                    }
                    return;
                }
            }
        }
    }

    uint64_t prof_before = unlikely(g_prof) ? g_prof_frags_interp : 0;

    if (likely(affine)) {
        float w0 = W[0];
        for (y = miny; y <= maxy; y++, row_e0 += de0_dy, row_e1 += de1_dy, row_e2 += de2_dy) {
            int64_t e0 = row_e0, e1 = row_e1, e2 = row_e2;
            bool entered = false;
            for (x = minx; x <= maxx; x++, e0 += de0_dx, e1 += de1_dx, e2 += de2_dx) {
                if ((e0 | e1 | e2) < 0) {
                    if (entered) { break; }
                    continue;
                }
                entered = true;
                float bi = (float)e1 * inv_area;
                float bj = (float)e2 * inv_area;
                float zf = Z[0] + bi * dz1 + bj * dz2;
                emit_fragment(dc, x, y, zf, w0, bi, bj, false, front);
            }
        }
    } else {
        double iw0 = 1.0 / W[0], iw1 = 1.0 / W[1], iw2 = 1.0 / W[2];
        for (y = miny; y <= maxy; y++, row_e0 += de0_dy, row_e1 += de1_dy, row_e2 += de2_dy) {
            int64_t e0 = row_e0, e1 = row_e1, e2 = row_e2;
            bool entered = false;
            for (x = minx; x <= maxx; x++, e0 += de0_dx, e1 += de1_dx, e2 += de2_dx) {
                if ((e0 | e1 | e2) < 0) {
                    if (entered) { break; }
                    continue;
                }
                entered = true;
                double den = (double)(e0 + e1 + e2);
                if (unlikely(den == 0)) { continue; }
                double iden = 1.0 / den;
                double l0 = e0 * iden, l1 = e1 * iden, l2 = e2 * iden;
                float zf = (float)(l0 * Z[0] + l1 * Z[1] + l2 * Z[2]);
                double pw = l0 * iw0 + l1 * iw1 + l2 * iw2;
                double ipw = 1.0 / pw;
                emit_fragment(dc, x, y, zf, (float)ipw, (float)((l1 * iw1) * ipw), (float)((l2 * iw2) * ipw), false, front);
            }
        }
    }
    if (unlikely(g_prof && g_prof_frags_interp > prof_before)) {
        prof_record_interp(dc, affine, g_prof_frags_interp - prof_before);
    }
}

/* ------------------------------------------------------------------ */
/* Draw / resolve entry points                                         */
/* ------------------------------------------------------------------ */

static uint32_t a3_gmem_byte(uint32_t reg, int shift_left) { return (reg & ~0xfu) << shift_left; }

static void a3_resolve(const GVtx *vt, int nv, uint32_t cc);

static GVtx g_vt_static[4096];

static void a3_do_draw(uint32_t init, const uint32_t *d, uint32_t cnt, uint32_t numidx_off, bool dma)
{
    uint32_t prim = init & 0x3f, src = (init >> 6) & 3, idx32 = (init >> 11) & 1;
    uint32_t nidx = d[numidx_off], i;
    uint32_t mode = FLD(REG_A3XX_RB_MODE_CONTROL, RB_MODE_CONTROL_RENDER_MODE);
    static uint32_t idxbuf[MAXV];
    static uint8_t idxraw[MAXV * 4];
    GVtx *vt;
    DrawCtx dc;
    float vp[6];
    const uint32_t *code;
    /* Pointwise texture probes can execute bary.f before the first triangle installs its varyings. */
    Sh vs_sh = {0}, fs = {0};
    VsCtx vc;
    int64_t tv0 = 0, tf0 = 0;

    if (mode == RB_TILING_PASS) { return; }
    if (nidx == 0) { return; }
    if (nidx > MAXV) { nidx = MAXV; }

    g_tex_gen++;
    if (src == 0 && dma) {
        uint32_t base = d[numidx_off + 1];
        (g_rd_tag="index",vm_rd)(base, idxraw, nidx * (idx32 ? 4 : 2));
        if (idx32) {
            memcpy(idxbuf, idxraw, nidx * 4);
        } else {
            const uint16_t *s16 = (const uint16_t *)idxraw;
            for (i = 0; i < nidx; i++) { idxbuf[i] = s16[i]; }
        }
    } else if (src == 1) {
        for (i = 0; i < nidx; i++) {
            if (idx32) {
                if (numidx_off + 1 + i < cnt) { idxbuf[i] = d[numidx_off + 1 + i]; }
            } else {
                if (numidx_off + 1 + (i >> 1) < cnt) { idxbuf[i] = ((const uint16_t *)&d[numidx_off + 1])[i]; }
            }
        }
    } else {
        for (i = 0; i < nidx; i++) { idxbuf[i] = i; }
    }

    vt = (nidx <= 4096) ? g_vt_static : g_malloc(sizeof(GVtx) * nidx);
    if (unlikely(g_prof)) { tv0 = g_get_monotonic_time(); }
    vs_prepare(&vc);
    vs_sh.code = vc.code; vs_sh.ncode = vc.ncode; vs_sh.cst = a3->state[4][1];
    vs_sh.vv[0] = vs_sh.vv[1] = vs_sh.vv[2] = NULL;
    for (i = 0; i < nidx; i++) { run_vs_fast(&vc, &vs_sh, idxbuf[i], &vt[i]); }
    if (unlikely(g_prof)) { g_prof_vs_us += g_get_monotonic_time() - tv0; }

    g_nfrag = g_nnonblack = g_ntri = 0;

    if (mode == RB_RESOLVE_PASS) {
        int64_t tr0 = unlikely(g_prof) ? g_get_monotonic_time() : 0;
        a3_resolve(vt, (int)nidx, a3->reg[REG_A3XX_RB_COPY_CONTROL]);
        if (unlikely(g_prof)) { g_prof_res_us += g_get_monotonic_time() - tr0; }
        if (vt != g_vt_static) { g_free(vt); }
        return;
    }

    if (unlikely(g_prof)) { tf0 = g_get_monotonic_time(); }
    memset(&dc, 0, sizeof(dc));
    {
        uint32_t bi = a3->reg[REG_A3XX_RB_MRT_BUF_INFO(0)];
        uint32_t scr_tl = a3->reg[REG_A3XX_GRAS_SC_WINDOW_SCISSOR_TL], scr_br = a3->reg[REG_A3XX_GRAS_SC_WINDOW_SCISSOR_BR];
        uint32_t ctl = a3->reg[REG_A3XX_RB_MRT_CONTROL(0)], bc = a3->reg[REG_A3XX_RB_MRT_BLEND_CONTROL(0)];
        uint32_t rc = a3->reg[REG_A3XX_RB_RENDER_CONTROL];
        uint32_t zc = a3->reg[REG_A3XX_RB_DEPTH_CONTROL], di = a3->reg[REG_A3XX_RB_DEPTH_INFO];
        uint32_t sc = a3->reg[REG_A3XX_RB_STENCIL_CONTROL];
        uint32_t srm0 = a3->reg[REG_A3XX_RB_STENCILREFMASK], srm1 = a3->reg[REG_A3XX_RB_STENCILREFMASK_BF];
        uint32_t wo = a3->reg[REG_A3XX_RB_WINDOW_OFFSET];
        uint32_t su = a3->reg[REG_A3XX_GRAS_SU_MODE_CONTROL];

        dc.color.fmt = FLDV(bi, RB_MRT_BUF_INFO_COLOR_FORMAT);
        dc.color.cpp = fmt_cpp(dc.color.fmt);
        dc.color.swap = FLDV(bi, RB_MRT_BUF_INFO_COLOR_SWAP);
        dc.color.pitch = FLDV(bi, RB_MRT_BUF_INFO_COLOR_BUF_PITCH) << 5;
        dc.color.base = a3_gmem_byte(a3->reg[REG_A3XX_RB_MRT_BUF_BASE(0)], 1);
        dc.color.gmem = !(a3->reg[REG_A3XX_RB_MODE_CONTROL] & A3XX_RB_MODE_CONTROL_GMEM_BYPASS);
        /* Qt grows A8 glyph atlases using direct render-to-texture draws.
         * Their pitch advances a row of 4x4 tiles, not one scanline. */
        dc.color.tiled = !dc.color.gmem &&
            FLDV(bi, RB_MRT_BUF_INFO_COLOR_TILE_MODE) == 1;
        dc.cmask = FLDV(ctl, RB_MRT_CONTROL_COMPONENT_ENABLE);
        dc.have_color = !(rc & A3XX_RB_RENDER_CONTROL_DISABLE_COLOR_PIPE) && (dc.cmask != 0);
        dc.bin_w = FLDV(rc, RB_RENDER_CONTROL_BIN_WIDTH) << 5;
        if (dc.bin_w <= 0) { dc.bin_w = 128; }
        /* A restore blit uses a tile-local viewport. The window register
         * still contains the previous bin's position during the blit. */
        dc.tile_ox = (rc & A3XX_RB_RENDER_CONTROL_ENABLE_GMEM) ?
            FLDV(wo, RB_WINDOW_OFFSET_X) : 0;
        dc.tile_oy = (rc & A3XX_RB_RENDER_CONTROL_ENABLE_GMEM) ?
            FLDV(wo, RB_WINDOW_OFFSET_Y) : 0;
        dc.sx0 = FLDV(scr_tl, GRAS_SC_WINDOW_SCISSOR_TL_X); dc.sy0 = FLDV(scr_tl, GRAS_SC_WINDOW_SCISSOR_TL_Y);
        dc.sx1 = FLDV(scr_br, GRAS_SC_WINDOW_SCISSOR_BR_X); dc.sy1 = FLDV(scr_br, GRAS_SC_WINDOW_SCISSOR_BR_Y);
        dc.blend = !!(ctl & A3XX_RB_MRT_CONTROL_BLEND);
        if (dc.blend) { g_diag_blend_draws++; }
        dc.bsrc = FLDV(bc, RB_MRT_BLEND_CONTROL_RGB_SRC_FACTOR); dc.bdst = FLDV(bc, RB_MRT_BLEND_CONTROL_RGB_DEST_FACTOR);
        dc.bop = FLDV(bc, RB_MRT_BLEND_CONTROL_RGB_BLEND_OPCODE);
        dc.asrc = FLDV(bc, RB_MRT_BLEND_CONTROL_ALPHA_SRC_FACTOR); dc.adst = FLDV(bc, RB_MRT_BLEND_CONTROL_ALPHA_DEST_FACTOR);
        dc.aop = FLDV(bc, RB_MRT_BLEND_CONTROL_ALPHA_BLEND_OPCODE);
        dc.bconst[0] = (a3->reg[REG_A3XX_RB_BLEND_RED] & 0xff) * INV255;
        dc.bconst[1] = (a3->reg[REG_A3XX_RB_BLEND_GREEN] & 0xff) * INV255;
        dc.bconst[2] = (a3->reg[REG_A3XX_RB_BLEND_BLUE] & 0xff) * INV255;
        dc.bconst[3] = (a3->reg[REG_A3XX_RB_BLEND_ALPHA] & 0xff) * INV255;

        /* Pre-classify fast integer GMEM RGBA8888 blend path */
        if (!dc.blend) {
            dc.blend_fast = BLEND_FAST_NONE;
        } else if (dc.bop == BLEND_DST_PLUS_SRC && dc.aop == BLEND_DST_PLUS_SRC &&
                   dc.bdst == FACTOR_ONE_MINUS_SRC_ALPHA && dc.adst == FACTOR_ONE_MINUS_SRC_ALPHA) {
            if (dc.bsrc == FACTOR_ONE && dc.asrc == FACTOR_ONE) {
                dc.blend_fast = BLEND_FAST_PREMUL_OVER;
            } else if (dc.bsrc == FACTOR_SRC_ALPHA && dc.asrc == FACTOR_ONE) {
                dc.blend_fast = BLEND_FAST_SRC_OVER_AONE;
            } else if (dc.bsrc == FACTOR_SRC_ALPHA && dc.asrc == FACTOR_SRC_ALPHA) {
                dc.blend_fast = BLEND_FAST_SRC_OVER_ASA;
            } else {
                dc.blend_fast = BLEND_FAST_GENERIC;
            }
        } else {
            dc.blend_fast = BLEND_FAST_GENERIC;
        }
        dc.fast_gmem_rgba = dc.color.gmem && dc.color.fmt == RB_R8G8B8A8_UNORM &&
                            dc.cmask == 0xf && dc.blend_fast != BLEND_FAST_GENERIC;
        switch (dc.color.swap) {
        case WXYZ: dc.r_off = 2; dc.g_off = 1; dc.b_off = 0; dc.a_off = 3; break;
        case ZYXW: dc.r_off = 1; dc.g_off = 2; dc.b_off = 3; dc.a_off = 0; break;
        case XYZW: dc.r_off = 3; dc.g_off = 2; dc.b_off = 1; dc.a_off = 0; break;
        default:   dc.r_off = 0; dc.g_off = 1; dc.b_off = 2; dc.a_off = 3; break;
        }

        dc.ztest = !!(zc & A3XX_RB_DEPTH_CONTROL_Z_ENABLE); dc.zwrite = !!(zc & A3XX_RB_DEPTH_CONTROL_Z_WRITE_ENABLE);
        dc.zfunc = FLDV(zc, RB_DEPTH_CONTROL_ZFUNC);
        dc.depth_fmt = FLDV(di, RB_DEPTH_INFO_DEPTH_FORMAT);
        dc.depth_base = (di & ~0x7ffu) << 1; dc.depth_pitch = FLD(REG_A3XX_RB_DEPTH_PITCH, RB_DEPTH_PITCH) << 3;
        dc.stencil_en = !!(sc & A3XX_RB_STENCIL_CONTROL_STENCIL_ENABLE);
        dc.stencil_bf = !!(sc & A3XX_RB_STENCIL_CONTROL_STENCIL_ENABLE_BF);
        dc.stencil_base = (a3->reg[REG_A3XX_RB_STENCIL_INFO] & ~0x7ffu) << 1;
        dc.stencil_pitch = FLD(REG_A3XX_RB_STENCIL_PITCH, RB_STENCIL_PITCH) << 3;
        dc.sfunc[0] = FLDV(sc, RB_STENCIL_CONTROL_FUNC); dc.sfail[0] = FLDV(sc, RB_STENCIL_CONTROL_FAIL);
        dc.szpass[0] = FLDV(sc, RB_STENCIL_CONTROL_ZPASS); dc.szfail[0] = FLDV(sc, RB_STENCIL_CONTROL_ZFAIL);
        dc.sfunc[1] = FLDV(sc, RB_STENCIL_CONTROL_FUNC_BF); dc.sfail[1] = FLDV(sc, RB_STENCIL_CONTROL_FAIL_BF);
        dc.szpass[1] = FLDV(sc, RB_STENCIL_CONTROL_ZPASS_BF); dc.szfail[1] = FLDV(sc, RB_STENCIL_CONTROL_ZFAIL_BF);
        dc.sref[0] = FLDV(srm0, RB_STENCILREFMASK_STENCILREF); dc.smask[0] = FLDV(srm0, RB_STENCILREFMASK_STENCILMASK);
        dc.swmask[0] = FLDV(srm0, RB_STENCILREFMASK_STENCILWRITEMASK);
        dc.sref[1] = FLDV(srm1, RB_STENCILREFMASK_BF_STENCILREF); dc.smask[1] = FLDV(srm1, RB_STENCILREFMASK_BF_STENCILMASK);
        dc.swmask[1] = FLDV(srm1, RB_STENCILREFMASK_BF_STENCILWRITEMASK);
        dc.stencil_ro = dc.stencil_en && !dc.stencil_bf &&
                        (dc.swmask[0] == 0 || (dc.sfail[0] == STENCIL_KEEP && dc.szpass[0] == STENCIL_KEEP));
        if (dc.stencil_en) { g_diag_stencil_draws++; }
        {
            uint32_t lim = (dc.depth_base > dc.color.base) ? dc.depth_base : GMEM_SIZE;
            dc.bin_h = dc.color.pitch ? (int)((lim - dc.color.base) / dc.color.pitch) : 128;
            if (!dc.color.gmem) { dc.bin_h = 1 << 20; dc.bin_w = 1 << 20; }
        }
        dc.cull_front = !!(su & A3XX_GRAS_SU_MODE_CONTROL_CULL_FRONT); dc.cull_back = !!(su & A3XX_GRAS_SU_MODE_CONTROL_CULL_BACK);
        dc.front_cw = !!(su & A3XX_GRAS_SU_MODE_CONTROL_FRONT_CW);
        dc.fs_mrt_reg = a3->reg[REG_A3XX_SP_FS_MRT_REG(0)];
        dc.fs_mrt_rid = FLDV(dc.fs_mrt_reg, SP_FS_MRT_REG_REGID);
        dc.fs_half = !!(dc.fs_mrt_reg & A3XX_SP_FS_MRT_REG_HALF_PRECISION);
        dc.pos_regid = FLD(REG_A3XX_HLSQ_CONTROL_3_REG, HLSQ_CONTROL_3_REG_REGID);
        dc.fragcoord_reg = FLD(REG_A3XX_HLSQ_CONTROL_1_REG, HLSQ_CONTROL_1_REG_FRAGCOORDXYREGID);
        /* A3xx puts the first pixel centre at (0,0). Our edge equations
         * sample at (0.5,0.5), so shift geometry by the same half pixel. */
        vp[0] = u2f(a3->reg[REG_A3XX_GRAS_CL_VPORT_XOFFSET]) + 0.5f;
        vp[1] = u2f(a3->reg[REG_A3XX_GRAS_CL_VPORT_XSCALE]);
        vp[2] = u2f(a3->reg[REG_A3XX_GRAS_CL_VPORT_YOFFSET]) + 0.5f;
        vp[3] = u2f(a3->reg[REG_A3XX_GRAS_CL_VPORT_YSCALE]);
        vp[4] = u2f(a3->reg[REG_A3XX_GRAS_CL_VPORT_ZOFFSET]); vp[5] = u2f(a3->reg[REG_A3XX_GRAS_CL_VPORT_ZSCALE]);
    }
    if (a3->reg[REG_A3XX_SP_FS_LENGTH_REG] & 0x1ff) {
        fs.ncode = a3_shader_code(6, REG_A3XX_SP_FS_OBJ_OFFSET_REG, REG_A3XX_SP_FS_CTRL_REG0,
                                  REG_A3XX_SP_FS_OBJ_START_REG, REG_A3XX_SP_FS_LENGTH_REG, &code);
        fs.code = code; fs.cst = a3->state[6][1];
        fs.provoking_last = !!(a3->reg[REG_A3XX_PC_PRIM_VTX_CNTL] & A3XX_PC_PRIM_VTX_CNTL_PROVOKING_VTX_LAST);
        for (i = 0; i < 4; i++) {
            fs.vinterp[i] = a3->reg[REG_A3XX_VPC_VARYING_INTERP_MODE(i)];
            fs.vpsrepl[i] = a3->reg[REG_A3XX_VPC_VARYING_PS_REPL_MODE(i)];
        }
        dc.fs = &fs;
        dc.fs_prog = ir3_compile(code, fs.ncode);
        dc.fs_clear_r = MAX(dc.fs_prog->max_r, MAX(dc.pos_regid + 2, dc.fs_mrt_rid + 4));
        dc.fs_clear_h = MAX(dc.fs_prog->max_h, MAX(dc.pos_regid + 2, dc.fs_mrt_rid + 4));
        if (dc.fragcoord_reg < 250 && dc.fragcoord_reg + 4 > dc.fs_clear_r) {
            dc.fs_clear_r = dc.fragcoord_reg + 4;
        }
        if (dc.fs_clear_r > 272) { dc.fs_clear_r = 272; }
        if (dc.fs_clear_h > 272) { dc.fs_clear_h = 272; }

        dc.fs_no_kill = !dc.fs_prog->has_kill;
        fs.sam_override = false;
        /* Detect constant-color fragment shader (no bary, no sam, no kill, no fragcoord read) */
        if (!dc.fs_prog->uses_bary && !dc.fs_prog->uses_sam && !dc.fs_prog->has_kill && !dc.fs_prog->uses_rel) {
            bool reads_fc = (dc.fragcoord_reg < 60) &&
                            ((dc.fs_prog->r_live_in_lo & (0xfULL << dc.fragcoord_reg)) != 0);
            bool reads_pos = (dc.pos_regid < 62) &&
                             ((dc.fs_prog->r_live_in_lo & (0x3ULL << dc.pos_regid)) != 0);
            if (!reads_fc && !reads_pos) {
                memset(fs.r, 0, dc.fs_clear_r * 4);
                memset(fs.h, 0, dc.fs_clear_h * 4);
                fs.p[0] = fs.p[1] = fs.p[2] = fs.p[3] = false;
                fs.kill = false; fs.a0 = 0; fs.tr = false;
                fs.vv[0] = fs.vv[1] = fs.vv[2] = NULL;
                sh_run_prog(&fs, dc.fs_prog);
                const uint32_t *outregs = dc.fs_half ? (fs.h + dc.fs_mrt_rid) : (fs.r + dc.fs_mrt_rid);
                dc.const_rgba[0] = q8(u2f(outregs[0]));
                dc.const_rgba[1] = q8(u2f(outregs[1]));
                dc.const_rgba[2] = q8(u2f(outregs[2]));
                dc.const_rgba[3] = q8(u2f(outregs[3]));
                dc.fs_const_color = true;
            }
        } else if (dc.fs_prog->fast_kind == FS_FAST_VARY_COLOR &&
                   dc.fs_prog->fast_out_reg == dc.fs_mrt_rid &&
                   dc.fs_prog->fast_out_half == dc.fs_half) {
            uint32_t il = dc.fs_prog->fast_uv_inloc, k;
            bool ok_vi = true;
            for (k = 0; k < 4; k++) {
                uint32_t im = ((fs.vinterp[(il + k) >> 4] >> (((il + k) & 15) * 2)) & 3);
                if (im >= 2) { ok_vi = false; break; }
            }
            if (ok_vi) { dc.fs_fast_vary_color = true; }
        } else if (dc.fs_prog->fast_kind == FS_FAST_TEX &&
                   dc.fast_gmem_rgba && dc.have_color &&
                   dc.fs_prog->fast_out_reg == dc.fs_mrt_rid &&
                   dc.fs_prog->fast_out_half == dc.fs_half) {
            uint32_t il = dc.fs_prog->fast_uv_inloc;
            uint32_t im0 = (fs.vinterp[il >> 4] >> ((il & 15) * 2)) & 3;
            uint32_t im1 = (fs.vinterp[(il + 1) >> 4] >> (((il + 1) & 15) * 2)) & 3;
            if (im0 == 0 && im1 == 0) {
                const A3TexSlot *ts = a3_get_tex_slot(dc.fs_prog->fast_samp, dc.fs_prog->fast_tex);
                if (ts->fast_kind == 1 && ts->n_pages > 0 && ts->w > 0 && ts->h > 0 &&
                    ts->chan_map[0] < 4 && ts->chan_map[1] < 4 && ts->chan_map[2] < 4) {
                    bool ok_mul = true;
                    uint8_t mm = dc.fs_prog->fast_mul_mode;
                    if (mm == 1) {
                        float op = u2f(fs.cst[dc.fs_prog->fast_mul_cidx & 0x3fff]);
                        if (op >= 0.0f && op <= 1.0f) {
                            uint8_t op8 = q8(op);
                            if (op8 == 255) { mm = 0; }
                            else { dc.fast_tex_mul[0] = op8; }
                        } else { ok_mul = false; }
                    } else if (mm == 2) {
                        uint32_t k;
                        for (k = 0; k < 4; k++) {
                            float mv = u2f(fs.cst[(dc.fs_prog->fast_mul_cidx + k) & 0x3fff]);
                            if (mv < 0.0f || mv > 1.0f) { ok_mul = false; break; }
                            dc.fast_tex_mul[k] = q8(mv);
                        }
                    } else if (mm == 3) {
                        uint32_t ol = dc.fs_prog->fast_op_inloc;
                        uint32_t imo = (fs.vinterp[ol >> 4] >> ((ol & 15) * 2)) & 3;
                        if (imo >= 2) { ok_mul = false; }
                    }
                    if (ok_mul) {
                        dc.fs_fast_tex = true;
                        dc.fast_tex_slot = ts;
                        dc.fast_tex_mul_mode = mm;
                    }
                }
            }
        } else if (dc.fs_prog->fast_kind == FS_FAST_POINTWISE_TEX &&
                   dc.fast_gmem_rgba && dc.have_color) {
            bool reads_fc = (dc.fragcoord_reg < 60) &&
                            ((dc.fs_prog->r_live_in_lo & (0xfULL << dc.fragcoord_reg)) != 0);
            bool reads_pos = (dc.pos_regid < 62) &&
                             ((dc.fs_prog->r_live_in_lo & (0x3ULL << dc.pos_regid)) != 0);
            uint32_t il = dc.fs_prog->fast_uv_inloc;
            uint32_t im0 = (fs.vinterp[il >> 4] >> ((il & 15) * 2)) & 3;
            uint32_t im1 = (fs.vinterp[(il + 1) >> 4] >> (((il + 1) & 15) * 2)) & 3;
            if (!reads_fc && !reads_pos && im0 == 0 && im1 == 0) {
                const A3TexSlot *ts = a3_get_tex_slot(dc.fs_prog->fast_samp, dc.fs_prog->fast_tex);
                if (ts->n_pages > 0 && ts->w > 0 && ts->h > 0 &&
                    ((ts->fast_kind == 1 && ts->chan_map[0] < 4 && ts->chan_map[1] < 4 && ts->chan_map[2] < 4) ||
                     ts->fast_kind == 2)) {
                    g_pw_gen++;
                    if (unlikely(g_pw_gen == 0)) {
                        memset(g_pw_lut, 0, sizeof(g_pw_lut));
                        memset(g_pw_a8_gen, 0, sizeof(g_pw_a8_gen));
                        g_pw_gen = 1;
                    }
                    dc.fs_fast_pw = true;
                    dc.fast_tex_slot = ts;
                    dc.pw_zero_val = (ts->fast_kind == 2) ? pw_eval_a8(&dc, ts, 0) : pw_eval_rgba(&dc, 0, 0, 0, 0);
                    dc.pw_zero_noop = (dc.pw_zero_val == 0) && (dc.blend_fast != BLEND_FAST_NONE) &&
                                      !dc.zwrite && (!dc.stencil_en || dc.stencil_ro) &&
                                      (ts->fast_kind == 2 || ts->chan_map[3] < 4);
                    if (ts->fast_kind == 2) {
                        g_pw_a8_gen[0] = g_pw_gen;
                        g_pw_a8_val[0] = dc.pw_zero_val;
                    }
                }
            }
        }
    } else {
        dc.fs_no_kill = true;
    }
    {
        bool clipdis = !!(a3->reg[REG_A3XX_GRAS_CL_CLIP_CNTL] & A3XX_GRAS_CL_CLIP_CNTL_CLIP_DISABLE);
        switch (prim) {
        case DI_PT_TRILIST:
            for (i = 0; i + 2 < nidx; i += 3) { raster_tri(&dc, &vt[i], &vt[i + 1], &vt[i + 2], vp, clipdis); }
            break;
        case DI_PT_TRISTRIP:
            for (i = 0; i + 2 < nidx; i++) {
                if (i & 1) { raster_tri(&dc, &vt[i + 1], &vt[i], &vt[i + 2], vp, clipdis); }
                else { raster_tri(&dc, &vt[i], &vt[i + 1], &vt[i + 2], vp, clipdis); }
            }
            break;
        case DI_PT_TRIFAN:
            for (i = 1; i + 1 < nidx; i++) { raster_tri(&dc, &vt[0], &vt[i], &vt[i + 1], vp, clipdis); }
            break;
        case DI_PT_RECTLIST:
            g_diag_rect_draws++;
            if (nidx % 3 == 0 && nidx != 2) {
                for (i = 0; i + 2 < nidx; i += 3) {
                    GVtx v3 = vt[i];
                    uint32_t k;
                    for (k = 0; k < 4; k++) { v3.pos[k] = vt[i + 1].pos[k] + vt[i + 2].pos[k] - vt[i].pos[k]; }
                    for (k = 0; k < NVAR; k++) { v3.var[k] = vt[i + 1].var[k] + vt[i + 2].var[k] - vt[i].var[k]; }
                    raster_tri(&dc, &vt[i], &vt[i + 1], &vt[i + 2], vp, true);
                    raster_tri(&dc, &vt[i + 1], &v3, &vt[i + 2], vp, true);
                }
            } else {
                for (i = 0; i + 1 < nidx; i += 2) {
                    GVtx c1 = vt[i], c2 = vt[i + 1], a = vt[i], b = vt[i + 1];
                    uint32_t k;
                    a.pos[0] = c2.pos[0]; b.pos[0] = c1.pos[0];
                    a.pos[1] = c1.pos[1]; b.pos[1] = c2.pos[1];
                    for (k = 8; k + 1 < NVAR; k += 2) {
                        a.var[k] = c2.var[k]; a.var[k + 1] = c1.var[k + 1];
                        b.var[k] = c1.var[k]; b.var[k + 1] = c2.var[k + 1];
                    }
                    raster_tri(&dc, &c1, &a, &c2, vp, true);
                    raster_tri(&dc, &c1, &c2, &b, vp, true);
                }
            }
            break;
        default:
            if (a3->ndraws < 40 || g_diag) {
                static uint32_t seen_prim;
                if (!(seen_prim & (1u << (prim & 31)))) {
                    seen_prim |= 1u << (prim & 31);
                    fprintf(stderr, "[a3xx] unsupported primitive %u (nidx=%u)\n", prim, nidx);
                }
            }
            break;
        }
    }
    if (unlikely(g_prof)) { g_prof_fs_us += g_get_monotonic_time() - tf0; }
    if (unlikely(a3->trace)) {
        fprintf(stderr, "[a3xx] DRAW#%u fr=%u mode=%u prim=%u n=%u tris=%u frags=%u nonblack=%u last=%.2f,%.2f,%.2f,%.2f\n",
                a3->ndraws, a3->frames_resolved, mode, prim, nidx, g_ntri, g_nfrag, g_nnonblack,
                g_lastcol[0], g_lastcol[1], g_lastcol[2], g_lastcol[3]);
    }
    if (vt != g_vt_static) { g_free(vt); }
}

/* Fast GMEM -> memory resolve, and fast-clear */
static void a3_resolve(const GVtx *vt, int nv, uint32_t cc)
{
    uint32_t mode = FLDV(cc, RB_COPY_CONTROL_MODE);
    uint32_t gbase = cc & 0xffffc000u;
    uint32_t dbase = (a3->reg[REG_A3XX_RB_COPY_DEST_BASE] & ~0xfu) << 1;
    uint32_t dpitch = (a3->reg[REG_A3XX_RB_COPY_DEST_PITCH] & 0xffffffffu) << 5;
    uint32_t di = a3->reg[REG_A3XX_RB_COPY_DEST_INFO];
    uint32_t bi = a3->reg[REG_A3XX_RB_MRT_BUF_INFO(0)];
    int sfmt = FLDV(bi, RB_MRT_BUF_INFO_COLOR_FORMAT), dfmt = FLDV(di, RB_COPY_DEST_INFO_FORMAT);
    int sswap = FLDV(bi, RB_MRT_BUF_INFO_COLOR_SWAP), dswap = FLDV(di, RB_COPY_DEST_INFO_SWAP);
    uint32_t spitch = FLDV(bi, RB_MRT_BUF_INFO_COLOR_BUF_PITCH) << 5;
    uint32_t wo = a3->reg[REG_A3XX_RB_WINDOW_OFFSET];
    int ox = FLDV(wo, RB_WINDOW_OFFSET_X), oy = FLDV(wo, RB_WINDOW_OFFSET_Y);
    uint32_t scr_tl = a3->reg[REG_A3XX_GRAS_SC_WINDOW_SCISSOR_TL], scr_br = a3->reg[REG_A3XX_GRAS_SC_WINDOW_SCISSOR_BR];
    int sx0 = FLDV(scr_tl, GRAS_SC_WINDOW_SCISSOR_TL_X), sy0 = FLDV(scr_tl, GRAS_SC_WINDOW_SCISSOR_TL_Y);
    int sx1 = FLDV(scr_br, GRAS_SC_WINDOW_SCISSOR_BR_X), sy1 = FLDV(scr_br, GRAS_SC_WINDOW_SCISSOR_BR_Y);
    float vpx0 = u2f(a3->reg[REG_A3XX_GRAS_CL_VPORT_XOFFSET]), vpxs = u2f(a3->reg[REG_A3XX_GRAS_CL_VPORT_XSCALE]);
    float vpy0 = u2f(a3->reg[REG_A3XX_GRAS_CL_VPORT_YOFFSET]), vpys = u2f(a3->reg[REG_A3XX_GRAS_CL_VPORT_YSCALE]);
    int x0, y0, x1, y1, x, y;
    Surf src, dst;
    float c[4];
    uint32_t cmask = FLDV(di, RB_COPY_DEST_INFO_COMPONENT_ENABLE);

    if (nv < 2) { return; }
    {
        float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
        int i;
        for (i = 0; i < nv && i < 4; i++) {
            float w = vt[i].pos[3] ? vt[i].pos[3] : 1;
            float px = vpx0 + vpxs * vt[i].pos[0] / w;
            float py = vpy0 + vpys * vt[i].pos[1] / w;
            if (px < minx) { minx = px; } if (px > maxx) { maxx = px; }
            if (py < miny) { miny = py; } if (py > maxy) { maxy = py; }
        }
        x0 = (int)floorf(minx + 0.5f); x1 = (int)floorf(maxx + 0.5f) - 1;
        y0 = (int)floorf(miny + 0.5f); y1 = (int)floorf(maxy + 0.5f) - 1;
    }
    if (x0 < sx0) { x0 = sx0; } if (y0 < sy0) { y0 = sy0; }
    if (x1 > sx1) { x1 = sx1; } if (y1 > sy1) { y1 = sy1; }
    if (x0 > x1 || y0 > y1) { return; }

    if (unlikely(a3->ndraws < 60 || a3->trace)) {
        fprintf(stderr, "[a3xx] RESOLVE mode=%u rect=%d,%d-%d,%d gmem=%x dest=%08x pitch=%u fmt %d->%d swap %d->%d off=%d,%d cc=%08x tile=%u\n",
                mode, x0, y0, x1, y1, gbase, dbase, dpitch, sfmt, dfmt, sswap, dswap, ox, oy, cc, (unsigned)FLDV(di, RB_COPY_DEST_INFO_TILE));
    }
    memset(&src, 0, sizeof(src)); memset(&dst, 0, sizeof(dst));
    src.gmem = true; src.base = gbase; src.pitch = spitch; src.fmt = sfmt; src.cpp = fmt_cpp(sfmt); src.swap = sswap;
    dst.gmem = false; dst.base = dbase; dst.pitch = dpitch; dst.fmt = dfmt; dst.cpp = fmt_cpp(dfmt); dst.swap = dswap;
    dst.tiled = FLDV(di, RB_COPY_DEST_INFO_TILE) == 1;
    if (dst.tiled) { g_diag_tiled_draws++; }

    if (mode == RB_COPY_CLEAR) {
        uint32_t dw0 = a3->reg[REG_A3XX_RB_CLEAR_COLOR_DW0];
        uint32_t dbase_g = (a3->reg[REG_A3XX_RB_DEPTH_INFO] & ~0x7ffu) << 1;
        uint32_t dpitch_g = FLD(REG_A3XX_RB_DEPTH_PITCH, RB_DEPTH_PITCH) << 3;
        if (dbase_g && gbase == dbase_g && dpitch_g) {
            int lx0 = MAX(0, x0 - ox), lx1 = x1 - ox;
            int ly0 = MAX(0, y0 - oy), ly1 = y1 - oy;
            for (y = ly0; y <= ly1; y++) {
                uint32_t row = gbase + (uint32_t)y * dpitch_g + (uint32_t)lx0 * 4;
                int cnt = lx1 - lx0 + 1;
                if (cnt > 0 && row + (uint32_t)cnt * 4 <= GMEM_SIZE) {
                    uint32_t *p = (uint32_t *)(a3_gmem + row);
                    for (x = 0; x < cnt; x++) { p[x] = dw0; }
                }
            }
            return;
        }
        uint32_t eff_mask = cmask ? cmask : 0xf;
        if (sfmt == RB_R8G8B8A8_UNORM && eff_mask == 0xf) {
            uint8_t b0 = dw0 & 0xff, b1 = (dw0 >> 8) & 0xff, b2 = (dw0 >> 16) & 0xff, b3 = (dw0 >> 24) & 0xff;
            uint8_t px[4];
            switch (sswap) {
            case WXYZ: px[0] = b2; px[1] = b1; px[2] = b0; px[3] = b3; break;
            case ZYXW: px[0] = b3; px[1] = b0; px[2] = b1; px[3] = b2; break;
            case XYZW: px[0] = b3; px[1] = b2; px[2] = b1; px[3] = b0; break;
            default:   px[0] = b0; px[1] = b1; px[2] = b2; px[3] = b3; break;
            }
            uint32_t packed;
            memcpy(&packed, px, 4);
            int lx0 = MAX(0, x0 - ox), lx1 = x1 - ox;
            int ly0 = MAX(0, y0 - oy), ly1 = y1 - oy;
            for (y = ly0; y <= ly1; y++) {
                uint32_t row = gbase + (uint32_t)y * spitch + (uint32_t)lx0 * 4;
                int cnt = lx1 - lx0 + 1;
                if (cnt > 0 && row + (uint32_t)cnt * 4 <= GMEM_SIZE) {
                    if (packed == 0) {
                        memset(a3_gmem + row, 0, (size_t)cnt * 4);
                    } else {
                        uint32_t *p = (uint32_t *)(a3_gmem + row);
                        for (x = 0; x < cnt; x++) { p[x] = packed; }
                    }
                }
            }
            return;
        }
        {
            float cl[4] = { (dw0 & 0xff) * INV255, ((dw0 >> 8) & 0xff) * INV255,
                            ((dw0 >> 16) & 0xff) * INV255, ((dw0 >> 24) & 0xff) * INV255 };
            for (y = y0; y <= y1; y++) { for (x = x0; x <= x1; x++) { px_write(&src, x - ox, y - oy, cl, eff_mask); } }
        }
        return;
    }

    if (mode != RB_COPY_RESOLVE && mode != 3) { return; }
    if (dst.base == 0) { return; }
    {
        int binw = FLD(REG_A3XX_RB_RENDER_CONTROL, RB_RENDER_CONTROL_BIN_WIDTH) << 5;
        uint32_t dbase_g = (a3->reg[REG_A3XX_RB_DEPTH_INFO] & ~0x7ffu) << 1;
        uint32_t lim = (dbase_g > gbase) ? dbase_g : GMEM_SIZE;
        int binh = spitch ? (int)((lim - gbase) / spitch) : 128;
        if (binw <= 0) { binw = 128; }
        if (x0 < ox) { x0 = ox; } if (y0 < oy) { y0 = oy; }
        if (x1 > ox + binw - 1) { x1 = ox + binw - 1; }
        if (y1 > oy + binh - 1) { y1 = oy + binh - 1; }
    }
    if (x0 > x1 || y0 > y1) { return; }

    /* Ultra-fast linear resolve: direct row memcpy from GMEM to host RAM pages */
    if (likely(sfmt == dfmt && sswap == dswap && cmask == 0xf && !dst.tiled)) {
        uint32_t row_bytes = (uint32_t)(x1 - x0 + 1) * (uint32_t)src.cpp;
        for (y = y0; y <= y1; y++) {
            uint32_t soff = gbase + (uint32_t)(y - oy) * spitch + (uint32_t)(x0 - ox) * (uint32_t)src.cpp;
            uint32_t dva = dbase + (uint32_t)y * dpitch + (uint32_t)x0 * (uint32_t)dst.cpp;
            if (unlikely(soff + row_bytes > GMEM_SIZE)) { continue; }
            const uint8_t *sp = a3_gmem + soff;
            uint32_t rem = row_bytes;
            while (rem) {
                uint32_t chunk = MIN(rem, 0x1000u - (dva & 0xfffu));
                uint8_t *hp = a3_xlate_host(dva);
                if (likely(hp)) {
                    memcpy(hp, sp, chunk);
                } else {
                    gpu_wr(dva, sp, chunk);
                }
                sp += chunk; dva += chunk; rem -= chunk;
            }
        }
    } else if (sfmt == RB_R8G8B8A8_UNORM && dfmt == RB_R8G8B8A8_UNORM && cmask == 0xf && !dst.tiled) {
        /* Fast RGBA8888 resolve with channel swap */
        static const uint8_t r_lut[4][4] = {
            { 0, 1, 2, 3 }, { 2, 1, 0, 3 }, { 1, 2, 3, 0 }, { 3, 2, 1, 0 }
        };
        static const uint8_t w_lut[4][4] = {
            { 0, 1, 2, 3 }, { 2, 1, 0, 3 }, { 3, 0, 1, 2 }, { 3, 2, 1, 0 }
        };
        uint8_t m0 = r_lut[sswap & 3][w_lut[dswap & 3][0]];
        uint8_t m1 = r_lut[sswap & 3][w_lut[dswap & 3][1]];
        uint8_t m2 = r_lut[sswap & 3][w_lut[dswap & 3][2]];
        uint8_t m3 = r_lut[sswap & 3][w_lut[dswap & 3][3]];
        for (y = y0; y <= y1; y++) {
            uint32_t soff = gbase + (uint32_t)(y - oy) * spitch + (uint32_t)(x0 - ox) * 4;
            uint32_t dva = dbase + (uint32_t)y * dpitch + (uint32_t)x0 * 4;
            for (x = x0; x <= x1; x++, soff += 4, dva += 4) {
                if (unlikely(soff + 4 > GMEM_SIZE)) { break; }
                const uint8_t *sp = a3_gmem + soff;
                uint8_t outb[4] = { sp[m0], sp[m1], sp[m2], sp[m3] };
                uint8_t *hp = a3_xlate_host(dva);
                if (likely(hp && ((dva & 0xfff) <= 0xffc))) { memcpy(hp, outb, 4); }
                else { gpu_wr(dva, outb, 4); }
            }
        }
    } else {
        for (y = y0; y <= y1; y++) {
            for (x = x0; x <= x1; x++) {
                px_read(&src, x - ox, y - oy, c);
                px_write(&dst, x, y, c, cmask);
            }
        }
    }
    a3->frames_resolved++;
}
