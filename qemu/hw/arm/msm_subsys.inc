/*
 * Qualcomm MSM8226 Subsystem Emulation:
 *   1. PIL-Q6V5-MSS RMB (@0xfc820000) -> boots unmodified mba + modem PIL cleanly
 *   2. SMP2P (SMEM items 435 = Modem->Apps, 443 = ADSP->Apps, APCS IPC bits 0x40/0x400)
 *   3. Generalized Multi-Edge SMD Engine (Edge 15 RPM, Edge 0 Modem, Edge 1 ADSP)
 *      exposing IPCRTR, DATA5..14/40_CNTL (/dev/smdcntl0..8), and SENSOR (/dev/smd_sns_adsp)
 *   4. MSM IPC Router v1/v2 wire protocol (HELLO, NEW_SERVER, RESUME_TX, DATA)
 *   5. QMUX framing over DATA*_CNTL -> dispatches into msm_qmi_modem.inc
 *   6. Sensor SMR/QMI transport over SENSOR & ADSP IPCRTR -> dispatches into msm_qmi_sensors.inc
 */

#define MSM_RMB_BASE     0xfc820000
#define SMD_MAX_CHANS    32

#define SMD_EDGE_MODEM   0
#define SMD_EDGE_ADSP    1
#define SMD_EDGE_RPM     15

#define SMD_SS_FLUSHING       3
#define SMD_SS_RESET          5
#define SMD_SS_RESET_OPENING  6

typedef enum {
    SMD_ROLE_RPM = 0,
    SMD_ROLE_IPCRTR,
    SMD_ROLE_QMUX,
    SMD_ROLE_SENSOR,
} SmdRole;

typedef struct SmdChan {
    bool     used;
    uint32_t cid;
    uint32_t edge;
    uint32_t info_item;
    uint32_t fifo_item;
    uint32_t info_size;
    uint32_t fifo_size;
    SmdRole  role;
    char     name[20];
    uint8_t  rxbuf[16384];
    uint32_t rxlen;
} SmdChan;

typedef struct MsmSubsysState {
    /* PIL-Q6V5-MSS RMB (@0xfc820000) */
    uint32_t rmb_mba_image;
    uint32_t rmb_pbl_status;
    uint32_t rmb_mba_cmd;
    uint32_t rmb_mba_status;
    uint32_t rmb_pmi_meta;
    uint32_t rmb_pmi_code_start;
    uint32_t rmb_pmi_code_len;
    bool     modem_booted;
    bool     adsp_booted;

    /* IRQs */
    qemu_irq smd_modem_irq;   /* SPI 25 (0x19) */
    qemu_irq smsm_modem_irq;  /* SPI 26 (0x1a) */
    qemu_irq smp2p_modem_irq; /* SPI 27 (0x1b) */
    qemu_irq smd_adsp_irq;    /* SPI 156 (0x9c) */
    qemu_irq smsm_adsp_irq;   /* SPI 157 (0x9d) */
    qemu_irq smp2p_adsp_irq;  /* SPI 158 (0x9e) */

    /* SMEM offsets for SMP2P inbound items */
    uint32_t smp2p_modem_off; /* SMEM item 435 */
    uint32_t smp2p_adsp_off;  /* SMEM item 443 */

    /* Multi-edge SMD channels */
    SmdChan  chans[SMD_MAX_CHANS];
    int      nchans;
    uint32_t alloc_tbl_off;

    /* IPC Router state */
    uint32_t   ipcrtr_ver[2];   /* 0=modem(node 0), 1=adsp(node 5) */
    bool       ipcrtr_hello_sent[2];
    bool       ipcrtr_hello_acked[2];
    int        ipcrtr_hello_retries[2];
    bool       rmtfs_pinged;
    QEMUTimer *ipcrtr_hello_timer[2];

    bool     trace_smd;
    bool     trace_qmi;
    bool     trace_sns;
} MsmSubsysState;

static MsmSubsysState g_subsys;

/* Forward declarations for QMI Modem & Sensor handlers (in msm_qmi_*.inc) */
static void qmi_modem_handle_qmux(SmdChan *c, const uint8_t *pkt, uint32_t len);
static void qmi_modem_handle_ipcrtr(uint32_t svc_id, uint32_t dst_port,
                                    uint32_t src_node, uint32_t src_port,
                                    const uint8_t *qmi, uint32_t len);
static void qmi_release_ipcrtr_client(uint32_t edge, uint32_t node, uint32_t port);
static void qmi_sensors_handle_smd(SmdChan *c, const uint8_t *pkt, uint32_t len);
static void qmi_sensors_handle_ipcrtr(uint32_t edge, uint32_t svc_id, uint32_t dst_port,
                                      uint32_t src_node, uint32_t src_port,
                                      const uint8_t *qmi, uint32_t len);

/* ------------------------------------------------------------------ */
/* Helpers: raise edge IRQs & send SMD packets                        */
/* ------------------------------------------------------------------ */

static void msm_pulse_irq(qemu_irq irq)
{
    if (irq) {
        qemu_set_irq(irq, 1);
        qemu_set_irq(irq, 0);
    }
}

static qemu_irq smd_edge_irq(uint32_t edge)
{
    switch (edge) {
    case SMD_EDGE_RPM:   return g_smem ? g_smem->rpm_irq : NULL;
    case SMD_EDGE_MODEM: return g_subsys.smd_modem_irq;
    case SMD_EDGE_ADSP:  return g_subsys.smd_adsp_irq;
    default: return NULL;
    }
}

static SmdChan *smd_find_chan(uint32_t edge, const char *name)
{
    for (int i = 0; i < g_subsys.nchans; i++) {
        if (g_subsys.chans[i].edge == edge &&
            strcmp(g_subsys.chans[i].name, name) == 0) {
            return &g_subsys.chans[i];
        }
    }
    return NULL;
}

static bool smd_send_pkt(SmdChan *c, const uint8_t *data, uint32_t len)
{
    MsmSmemState *s = g_smem;
    if (!s || !c || !c->used) { return false; }

    uint32_t toc = SMEM_TOC + c->info_item * 16;
    uint32_t ftoc = SMEM_TOC + c->fifo_item * 16;
    if (!smem_rd(s, toc) || !smem_rd(s, ftoc)) { return false; }

    uint32_t info_off  = smem_rd(s, toc + 4);
    uint32_t info_size = smem_rd(s, toc + 8);
    uint32_t fifo_off  = smem_rd(s, ftoc + 4);
    uint32_t fifo_half = smem_rd(s, ftoc + 8) / 2;
    uint32_t mask      = fifo_half - 1;

    SmdHalf rx_half;
    rx_half.word = (info_size == 0x58);
    rx_half.base = info_off + info_size / 2;

    if (smd_f(s, rx_half, 0) != SMD_SS_OPENED) {
        return false;
    }

    uint32_t total = 20 + len;
    uint32_t rhead = smd_f(s, rx_half, 10);
    uint32_t rtail = smd_f(s, rx_half, 9);
    uint32_t used  = (rhead - rtail) & mask;
    uint32_t avail = (fifo_half - 1) - used;
    if (total > avail) {
        if (g_subsys.trace_smd) {
            fprintf(stderr, "[smd] %s RX FIFO full (need %u, avail %u)\n",
                    c->name, total, avail);
        }
        return false;
    }

    uint8_t hdr[20];
    memset(hdr, 0, sizeof(hdr));
    stl_le_p(hdr, len);

    for (uint32_t i = 0; i < 20; i++) {
        s->mem[fifo_off + fifo_half + ((rhead + i) & mask)] = hdr[i];
    }
    for (uint32_t i = 0; i < len; i++) {
        s->mem[fifo_off + fifo_half + ((rhead + 20 + i) & mask)] = data[i];
    }
    smd_set(s, rx_half, 10, (rhead + total) & mask);
    smd_set(s, rx_half, 5, 1); /* HEAD flag */
    msm_pulse_irq(smd_edge_irq(c->edge));
    return true;
}

/* ------------------------------------------------------------------ */
/* MSM IPC Router v1/v2 over IPCRTR (Edge 0 = Modem node 1,           */
/* Edge 1 = ADSP node 2)                                              */
/* ------------------------------------------------------------------ */

#define IPC_RTR_TYPE_DATA          1
#define IPC_RTR_TYPE_HELLO         2
#define IPC_RTR_TYPE_BYE           3
#define IPC_RTR_TYPE_NEW_SERVER    4
#define IPC_RTR_TYPE_REMOVE_SERVER 5
#define IPC_RTR_TYPE_REMOVE_CLIENT 6
#define IPC_RTR_TYPE_RESUME_TX     7

#define IPC_RTR_CTRL_PORT          0x0000ffffU

typedef struct {
    uint32_t svc_id;
    uint32_t inst_id;
    uint32_t port_id;
} IpcRtrSvcDef;

static const IpcRtrSvcDef k_modem_svcs[] = {
    { 0x01, 0x00, 10 }, /* WDS */
    { 0x02, 0x00, 11 }, /* DMS */
    { 0x03, 0x00, 12 }, /* NAS */
    { 0x05, 0x00, 13 }, /* WMS */
    { 0x09, 0x02, 14 }, /* VOICE v2 */
    { 0x0B, 0x00, 15 }, /* UIM */
    { 0x10, 0x02, 16 }, /* LOC v2 */
    { 0x11, 0x00, 17 }, /* SAR */
    { 0x17, 0x00, 18 }, /* DFS */
    { 0x18, 0x00, 19 }, /* TS */
    { 0x1A, 0x00, 20 }, /* TMD */
    { 0x22, 0x00, 21 }, /* COEX */
    /* Also expose true ADSP QMI Sensor services on global IPC Router.
     * Note: sensordaemon on APPS hosts 0x10f (REG2), 0x118 (TIME2), and
     * 0x111..0x12b (RV/Quat/Grav/Orient/etc.), so do NOT advertise colliding IDs. */
    { 0x100, 0x01, 40 }, /* SNS_SMGR */
    { 0x104, 0x01, 41 }, /* SNS_SAM_AMD */
    { 0x105, 0x01, 42 }, /* SNS_SAM_RMD */
    { 0x106, 0x01, 43 }, /* SNS_SAM_VMD */
    { 0x125, 0x01, 44 }, /* SNS_SAM_PED */
    { 0x126, 0x01, 45 }, /* SNS_SAM_PAM */
    { 0x128, 0x01, 46 }, /* SNS_SAM_SMD */
    { 0x129, 0x01, 47 }, /* SNS_SAM_CMC */
    { 0x107, 0x01, 48 }, /* SNS_DEBUG_SVC (required by sensordaemon sns_debug_mr_init!) */
    { 0x108, 0x01, 49 }, /* SNS_DIAG_DSPS_SVC (required by sensordaemon sns_debug_mr_init!) */
    { 0x10d, 0x01, 50 }, /* SNS_SMGR_INTERNAL_SVC */
    { 0x01f, 0x01, 51 }, /* SNS_OEM_1_SVC (LG Pedometer / Activity) */
    { 0x02d, 0x01, 53 }, /* LG on-wrist */
    { 0x02e, 0x01, 54 }, /* LG gesture */
    { 0x02c, 0x01, 52 }, /* SNS_OEM_4_SVC (LG Multi-sensor Accel & PPG / HRM) */
};

static const IpcRtrSvcDef k_adsp_svcs[] = {
    { 0x100, 0x01, 10 }, /* SNS_SMGR */
    { 0x104, 0x01, 11 }, /* SNS_SAM_AMD */
    { 0x105, 0x01, 12 }, /* SNS_SAM_RMD */
    { 0x106, 0x01, 13 }, /* SNS_SAM_VMD */
    { 0x125, 0x01, 14 }, /* SNS_SAM_PED */
    { 0x126, 0x01, 15 }, /* SNS_SAM_PAM */
    { 0x128, 0x01, 16 }, /* SNS_SAM_SMD */
    { 0x129, 0x01, 17 }, /* SNS_SAM_CMC */
    { 0x107, 0x01, 18 }, /* SNS_DEBUG_SVC */
    { 0x108, 0x01, 19 }, /* SNS_DIAG_DSPS_SVC */
    { 0x10d, 0x01, 20 }, /* SNS_SMGR_INTERNAL_SVC */
    { 0x01f, 0x01, 21 }, /* SNS_OEM_1_SVC */
    { 0x02d, 0x01, 23 }, /* LG on-wrist */
    { 0x02e, 0x01, 24 }, /* LG gesture */
    { 0x02c, 0x01, 22 }, /* SNS_OEM_4_SVC */
};

static bool ipcrtr_send_raw(uint32_t edge, uint32_t type,
                            uint32_t src_node, uint32_t src_port,
                            uint32_t dst_node, uint32_t dst_port,
                            const uint8_t *payload, uint32_t plen)
{
    SmdChan *c = smd_find_chan(edge, "IPCRTR");
    if (!c) { return false; }

    int idx = (edge == SMD_EDGE_MODEM) ? 0 : 1;
    uint32_t ver = g_subsys.ipcrtr_ver[idx] ? g_subsys.ipcrtr_ver[idx] : 1;
    uint8_t buf[8192];
    uint32_t pad = (4 - (plen & 3)) & 3;

    if (ver == 1) {
        if (32 + plen + pad > sizeof(buf)) { return false; }
        stl_le_p(buf + 0,  1);        /* version */
        stl_le_p(buf + 4,  type);
        stl_le_p(buf + 8,  src_node);
        stl_le_p(buf + 12, src_port);
        stl_le_p(buf + 16, 0);        /* confirm_rx */
        stl_le_p(buf + 20, plen);
        stl_le_p(buf + 24, dst_node);
        stl_le_p(buf + 28, dst_port);
        if (plen) { memcpy(buf + 32, payload, plen); }
        if (pad)  { memset(buf + 32 + plen, 0, pad); }
        return smd_send_pkt(c, buf, 32 + plen + pad);
    } else {
        /* IPC Router v2 header (16 bytes) */
        if (16 + plen + pad > sizeof(buf)) { return false; }
        buf[0] = 2;                   /* version */
        buf[1] = (uint8_t)type;
        buf[2] = 0;                   /* confirm_rx */
        buf[3] = (uint8_t)pad;        /* opt_hdr / pad */
        stl_le_p(buf + 4, plen);
        stw_le_p(buf + 8,  (uint16_t)src_node);
        stw_le_p(buf + 10, (uint16_t)src_port);
        stw_le_p(buf + 12, (uint16_t)dst_node);
        stw_le_p(buf + 14, (uint16_t)dst_port);
        if (plen) { memcpy(buf + 16, payload, plen); }
        if (pad)  { memset(buf + 16 + plen, 0, pad); }
        return smd_send_pkt(c, buf, 16 + plen + pad);
    }
}

/* MSM8226 Linux 3.4 IPC Router Node IDs:
 *   IPC_ROUTER_NID_LOCAL (APPS) = 1
 *   MODEM                       = 0
 *   ADSP                        = 5
 */
#define IPC_RTR_NID_MODEM          0
#define IPC_RTR_NID_APPS           1
#define IPC_RTR_NID_ADSP           5

static inline uint32_t ipcrtr_edge_nid(uint32_t edge)
{
    return (edge == SMD_EDGE_MODEM) ? IPC_RTR_NID_MODEM : IPC_RTR_NID_ADSP;
}

static bool ipcrtr_send_data(uint32_t edge, uint32_t src_port,
                             uint32_t dst_node, uint32_t dst_port,
                             const uint8_t *payload, uint32_t plen)
{
    return ipcrtr_send_raw(edge, IPC_RTR_TYPE_DATA,
                           ipcrtr_edge_nid(edge), src_port, dst_node, dst_port,
                           payload, plen);
}

static void ipcrtr_advertise_services(uint32_t edge)
{
    uint32_t our_node = ipcrtr_edge_nid(edge);
    const IpcRtrSvcDef *list = (edge == SMD_EDGE_MODEM) ? k_modem_svcs : k_adsp_svcs;
    size_t count = (edge == SMD_EDGE_MODEM) ? ARRAY_SIZE(k_modem_svcs) : ARRAY_SIZE(k_adsp_svcs);

    for (size_t i = 0; i < count; i++) {
        uint8_t msg[20];
        /* Only advertise fallback sensors if ADSP has not come up. */
        if (edge == SMD_EDGE_MODEM && g_subsys.ipcrtr_hello_acked[1] &&
            list[i].port_id >= 40) {
            continue;
        }
        stl_le_p(msg + 0,  IPC_RTR_TYPE_NEW_SERVER);
        stl_le_p(msg + 4,  list[i].svc_id);
        stl_le_p(msg + 8,  list[i].inst_id);
        stl_le_p(msg + 12, our_node);
        stl_le_p(msg + 16, list[i].port_id);
        ipcrtr_send_raw(edge, IPC_RTR_TYPE_NEW_SERVER,
                        our_node, IPC_RTR_CTRL_PORT,
                        IPC_RTR_NID_APPS, IPC_RTR_CTRL_PORT, msg, sizeof(msg));
    }
}

static void ipcrtr_handle_pkt(SmdChan *c, const uint8_t *pkt, uint32_t len)
{
    int idx = (c->edge == SMD_EDGE_MODEM) ? 0 : 1;
    uint32_t our_node = ipcrtr_edge_nid(c->edge);
    uint32_t ver, type, src_node, src_port, dst_node, dst_port, confirm_rx, plen;
    const uint8_t *payload;

    if (len < 16) { return; }
    if (ldl_le_p(pkt) == 1 && len >= 32) {
        ver        = 1;
        type       = ldl_le_p(pkt + 4);
        src_node   = ldl_le_p(pkt + 8);
        src_port   = ldl_le_p(pkt + 12);
        confirm_rx = ldl_le_p(pkt + 16);
        plen       = ldl_le_p(pkt + 20);
        dst_node   = ldl_le_p(pkt + 24);
        dst_port   = ldl_le_p(pkt + 28);
        payload    = pkt + 32;
        if (32 + plen > len) { plen = len - 32; }
    } else if (pkt[0] == 2) {
        ver        = 2;
        type       = pkt[1];
        confirm_rx = pkt[2];
        plen       = ldl_le_p(pkt + 4);
        src_node   = lduw_le_p(pkt + 8);
        src_port   = lduw_le_p(pkt + 10);
        dst_node   = lduw_le_p(pkt + 12);
        dst_port   = lduw_le_p(pkt + 14);
        payload    = pkt + 16;
        if (16 + plen > len) { plen = len - 16; }
    } else {
        if (g_subsys.trace_smd) {
            fprintf(stderr, "[ipcrtr edge=%u] unknown pkt len=%u w0=%08x\n",
                    c->edge, len, ldl_le_p(pkt));
        }
        return;
    }

    g_subsys.ipcrtr_ver[idx] = ver;
    if (g_subsys.trace_smd) {
        fprintf(stderr, "[ipcrtr edge=%u] v%u type=%u src=%u:%u dst=%u:%u len=%u crx=%u\n",
                c->edge, ver, type, src_node, src_port, dst_node, dst_port, plen, confirm_rx);
    }

    if (type == IPC_RTR_TYPE_REMOVE_CLIENT && plen >= 12) {
        qmi_release_ipcrtr_client(c->edge, ldl_le_p(payload + 4),
                                 ldl_le_p(payload + 8));
        return;
    }
    if (type == IPC_RTR_TYPE_HELLO) {
        g_subsys.ipcrtr_hello_acked[idx] = true;
        if (g_subsys.ipcrtr_hello_timer[idx]) {
            timer_del(g_subsys.ipcrtr_hello_timer[idx]);
        }
        if (!g_subsys.ipcrtr_hello_sent[idx]) {
            uint8_t hmsg[20];
            memset(hmsg, 0, sizeof(hmsg));
            stl_le_p(hmsg + 0, IPC_RTR_TYPE_HELLO);
            stl_le_p(hmsg + 4, 0x00000001);
            ipcrtr_send_raw(c->edge, IPC_RTR_TYPE_HELLO,
                            our_node, IPC_RTR_CTRL_PORT,
                            IPC_RTR_NID_APPS, IPC_RTR_CTRL_PORT, hmsg, sizeof(hmsg));
            g_subsys.ipcrtr_hello_sent[idx] = true;
        }
        ipcrtr_advertise_services(c->edge);
        return;
    }

    if (type == IPC_RTR_TYPE_NEW_SERVER && plen >= 20) {
        uint32_t ns_svc  = ldl_le_p(payload + 4);
        uint32_t ns_inst = ldl_le_p(payload + 8);
        uint32_t ns_node = ldl_le_p(payload + 12);
        uint32_t ns_port = ldl_le_p(payload + 16);
        if (g_subsys.trace_smd) {
            fprintf(stderr, "[ipcrtr edge=%u] APPS NEW_SERVER svc=0x%x inst=0x%x node=%u port=%u\n",
                    c->edge, ns_svc, ns_inst, ns_node, ns_port);
        }
        /* When /sbin/rmt_storage registers RMTFS (svc 0x0e), send QMI_RMTFS_OPEN_REQ
         * ("/boot/modem_fs1") so rmt_storage_open_cb emits rmt_storage-ready ->
         * starts irsc-util -> qmuxd -> netmgrd -> PmWsfDaemon (TelephonyInterfaceLayer)! */
        if (ns_svc == 0x0e && !g_subsys.rmtfs_pinged) {
            static const char path[] = "/boot/modem_fs1";
            uint8_t req[64];
            uint16_t plen_str = (uint16_t)strlen(path);
            uint16_t tlv_len  = 3 + plen_str; /* QMI_IDL_STRING: type(1) + len(2) + raw ASCII */
            req[0] = 0x00; /* QMI REQUEST */
            stw_le_p(req + 1, 1);          /* tx_id = 1 */
            stw_le_p(req + 3, 0x0001);     /* QMI_RMTFS_OPEN_REQ */
            stw_le_p(req + 5, tlv_len);
            req[7] = 0x01;                 /* TLV 0x01: path (raw QMI string, no len byte) */
            stw_le_p(req + 8, plen_str);
            memcpy(req + 10, path, plen_str);
            g_subsys.rmtfs_pinged = true;
            if (g_subsys.trace_smd) {
                fprintf(stderr, "[rmtfs] sending QMI_RMTFS_OPEN_REQ to %u:%u\n", ns_node, ns_port);
            }
            ipcrtr_send_data(c->edge, 30, ns_node, ns_port, req, 7 + tlv_len);
        }
        return;
    }

    if (type == IPC_RTR_TYPE_DATA) {
        if (confirm_rx) {
            uint8_t rmsg[20];
            memset(rmsg, 0, sizeof(rmsg));
            stl_le_p(rmsg + 0, IPC_RTR_TYPE_RESUME_TX);
            /* Kernel process_resume_tx_msg looks up remote port (our_node, dst_port)
             * to reset tx_quota_cnt=0 and wake all blocked local senders! */
            stl_le_p(rmsg + 4, our_node);
            stl_le_p(rmsg + 8, dst_port);
            ipcrtr_send_raw(c->edge, IPC_RTR_TYPE_RESUME_TX,
                            our_node, IPC_RTR_CTRL_PORT,
                            src_node, IPC_RTR_CTRL_PORT, rmsg, sizeof(rmsg));
        }

        if (dst_port == 30 && g_subsys.trace_smd) {
            fprintf(stderr, "[rmtfs] RESP (%u bytes):", plen);
            for (uint32_t i = 0; i < plen && i < 32; i++) {
                fprintf(stderr, " %02x", payload[i]);
            }
            fprintf(stderr, "\n");
        }
        /* Map dst_port -> svc_id */
        const IpcRtrSvcDef *list = (c->edge == SMD_EDGE_MODEM) ? k_modem_svcs : k_adsp_svcs;
        size_t count = (c->edge == SMD_EDGE_MODEM) ? ARRAY_SIZE(k_modem_svcs) : ARRAY_SIZE(k_adsp_svcs);
        uint32_t svc_id = 0xffffffffu;
        for (size_t i = 0; i < count; i++) {
            if (list[i].port_id == dst_port) {
                svc_id = list[i].svc_id;
                break;
            }
        }
        if (svc_id != 0xffffffffu) {
            if (svc_id >= 0x100 || svc_id == 0x01f || (svc_id >= 0x02c && svc_id <= 0x02e)) {
                qmi_sensors_handle_ipcrtr(c->edge, svc_id, dst_port, src_node, src_port, payload, plen);
            } else {
                qmi_modem_handle_ipcrtr(svc_id, dst_port, src_node, src_port, payload, plen);
            }
        }
    }
}

static void ipcrtr_hello_timer_cb(void *opaque)
{
    uint32_t edge = (uint32_t)(uintptr_t)opaque;
    int idx = (edge == SMD_EDGE_MODEM) ? 0 : 1;
    uint32_t our_node = ipcrtr_edge_nid(edge);
    uint8_t hmsg[20];

    if (g_subsys.ipcrtr_hello_acked[idx]) { return; }
    if (++g_subsys.ipcrtr_hello_retries[idx] > 4) { return; }
    memset(hmsg, 0, sizeof(hmsg));
    stl_le_p(hmsg + 0, IPC_RTR_TYPE_HELLO);
    stl_le_p(hmsg + 4, 0x00000001);
    g_subsys.ipcrtr_ver[idx] = 1;
    if (g_subsys.trace_smd) {
        fprintf(stderr, "[ipcrtr edge=%u] sending delayed HELLO (nid=%u -> 1)\n",
                edge, our_node);
    }
    ipcrtr_send_raw(edge, IPC_RTR_TYPE_HELLO,
                    our_node, IPC_RTR_CTRL_PORT,
                    IPC_RTR_NID_APPS, IPC_RTR_CTRL_PORT, hmsg, sizeof(hmsg));
    g_subsys.ipcrtr_hello_sent[idx] = true;
    /* Retry every 500ms until kernel replies with HELLO */
    if (g_subsys.ipcrtr_hello_timer[idx]) {
        timer_mod(g_subsys.ipcrtr_hello_timer[idx],
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 500000000LL);
    }
}

/* ------------------------------------------------------------------ */
/* Generalized Multi-Edge SMD Kick                                    */
/* ------------------------------------------------------------------ */

static void smd_kick_chan(SmdChan *c)
{
    MsmSmemState *s = g_smem;
    if (!s || !c || !c->used) { return; }

    uint32_t toc  = SMEM_TOC + c->info_item * 16;
    uint32_t ftoc = SMEM_TOC + c->fifo_item * 16;
    if (!smem_rd(s, toc) || !smem_rd(s, ftoc)) { return; }

    uint32_t info_off  = smem_rd(s, toc + 4);
    uint32_t info_size = smem_rd(s, toc + 8);
    uint32_t fifo_off  = smem_rd(s, ftoc + 4);
    uint32_t fifo_half = smem_rd(s, ftoc + 8) / 2;
    uint32_t mask      = fifo_half - 1;
    SmdHalf tx_half, rx_half;
    bool raise = false;

    tx_half.word = rx_half.word = (info_size == 0x58);
    tx_half.base = info_off;
    rx_half.base = info_off + info_size / 2;

    uint32_t astate = smd_f(s, tx_half, 0);
    uint32_t rstate = smd_f(s, rx_half, 0);

    /* State machine handshake:
     *   OPENING -> remote OPENED (with DSR=1, CTS=1, CD=1 for smd_pkt!)
     *   CLOSING / FLUSHING / RESET -> remote CLOSED
     *   RESET_OPENING -> remote OPENED
     */
    if ((astate == SMD_SS_OPENING || astate == SMD_SS_RESET_OPENING) &&
        rstate != SMD_SS_OPENED) {
        smd_set(s, rx_half, 0, SMD_SS_OPENED);
        smd_set(s, rx_half, 1, 1); /* DSR */
        smd_set(s, rx_half, 2, 1); /* CTS */
        smd_set(s, rx_half, 3, 1); /* CD  */
        smd_set(s, rx_half, 7, 1); /* STATE_F */
        c->rxlen = 0;
        raise = true;
        if (g_subsys.trace_smd) {
            fprintf(stderr, "[smd] edge=%u chan=%s OPENED\n", c->edge, c->name);
        }
        if (c->role == SMD_ROLE_IPCRTR) {
            int idx = (c->edge == SMD_EDGE_MODEM) ? 0 : 1;
            g_subsys.ipcrtr_hello_retries[idx] = 0;
            g_subsys.ipcrtr_hello_sent[idx] = false;
            g_subsys.ipcrtr_hello_acked[idx] = false;
            if (g_subsys.ipcrtr_hello_timer[idx]) {
                timer_mod(g_subsys.ipcrtr_hello_timer[idx],
                          qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 250000000LL);
            }
        }
    } else if ((astate == SMD_SS_CLOSING || astate == SMD_SS_FLUSHING ||
                astate == SMD_SS_RESET) && rstate != SMD_SS_CLOSED) {
        smd_set(s, rx_half, 0, SMD_SS_CLOSED);
        smd_set(s, rx_half, 1, 0);
        smd_set(s, rx_half, 2, 0);
        smd_set(s, rx_half, 3, 0);
        smd_set(s, rx_half, 7, 1);
        c->rxlen = 0;
        raise = true;
    }

    /* Drain Apps TX FIFO (first half) */
    uint32_t head = smd_f(s, tx_half, 10);
    uint32_t tail = smd_f(s, tx_half, 9);
    if (head != tail && astate == SMD_SS_OPENED) {
        uint32_t n = (head - tail) & mask;
        uint32_t prev = c->rxlen;
        for (uint32_t i = 0; i < n && c->rxlen < sizeof(c->rxbuf); i++) {
            c->rxbuf[c->rxlen++] = s->mem[fifo_off + ((tail + i) & mask)];
        }
        smd_set(s, tx_half, 9, head & mask);
        smd_set(s, tx_half, 6, 1); /* TAIL_F */
        raise = true;
        if (g_subsys.trace_smd && c->role != SMD_ROLE_RPM) {
            fprintf(stderr, "[smd] edge=%u chan=%s RX %u bytes:", c->edge, c->name, n);
            for (uint32_t i = 0; i < n && i < 28; i++) {
                fprintf(stderr, " %02x", c->rxbuf[prev + i]);
            }
            fprintf(stderr, "\n");
        }
    }

    /* Process complete SMD packets (20-byte header {plen,0,0,0,0} + payload) */
    while (c->rxlen >= 20) {
        uint32_t plen = ldl_le_p(c->rxbuf);
        uint32_t total = 20 + plen;
        if (plen > sizeof(c->rxbuf) - 20) {
            /* Resync if garbage */
            c->rxlen = 0;
            break;
        }
        if (c->rxlen < total) {
            break;
        }
        uint8_t payload_copy[16384];
        memcpy(payload_copy, c->rxbuf + 20, plen);
        memmove(c->rxbuf, c->rxbuf + total, c->rxlen - total);
        c->rxlen -= total;

        switch (c->role) {
        case SMD_ROLE_RPM: {
            uint8_t pkt[20];
            stl_le_p(pkt + 0,  0x006b6361); /* 'ack' */
            stl_le_p(pkt + 4,  12);
            stl_le_p(pkt + 8,  0x64697172); /* 'rqid' */
            stl_le_p(pkt + 12, 4);
            stl_le_p(pkt + 16, plen >= 12 ? ldl_le_p(payload_copy + 8) : 0);
            smd_send_pkt(c, pkt, sizeof(pkt));
            break;
        }
        case SMD_ROLE_IPCRTR:
            ipcrtr_handle_pkt(c, payload_copy, plen);
            break;
        case SMD_ROLE_QMUX:
            qmi_modem_handle_qmux(c, payload_copy, plen);
            break;
        case SMD_ROLE_SENSOR:
            qmi_sensors_handle_smd(c, payload_copy, plen);
            break;
        }
    }

    if (raise) {
        msm_pulse_irq(smd_edge_irq(c->edge));
    }
}

static void smd_kick_edge(uint32_t edge)
{
    for (int i = 0; i < g_subsys.nchans; i++) {
        if (g_subsys.chans[i].edge == edge) {
            smd_kick_chan(&g_subsys.chans[i]);
        }
    }
}

/* ------------------------------------------------------------------ */
/* SMSM (SMEM item 85 = SMEM_SMSM_SHARED_STATE, APCS IPC bit 0x2000)  */
/* ------------------------------------------------------------------ */

#define SMEM_SMSM_SHARED_STATE      85
#define SMSM_INIT                   0x00000001u
#define SMSM_A2_POWER_CONTROL       0x00000002u
#define SMSM_SMDINIT                0x00000008u
#define SMSM_A2_POWER_CONTROL_ACK   0x00000800u

static uint32_t msm_smsm_get_off(void)
{
    MsmSmemState *s = g_smem;
    if (!s) { return 0; }
    uint32_t toc = SMEM_TOC + SMEM_SMSM_SHARED_STATE * 16;
    if (smem_rd(s, toc)) {
        return smem_rd(s, toc + 4);
    }
    return msm_smem_alloc_item(s, SMEM_SMSM_SHARED_STATE, 8 * 4);
}

static void msm_smsm_set_modem_bits(uint32_t set_bits, uint32_t clr_bits)
{
    MsmSmemState *s = g_smem;
    uint32_t off = msm_smsm_get_off();
    if (!s || !off) { return; }
    uint32_t old_v = smem_rd(s, off + 4); /* entry 1 = SMSM_MODEM_STATE */
    uint32_t new_v = (old_v & ~clr_bits) | set_bits;
    smem_wr(s, off + 4, new_v);
    if (g_subsys.trace_smd) {
        fprintf(stderr, "[smsm] MODEM state 0x%08x -> 0x%08x\n", old_v, new_v);
    }
    msm_pulse_irq(g_subsys.smsm_modem_irq);
}

static void msm_smsm_handle_apps_kick(void)
{
    MsmSmemState *s = g_smem;
    uint32_t off = msm_smsm_get_off();
    if (!s || !off) { return; }
    uint32_t apps = smem_rd(s, off + 0); /* entry 0 = SMSM_APPS_STATE */
    uint32_t set_b = g_subsys.modem_booted ? (SMSM_INIT | SMSM_A2_POWER_CONTROL | SMSM_SMDINIT) : 0;
    uint32_t clr_b = 0;
    if (apps & SMSM_A2_POWER_CONTROL) {
        set_b |= SMSM_A2_POWER_CONTROL_ACK;
    } else {
        clr_b |= SMSM_A2_POWER_CONTROL_ACK;
    }
    if (g_subsys.trace_smd) {
        fprintf(stderr, "[smsm] APPS kick apps_state=0x%08x\n", apps);
    }
    msm_smsm_set_modem_bits(set_b, clr_b);
}

/* ------------------------------------------------------------------ */
/* Qualcomm SPS / A2 BAM Controller (@0xf9984000 & @0xfc834000)       */
/* ------------------------------------------------------------------ */

#define MSM_SPS_BAM_BASE    0xf9984000u
#define MSM_SPS_BAM_SIZE    0x00020000u
#define MSM_A2_BAM_BASE     0xfc834000u
#define MSM_A2_BAM_SIZE     0x00007000u
#define BAM_MAX_PIPES       20
#define BAM_MAX_EES         4

typedef struct MsmBamPipe {
    uint32_t ctrl;
    uint32_t irq_stts;
    uint32_t irq_en;
    uint32_t evnt_reg;
    uint32_t sw_ofsts;
    uint32_t desc_fifo_addr;
    uint32_t fifo_sizes;
    uint32_t evnt_gen_trshld;
} MsmBamPipe;

typedef struct MsmBamState {
    const char *name;
    bool        is_a2;
    uint32_t    num_pipes;
    qemu_irq    irq;
    bool        irq_level;

    uint32_t    ctrl;
    uint32_t    desc_cnt_trshld;
    uint32_t    irq_en;
    uint32_t    irq_stts;
    uint32_t    cnfg_bits;
    uint32_t    irq_srcs_msk_ee[BAM_MAX_EES];
    MsmBamPipe  pipes[BAM_MAX_PIPES];

    /* A2 BAM_DMUX pending remote OPEN channel queue (Modem -> Apps on DL pipe 5) */
    uint8_t     dmux_open_q[32];
    uint32_t    dmux_open_head;
    uint32_t    dmux_open_tail;
    uint32_t    dmux_open_mask;
} MsmBamState;

static MsmBamState g_sps_bam;
static MsmBamState g_a2_bam;

static void bam_dmux_queue_open(MsmBamState *b, uint8_t ch)
{
    if (ch < 32 && (b->dmux_open_mask & (1u << ch))) {
        return;
    }
    if (((b->dmux_open_tail + 1) & 31) != b->dmux_open_head) {
        b->dmux_open_q[b->dmux_open_tail] = ch;
        b->dmux_open_tail = (b->dmux_open_tail + 1) & 31;
        if (ch < 32) {
            b->dmux_open_mask |= (1u << ch);
        }
    }
}

static uint32_t bam_compute_irq_srcs(MsmBamState *b)
{
    uint32_t srcs = 0;
    for (uint32_t p = 0; p < b->num_pipes; p++) {
        if (b->pipes[p].irq_stts & b->pipes[p].irq_en) {
            srcs |= (1u << p);
        }
    }
    if (b->irq_stts & b->irq_en) {
        srcs |= (1u << 31);
    }
    return srcs;
}

static void bam_update_irq(MsmBamState *b, bool force_edge)
{
    uint32_t srcs = bam_compute_irq_srcs(b);
    bool active = false;
    for (int ee = 0; ee < BAM_MAX_EES; ee++) {
        if (srcs & b->irq_srcs_msk_ee[ee]) {
            active = true;
            break;
        }
    }
    if (!b->irq) { return; }
    if (active) {
        if (force_edge || !b->irq_level) {
            qemu_set_irq(b->irq, 0);
            qemu_set_irq(b->irq, 1);
            b->irq_level = true;
        }
    } else if (b->irq_level) {
        qemu_set_irq(b->irq, 0);
        b->irq_level = false;
    }
}

static void bam_a2_process_dl_pipe(MsmBamState *b)
{
    MsmBamPipe *p = &b->pipes[5]; /* DL pipe 5: Modem -> Apps */
    uint32_t fsz = p->fifo_sizes & 0xffffu;
    if (!p->desc_fifo_addr || fsz < 8) { return; }

    bool did = false;
    while (b->dmux_open_head != b->dmux_open_tail && p->sw_ofsts != p->evnt_reg) {
        uint8_t desc[8];
        cpu_physical_memory_read(p->desc_fifo_addr + p->sw_ofsts, desc, 8);
        uint32_t buf_addr = ldl_le_p(desc + 0);
        uint8_t ch = b->dmux_open_q[b->dmux_open_head];
        b->dmux_open_head = (b->dmux_open_head + 1) & 31;

        if (buf_addr) {
            /* cmd=4 = BAM_MUX_HDR_CMD_OPEN_NO_A2_PC: opens channel with A2 PC disabled */
            uint8_t hdr[8] = { 0xfc, 0x33, 0x00, 0x04 /* OPEN_NO_A2_PC */, 0x00, ch, 0x00, 0x00 };
            cpu_physical_memory_write(buf_addr, hdr, 8);
        }
        /* Write back completed descriptor: size=8, flags=INT|EOT (0xc000) */
        stw_le_p(desc + 4, 8);
        stw_le_p(desc + 6, 0xc000);
        cpu_physical_memory_write(p->desc_fifo_addr + p->sw_ofsts, desc, 8);

        p->sw_ofsts = (p->sw_ofsts + 8) % fsz;
        did = true;
        if (g_subsys.trace_smd) {
            fprintf(stderr, "[bam_dmux] DL injected OPEN ch=%u buf=0x%08x sw_ofst=0x%x\n",
                    ch, buf_addr, p->sw_ofsts);
        }
    }
    if (did) {
        p->irq_stts |= 0x21u; /* PRCSD_DESC | TRNSFR_END */
        bam_update_irq(b, true);
    }
}

static void bam_a2_process_ul_pipe(MsmBamState *b)
{
    MsmBamPipe *p = &b->pipes[4]; /* UL pipe 4: Apps -> Modem */
    uint32_t fsz = p->fifo_sizes & 0xffffu;
    if (!p->desc_fifo_addr || fsz < 8) { return; }

    bool did = false;
    int guard = 0;
    while (p->sw_ofsts != p->evnt_reg && guard++ < 256) {
        uint8_t desc[8];
        cpu_physical_memory_read(p->desc_fifo_addr + p->sw_ofsts, desc, 8);
        uint32_t buf_addr = ldl_le_p(desc + 0);
        uint16_t buf_size = lduw_le_p(desc + 4);
        if (buf_addr && buf_size >= 8) {
            uint8_t hdr[8];
            cpu_physical_memory_read(buf_addr, hdr, 8);
            uint16_t magic = lduw_le_p(hdr + 0);
            uint8_t cmd = hdr[3];
            uint8_t ch  = hdr[5];
            uint16_t plen = lduw_le_p(hdr + 6);
            if (g_subsys.trace_smd) {
                fprintf(stderr, "[bam_dmux] UL magic=0x%04x cmd=%u ch=%u len=%u\n",
                        magic, cmd, ch, plen);
            }
            if (magic == 0x33fc && (cmd == 1 || cmd == 4)) {
                bam_dmux_queue_open(b, ch);
            }
        }
        p->sw_ofsts = (p->sw_ofsts + 8) % fsz;
        did = true;
    }
    if (did) {
        p->irq_stts |= 0x21u; /* PRCSD_DESC | TRNSFR_END */
        bam_update_irq(b, true);
        bam_a2_process_dl_pipe(b);
    }
}

static uint64_t msm_bam_read(void *opaque, hwaddr off, unsigned size)
{
    MsmBamState *b = opaque;
    if (off < 0x0800) {
        switch (off) {
        case 0x0000: return b->ctrl;
        case 0x0004: return 0x04000405u; /* rev=0x05 (BAM-NDP/Lite), NUM_EES=4 */
        case 0x0008: return b->desc_cnt_trshld;
        case 0x0014: return b->irq_stts;
        case 0x001c: return b->irq_en;
        case 0x003c: return b->num_pipes;
        case 0x007c: return b->cnfg_bits;
        default:     return 0;
        }
    }
    if (off >= 0x0800 && off < 0x1000) {
        uint32_t ee = (off - 0x0800) >> 7;
        uint32_t reg = (off - 0x0800) & 0x7fu;
        if (ee >= BAM_MAX_EES) { return 0; }
        uint32_t srcs = bam_compute_irq_srcs(b);
        if (reg == 0x00) { return srcs & b->irq_srcs_msk_ee[ee]; }
        if (reg == 0x04) { return b->irq_srcs_msk_ee[ee]; }
        if (reg == 0x08) { return srcs; }
        return 0;
    }
    if (off >= 0x1000) {
        uint32_t pid = (off - 0x1000) >> 12;
        uint32_t preg = (off - 0x1000) & 0xfffu;
        if (pid >= b->num_pipes) { return 0; }
        MsmBamPipe *p = &b->pipes[pid];
        switch (preg) {
        case 0x000: return p->ctrl;
        case 0x010: return p->irq_stts;
        case 0x018: return p->irq_en;
        case 0x800: return p->sw_ofsts;        /* BAM_P_SW_OFSTS (HW processed offset) */
        case 0x818: return p->evnt_reg;        /* BAM_P_EVNT_REG (SW write offset) */
        case 0x81c: return p->desc_fifo_addr;
        case 0x820: return p->fifo_sizes;
        case 0x828: return p->evnt_gen_trshld;
        default:    return 0;
        }
    }
    return 0;
}

static void msm_bam_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    MsmBamState *b = opaque;
    uint32_t v = (uint32_t)val;

    if (off < 0x0800) {
        switch (off) {
        case 0x0000:
            if (v & 1u) { /* SW_RST: reset BAM state & clear SW_RST immediately */
                b->irq_stts = 0;
                memset(b->pipes, 0, sizeof(b->pipes));
                v &= ~1u;
            }
            b->ctrl = v;
            break;
        case 0x0008: b->desc_cnt_trshld = v; break;
        case 0x0018: b->irq_stts &= ~v; bam_update_irq(b, false); break;
        case 0x001c: b->irq_en = v; bam_update_irq(b, false); break;
        case 0x007c: b->cnfg_bits = v; break;
        }
        return;
    }
    if (off >= 0x0800 && off < 0x1000) {
        uint32_t ee = (off - 0x0800) >> 7;
        uint32_t reg = (off - 0x0800) & 0x7fu;
        if (ee < BAM_MAX_EES && reg == 0x04) {
            b->irq_srcs_msk_ee[ee] = v;
            if (g_subsys.trace_smd && b->is_a2) {
                fprintf(stderr, "[a2-bam] IRQ_SRCS_MSK_EE(%u) = 0x%08x\n", ee, v);
            }
            bam_update_irq(b, false);
        }
        return;
    }
    if (off >= 0x1000) {
        uint32_t pid = (off - 0x1000) >> 12;
        uint32_t preg = (off - 0x1000) & 0xfffu;
        if (pid >= b->num_pipes) { return; }
        MsmBamPipe *p = &b->pipes[pid];
        switch (preg) {
        case 0x000:
            p->ctrl = v;
            if (g_subsys.trace_smd && b->is_a2) {
                fprintf(stderr, "[a2-bam] P%u_CTRL = 0x%08x\n", pid, v);
            }
            break;
        case 0x004: /* BAM_P_RST */
            if (v & 1u) {
                p->sw_ofsts = 0;
                p->evnt_reg = 0;
                p->irq_stts = 0;
                bam_update_irq(b, false);
            }
            break;
        case 0x014: /* BAM_P_IRQ_CLR */
            p->irq_stts &= ~v;
            bam_update_irq(b, false);
            break;
        case 0x018: /* BAM_P_IRQ_EN */
            p->irq_en = v;
            bam_update_irq(b, false);
            break;
        case 0x818: /* BAM_P_EVNT_REG (SW write offset) */
            p->evnt_reg = v & 0xffffu;
            if (b->is_a2) {
                if (pid == 4) {
                    bam_a2_process_ul_pipe(b);
                } else if (pid == 5) {
                    bam_a2_process_dl_pipe(b);
                }
            }
            break;
        case 0x81c: p->desc_fifo_addr = v; break;
        case 0x820: p->fifo_sizes = v; break;
        case 0x828: p->evnt_gen_trshld = v; break;
        }
    }
}

static const MemoryRegionOps msm_bam_ops = {
    .read = msm_bam_read, .write = msm_bam_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* ------------------------------------------------------------------ */
/* SMP2P Inbound Items (435 = Modem->Apps, 443 = ADSP->Apps)          */
/* ------------------------------------------------------------------ */

static void smp2p_write_inbound(uint32_t smem_off, uint16_t local_pid, uint32_t bits)
{
    MsmSmemState *s = g_smem;
    if (!s || !smem_off) { return; }

    smem_wr(s, smem_off + 0x00, 0x504d5324);              /* "$SMP" */
    smem_wr(s, smem_off + 0x04, 1);                       /* version=1, features=0 */
    smem_wr(s, smem_off + 0x08, (uint32_t)local_pid);     /* local_pid, remote_pid=0 (APPS) */
    smem_wr(s, smem_off + 0x0c, 16u | (1u << 16));        /* total=16, valid=1 */
    smem_wr(s, smem_off + 0x10, 0);                       /* flags */
    memset(s->mem + smem_off + 0x14, 0, 16);
    memcpy(s->mem + smem_off + 0x14, "slave-kernel", 12);
    smem_wr(s, smem_off + 0x24, bits);
}

/* Forward declaration */
static void smd_add_chan(MsmSmemState *s, const char *name, uint32_t edge,
                         uint32_t fifo_size, SmdRole role);

static void msm_subsys_signal_online(uint32_t remote_pid)
{
    MsmSmemState *s = g_smem;
    if (!s) { return; }

    if (remote_pid == 1) {
        if (!g_subsys.modem_booted) {
            g_subsys.modem_booted = true;
            /* Modem firmware creates its SMD channels & SMP2P item after PIL boot */
            smd_add_chan(s, "IPCRTR",      SMD_EDGE_MODEM, 32768, SMD_ROLE_IPCRTR);
            smd_add_chan(s, "DATA5_CNTL",  SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA6_CNTL",  SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA7_CNTL",  SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA8_CNTL",  SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA9_CNTL",  SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA12_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA13_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA14_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA15_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA16_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA17_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA23_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA24_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA25_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA26_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA27_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA28_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA29_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA30_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA31_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            smd_add_chan(s, "DATA40_CNTL", SMD_EDGE_MODEM,  8192, SMD_ROLE_QMUX);
            g_subsys.smp2p_modem_off = msm_smem_alloc_item(s, 435, 0x154);
            if (g_subsys.trace_smd) {
                fprintf(stderr, "[subsys] MODEM online: registered SMD & SMP2P\n");
            }
            /* Signal SMSM_A2_POWER_CONTROL on SMSM_MODEM_STATE -> triggers bam_dmux bam_init()! */
            msm_smsm_set_modem_bits(SMSM_INIT | SMSM_A2_POWER_CONTROL | SMSM_SMDINIT, 0);
        }
        /* bit 1 = ERR_READY, bit 2 = PROXY_UNVOTE */
        smp2p_write_inbound(g_subsys.smp2p_modem_off, 1, 0x06);
        msm_pulse_irq(g_subsys.smp2p_modem_irq);
        /* Kick SMD modem edge so kernel scans & discovers all modem channels */
        msm_pulse_irq(g_subsys.smd_modem_irq);
    } else if (remote_pid == 2) {
        if (!g_subsys.adsp_booted) {
            g_subsys.adsp_booted = true;
            /* ADSP firmware creates its SMD channels & SMP2P item after PIL boot */
            smd_add_chan(s, "IPCRTR",      SMD_EDGE_ADSP,  32768, SMD_ROLE_IPCRTR);
            smd_add_chan(s, "SENSOR",      SMD_EDGE_ADSP,  32768, SMD_ROLE_SENSOR);
            g_subsys.smp2p_adsp_off = msm_smem_alloc_item(s, 443, 0x154);
            if (g_subsys.trace_smd) {
                fprintf(stderr, "[subsys] ADSP online: registered SMD & SMP2P\n");
            }
        }
        smp2p_write_inbound(g_subsys.smp2p_adsp_off, 2, 0x06);
        msm_pulse_irq(g_subsys.smp2p_adsp_irq);
        msm_pulse_irq(g_subsys.smd_adsp_irq);
    }
}

/* Called from msm_ipc_write (@0xf9011008) for all APCS IPC bits */
static void msm_subsys_ipc_write(uint32_t val)
{
    if (val & 0x0001u) { smd_kick_edge(SMD_EDGE_RPM); }
    if (val & 0x1000u) { smd_kick_edge(SMD_EDGE_MODEM); }
    if (val & 0x2000u) { msm_smsm_handle_apps_kick(); }
    if (val & 0x0100u) { smd_kick_edge(SMD_EDGE_ADSP); }
    if ((val & 0x0040u) && g_subsys.modem_booted && g_subsys.smp2p_modem_off) {
        smp2p_write_inbound(g_subsys.smp2p_modem_off, 1, 0x06);
        msm_pulse_irq(g_subsys.smp2p_modem_irq);
    }
    if ((val & 0x0400u) && g_subsys.adsp_booted && g_subsys.smp2p_adsp_off) {
        smp2p_write_inbound(g_subsys.smp2p_adsp_off, 2, 0x06);
        msm_pulse_irq(g_subsys.smp2p_adsp_irq);
    }
}

/* ------------------------------------------------------------------ */
/* PIL-Q6V5-MSS RMB (@0xfc820000, size 0x20)                          */
/* ------------------------------------------------------------------ */

static uint64_t msm_rmb_read(void *opaque, hwaddr off, unsigned size)
{
    switch (off) {
    case 0x00: return g_subsys.rmb_mba_image;
    case 0x04: return g_subsys.rmb_pbl_status;
    case 0x08: return g_subsys.rmb_mba_cmd;
    case 0x0c: return g_subsys.rmb_mba_status;
    case 0x10: return g_subsys.rmb_pmi_meta;
    case 0x14: return g_subsys.rmb_pmi_code_start;
    case 0x18: return g_subsys.rmb_pmi_code_len;
    default:   return 0;
    }
}

static void msm_rmb_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    uint32_t v = (uint32_t)val;
    switch (off) {
    case 0x00: /* RMB_MBA_IMAGE: kernel starts MBA boot */
        g_subsys.rmb_mba_image = v;
        g_subsys.rmb_pbl_status = 1; /* PBL_SUCCESS */
        g_subsys.rmb_mba_status = 1; /* MBA_BOOT_COMPLETE / XPU_UNLOCKED */
        break;
    case 0x04: g_subsys.rmb_pbl_status = v; break;
    case 0x08: /* RMB_MBA_COMMAND */
        g_subsys.rmb_mba_cmd = v;
        if (v == 1) {
            g_subsys.rmb_mba_status = 3; /* STATUS_META_DATA_AUTH_SUCCESS */
        } else if (v == 2) {
            g_subsys.rmb_mba_status = 4; /* STATUS_AUTH_COMPLETE */
            msm_subsys_signal_online(1);
        }
        break;
    case 0x0c: g_subsys.rmb_mba_status = v; break;
    case 0x10:
        g_subsys.rmb_pmi_meta = v;
        if (v) { g_subsys.rmb_mba_status = 3; }
        break;
    case 0x14: g_subsys.rmb_pmi_code_start = v; break;
    case 0x18:
        g_subsys.rmb_pmi_code_len = v;
        if (v) {
            g_subsys.rmb_mba_status = 4;
            msm_subsys_signal_online(1);
        }
        break;
    }
    if (g_subsys.trace_smd) {
        fprintf(stderr, "[rmb] W %02lx <- %08x (pbl=%u mba=%u)\n",
                (unsigned long)off, v, g_subsys.rmb_pbl_status, g_subsys.rmb_mba_status);
    }
}

static const MemoryRegionOps msm_rmb_ops = {
    .read = msm_rmb_read, .write = msm_rmb_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* ------------------------------------------------------------------ */
/* SMD Channel Registration & Initialization                          */
/* ------------------------------------------------------------------ */

static void smd_add_chan(MsmSmemState *s, const char *name, uint32_t edge,
                         uint32_t fifo_size, SmdRole role)
{
    if (g_subsys.nchans >= SMD_MAX_CHANS) { return; }
    uint32_t cid = (uint32_t)g_subsys.nchans;
    SmdChan *c = &g_subsys.chans[g_subsys.nchans++];

    memset(c, 0, sizeof(*c));
    c->used      = true;
    c->cid       = cid;
    c->edge      = edge;
    c->info_item = 14 + cid;
    c->fifo_item = 338 + cid;
    c->info_size = (edge == SMD_EDGE_RPM) ? 0x58 : 0x28;
    c->fifo_size = fifo_size;
    c->role      = role;
    strncpy(c->name, name, sizeof(c->name) - 1);

    /* Write SMEM channel allocation table entry (item 13, 32 bytes each) */
    uint32_t ent = g_subsys.alloc_tbl_off + cid * 32;
    memset(s->mem + ent, 0, 32);
    strncpy((char *)(s->mem + ent), name, 19);
    smem_wr(s, ent + 0x14, cid);
    smem_wr(s, ent + 0x18, edge | (2u << 8)); /* packet channel */
    smem_wr(s, ent + 0x1c, 1);                /* ref_count */

    msm_smem_alloc_item(s, c->info_item, c->info_size);
    msm_smem_alloc_item(s, c->fifo_item, c->fifo_size);
}

static void msm_subsys_init(MemoryRegion *sysmem, DeviceState *gic)
{
    MsmSmemState *s = g_smem;

    memset(&g_subsys, 0, sizeof(g_subsys));
    g_subsys.trace_smd = getenv("MSM_SMDTRACE") != NULL;
    g_subsys.trace_qmi = getenv("MSM_QMITRACE") != NULL;
    g_subsys.trace_sns = getenv("MSM_SNSTRACE") != NULL;

    g_subsys.smd_modem_irq   = qdev_get_gpio_in(gic, 25);
    g_subsys.smsm_modem_irq  = qdev_get_gpio_in(gic, 26);
    g_subsys.smp2p_modem_irq = qdev_get_gpio_in(gic, 27);
    g_subsys.smd_adsp_irq    = qdev_get_gpio_in(gic, 156);
    g_subsys.smsm_adsp_irq   = qdev_get_gpio_in(gic, 157);
    g_subsys.smp2p_adsp_irq  = qdev_get_gpio_in(gic, 158);

    /* SMEM item 13 was already allocated in msm_smem_realize; reuse its offset
     * and register cid 0 (rpm_requests) + all Modem & ADSP channels. */
    uint32_t toc13 = SMEM_TOC + 13 * 16;
    g_subsys.alloc_tbl_off = smem_rd(s, toc13 + 4);

    /* Register cid 0 = existing rpm_requests (already allocated in SMEM!) */
    {
        SmdChan *c = &g_subsys.chans[g_subsys.nchans++];
        memset(c, 0, sizeof(*c));
        c->used      = true;
        c->cid       = 0;
        c->edge      = SMD_EDGE_RPM;
        c->info_item = 14;
        c->fifo_item = 338;
        c->info_size = 0x58;
        c->fifo_size = 8192;
        c->role      = SMD_ROLE_RPM;
        strcpy(c->name, "rpm_requests");
    }

    /* Note: Modem & ADSP SMD channels and SMP2P inbound items are dynamically
     * populated in msm_subsys_signal_online() AFTER PIL boots each subsystem
     * (just like real hardware), so early initcalls do not trigger premature
     * request_firmware() before rootfs is mounted! */

    g_subsys.ipcrtr_hello_timer[0] = timer_new_ns(
        QEMU_CLOCK_VIRTUAL, ipcrtr_hello_timer_cb, (void *)(uintptr_t)SMD_EDGE_MODEM);
    g_subsys.ipcrtr_hello_timer[1] = timer_new_ns(
        QEMU_CLOCK_VIRTUAL, ipcrtr_hello_timer_cb, (void *)(uintptr_t)SMD_EDGE_ADSP);

    /* PIL-Q6V5-MSS RMB MMIO @0xfc820000 */
    MemoryRegion *mr_rmb = g_new0(MemoryRegion, 1);
    memory_region_init_io(mr_rmb, NULL, &msm_rmb_ops, NULL, "msm-pil-rmb", 0x20);
    memory_region_add_subregion_overlap(sysmem, MSM_RMB_BASE, mr_rmb, 15);

    /* SPS BAM-DMA MMIO @0xf9984000 (SPI 94 = 0x5e) */
    memset(&g_sps_bam, 0, sizeof(g_sps_bam));
    g_sps_bam.name      = "sps-bam";
    g_sps_bam.is_a2     = false;
    g_sps_bam.num_pipes = 20;
    g_sps_bam.irq       = qdev_get_gpio_in(gic, 94);
    MemoryRegion *mr_sps = g_new0(MemoryRegion, 1);
    memory_region_init_io(mr_sps, NULL, &msm_bam_ops, &g_sps_bam,
                          "msm-sps-bam", MSM_SPS_BAM_SIZE);
    memory_region_add_subregion_overlap(sysmem, MSM_SPS_BAM_BASE, mr_sps, 15);

    /* A2 BAM MMIO @0xfc834000 (SPI 29 = 0x1d) for bam_dmux (rmnet0..7) */
    memset(&g_a2_bam, 0, sizeof(g_a2_bam));
    g_a2_bam.name      = "a2-bam";
    g_a2_bam.is_a2     = true;
    g_a2_bam.num_pipes = 6;
    g_a2_bam.irq       = qdev_get_gpio_in(gic, 29);
    for (uint8_t ch = 0; ch < 8; ch++) {
        bam_dmux_queue_open(&g_a2_bam, ch);
    }
    MemoryRegion *mr_a2 = g_new0(MemoryRegion, 1);
    memory_region_init_io(mr_a2, NULL, &msm_bam_ops, &g_a2_bam,
                          "msm-a2-bam", MSM_A2_BAM_SIZE);
    memory_region_add_subregion_overlap(sysmem, MSM_A2_BAM_BASE, mr_a2, 15);
}
