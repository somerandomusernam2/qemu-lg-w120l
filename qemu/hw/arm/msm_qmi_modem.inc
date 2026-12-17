/*
 * Qualcomm QMI Modem Hardware Emulation (over BOTH QMUX DATA*_CNTL and IPCRTR).
 *
 * Emulates QMI_CTL (0x00), QMI_WDS (0x01), QMI_DMS (0x02), QMI_NAS (0x03),
 * QMI_WMS (0x05), QMI_VOICE (0x09), QMI_UIM (0x0B), and QMI_LOC (0x10)
 * backed live by g_vhw.p (updated via QMP /machine/w120l-hw).
 *
 * Unmodified qmuxd -> netmgrd -> PmWsfDaemon (TelephonyInterfaceLayer) and
 * nyxGpsQcom talk natively to this emulated modem with ZERO OS image changes.
 */

/* ------------------------------------------------------------------ */
/* TLV Encoder / Decoder Helpers                                      */
/* ------------------------------------------------------------------ */

typedef struct QmiBuf {
    uint8_t  data[4096];
    uint32_t len;
} QmiBuf;

static void qb_put_u8(QmiBuf *b, uint8_t v)
{
    if (b->len + 1 <= sizeof(b->data)) { b->data[b->len++] = v; }
}
static void qb_put_u16(QmiBuf *b, uint16_t v)
{
    if (b->len + 2 <= sizeof(b->data)) { stw_le_p(b->data + b->len, v); b->len += 2; }
}
static void qb_put_u32(QmiBuf *b, uint32_t v)
{
    if (b->len + 4 <= sizeof(b->data)) { stl_le_p(b->data + b->len, v); b->len += 4; }
}
static void qb_put_bytes(QmiBuf *b, const void *src, uint32_t n)
{
    if (b->len + n <= sizeof(b->data)) { memcpy(b->data + b->len, src, n); b->len += n; }
}

static void qb_tlv(QmiBuf *b, uint8_t type, const void *val, uint16_t vlen)
{
    if (b->len + 3 + vlen <= sizeof(b->data)) {
        b->data[b->len++] = type;
        stw_le_p(b->data + b->len, vlen); b->len += 2;
        if (vlen) { memcpy(b->data + b->len, val, vlen); b->len += vlen; }
    }
}
static void qb_tlv_u8(QmiBuf *b, uint8_t type, uint8_t v) { qb_tlv(b, type, &v, 1); }
static void qb_tlv_u16(QmiBuf *b, uint8_t type, uint16_t v)
{
    uint8_t tmp[2]; stw_le_p(tmp, v); qb_tlv(b, type, tmp, 2);
}
static void qb_tlv_u32(QmiBuf *b, uint8_t type, uint32_t v)
{
    uint8_t tmp[4]; stl_le_p(tmp, v); qb_tlv(b, type, tmp, 4);
}
static void qb_tlv_u64(QmiBuf *b, uint8_t type, uint64_t v)
{
    uint8_t tmp[8]; stq_le_p(tmp, v); qb_tlv(b, type, tmp, 8);
}
static void qb_tlv_f32(QmiBuf *b, uint8_t type, float v)
{
    uint8_t tmp[4]; memcpy(tmp, &v, 4); qb_tlv(b, type, tmp, 4);
}
static void qb_tlv_f64(QmiBuf *b, uint8_t type, double v)
{
    uint8_t tmp[8]; memcpy(tmp, &v, 8); qb_tlv(b, type, tmp, 8);
}
static void qb_tlv_str(QmiBuf *b, uint8_t type, const char *s)
{
    qb_tlv(b, type, s, (uint16_t)strlen(s));
}
static void qb_tlv_result(QmiBuf *b, uint16_t res, uint16_t err)
{
    uint8_t tmp[4]; stw_le_p(tmp, res); stw_le_p(tmp + 2, err);
    qb_tlv(b, 0x02, tmp, 4);
}

static const uint8_t *qmi_find_tlv(const uint8_t *tlvs, uint32_t tlv_len,
                                   uint8_t want_type, uint16_t *out_len)
{
    uint32_t off = 0;
    while (off + 3 <= tlv_len) {
        uint8_t t = tlvs[off];
        uint16_t l = lduw_le_p(tlvs + off + 1);
        if (off + 3 + l > tlv_len) { break; }
        if (t == want_type) {
            if (out_len) { *out_len = l; }
            return tlvs + off + 3;
        }
        off += 3 + l;
    }
    return NULL;
}

/* ------------------------------------------------------------------ */
/* Registered Client Table (for pushing unsolicited QMI indications)  */
/* ------------------------------------------------------------------ */

#define QMI_MAX_CLIENTS 64

typedef struct QmiClient {
    bool     used;
    bool     is_ipcrtr;     /* false = QMUX over SMD chan, true = IPCRTR */
    bool     ind_enabled;   /* set true once client registers for indications */
    uint8_t  svc_id;
    uint8_t  client_id;     /* QMUX client_id */
    SmdChan *qmux_chan;
    uint32_t dst_port;      /* IPCRTR service port */
    uint32_t cli_node;      /* IPCRTR client node */
    uint32_t cli_port;      /* IPCRTR client port */
    uint16_t ind_txid;
} QmiClient;

typedef struct MsmQmiModem {
    QmiClient clients[QMI_MAX_CLIENTS];
    uint8_t   next_cid[256];

    /* Voice call live state */
    uint8_t   call_id;
    uint8_t   call_state;     /* 0=none, 1=orig, 2=incoming, 3=active, 5=alerting, 6=hold, 9=end */
    uint8_t   call_dir;       /* 1=MO, 2=MT */
    char      call_num[32];
    char      last_number[32];
    uint32_t  last_call_cmd_seq;
    uint32_t  last_sms_cmd_seq;
    uint32_t  last_sim_state;
    uint32_t  last_radio_power;
    uint32_t  last_radio_seq;
    uint32_t  sms_msg_id;

    /* GPS QMI_LOC periodic timer */
    bool      loc_active;
    uint8_t   loc_session;
    QEMUTimer *loc_timer;
} MsmQmiModem;

static MsmQmiModem g_qmi_m;

/* Send a QMI response or indication over QMUX */
static void qmi_send_qmux(SmdChan *c, uint8_t svc_id, uint8_t client_id,
                          uint8_t sdu_flags, uint16_t tx_id, uint16_t msg_id,
                          const uint8_t *tlvs, uint32_t tlv_len)
{
    uint8_t pkt[4200];
    uint32_t sdu_hdr = (svc_id == 0x00) ? 6 : 7;
    uint32_t qmux_len = 5 + sdu_hdr + tlv_len; /* excludes byte 0 (IF_TYPE) */
    if (1 + qmux_len > sizeof(pkt)) { return; }

    pkt[0] = 0x01;                     /* IF_TYPE = QMUX */
    stw_le_p(pkt + 1, (uint16_t)qmux_len);
    pkt[3] = 0x80;                     /* control_flags: from modem/service */
    pkt[4] = svc_id;
    pkt[5] = client_id;
    if (svc_id == 0x00) {
        pkt[6] = sdu_flags;            /* 0x01=RESP, 0x02=IND */
        pkt[7] = (uint8_t)tx_id;
        stw_le_p(pkt + 8, msg_id);
        stw_le_p(pkt + 10, (uint16_t)tlv_len);
        if (tlv_len) { memcpy(pkt + 12, tlvs, tlv_len); }
    } else {
        pkt[6] = sdu_flags;            /* 0x02=RESP, 0x04=IND */
        stw_le_p(pkt + 7, tx_id);
        stw_le_p(pkt + 9, msg_id);
        stw_le_p(pkt + 11, (uint16_t)tlv_len);
        if (tlv_len) { memcpy(pkt + 13, tlvs, tlv_len); }
    }
    smd_send_pkt(c, pkt, 1 + qmux_len);
}

/* Send a QMI response or indication over IPCRTR */
static void qmi_send_ipcrtr(uint32_t edge, uint32_t src_port,
                            uint32_t dst_node, uint32_t dst_port,
                            uint8_t sdu_flags, uint16_t tx_id, uint16_t msg_id,
                            const uint8_t *tlvs, uint32_t tlv_len)
{
    uint8_t pkt[4200];
    if (7 + tlv_len > sizeof(pkt)) { return; }
    pkt[0] = sdu_flags;
    stw_le_p(pkt + 1, tx_id);
    stw_le_p(pkt + 3, msg_id);
    stw_le_p(pkt + 5, (uint16_t)tlv_len);
    if (tlv_len) { memcpy(pkt + 7, tlvs, tlv_len); }
    ipcrtr_send_data(edge, src_port, dst_node, dst_port, pkt, 7 + tlv_len);
}

/* Push an unsolicited indication to EVERY registered client for svc_id */
static void qmi_broadcast_ind(uint8_t svc_id, uint16_t msg_id,
                              const uint8_t *tlvs, uint32_t tlv_len)
{
    if (g_subsys.trace_qmi) {
        fprintf(stderr, "[qmi] IND svc=0x%02x msg=0x%04x len=%u\n", svc_id, msg_id, tlv_len);
    }
    for (int i = 0; i < QMI_MAX_CLIENTS; i++) {
        QmiClient *cl = &g_qmi_m.clients[i];
        if (!cl->used || !cl->ind_enabled || cl->svc_id != svc_id) { continue; }
        uint16_t tx = ++cl->ind_txid;
        if (!tx) { tx = ++cl->ind_txid; }
        if (cl->is_ipcrtr) {
            qmi_send_ipcrtr(SMD_EDGE_MODEM, cl->dst_port, cl->cli_node, cl->cli_port,
                            0x04, tx, msg_id, tlvs, tlv_len);
        } else if (cl->qmux_chan) {
            qmi_send_qmux(cl->qmux_chan, svc_id, cl->client_id,
                          0x04, tx, msg_id, tlvs, tlv_len);
        }
    }
}

static void qmi_enable_ind_for_qmux(SmdChan *c, uint8_t svc_id, uint8_t client_id)
{
    for (int i = 0; i < QMI_MAX_CLIENTS; i++) {
        QmiClient *cl = &g_qmi_m.clients[i];
        if (cl->used && !cl->is_ipcrtr && cl->qmux_chan == c &&
            cl->svc_id == svc_id && cl->client_id == client_id) {
            cl->ind_enabled = true;
            return;
        }
    }
}

static void qmi_track_ipcrtr_client(uint8_t svc_id, uint32_t dst_port,
                                    uint32_t src_node, uint32_t src_port)
{
    for (int i = 0; i < QMI_MAX_CLIENTS; i++) {
        QmiClient *cl = &g_qmi_m.clients[i];
        if (cl->used && cl->is_ipcrtr && cl->svc_id == svc_id &&
            cl->cli_node == src_node && cl->cli_port == src_port) {
            cl->ind_enabled = true;
            return;
        }
    }
    for (int i = 0; i < QMI_MAX_CLIENTS; i++) {
        if (!g_qmi_m.clients[i].used) {
            QmiClient *cl = &g_qmi_m.clients[i];
            memset(cl, 0, sizeof(*cl));
            cl->used        = true;
            cl->is_ipcrtr   = true;
            cl->ind_enabled = true;
            cl->svc_id      = svc_id;
            cl->dst_port    = dst_port;
            cl->cli_node    = src_node;
            cl->cli_port    = src_port;
            return;
        }
    }
}

/* ------------------------------------------------------------------ */
/* Helpers: Radio tech mapping, BCD encoding, NAS/UIM/VOICE builders  */
/* ------------------------------------------------------------------ */

static uint8_t qmi_radio_if(void)
{
    switch (g_vhw.p.net_type) {
    case 1: return 0x04; /* GSM */
    case 2: return 0x05; /* UMTS */
    case 3: return 0x08; /* LTE */
    default: return 0x00; /* NO_SVC */
    }
}

static uint8_t qmi_nas_reg_state(void)
{
    if (!g_vhw.p.radio_power || !qmi_radio_if() || g_vhw.p.sim_state != 1) { return 0; }
    switch (g_vhw.p.reg_state) {
    case 1: return 1; /* REGISTERED (home) */
    case 2: return 1; /* REGISTERED (roaming) */
    case 3: return 2; /* NOT_REG_SEARCHING */
    case 4: return 3; /* REGISTRATION_DENIED */
    default: return 0; /* NOT_REGISTERED */
    }
}

static int encode_swapped_bcd(const char *digits, uint8_t *out, int max_bytes)
{
    int n = 0;
    const char *p = digits;
    while (*p && n < max_bytes) {
        while (*p && (*p < '0' || *p > '9')) { p++; }
        if (!*p) { break; }
        uint8_t d1 = (uint8_t)(*p++ - '0');
        while (*p && (*p < '0' || *p > '9')) { p++; }
        uint8_t d2 = *p ? (uint8_t)(*p++ - '0') : 0x0f;
        out[n++] = (uint8_t)(d1 | (d2 << 4));
    }
    return n;
}

static void qmi_build_serving_system_tlvs(QmiBuf *r, bool ind)
{
    uint8_t reg = qmi_nas_reg_state();
    uint8_t rif = (reg == 1) ? qmi_radio_if() : 0x00;
    uint8_t attach = (reg == 1) ? 1 : 2; /* 1=ATTACHED, 2=DETACHED */

    /* TLV 0x01: Serving System */
    QmiBuf ss = { .len = 0 };
    qb_put_u8(&ss, reg);
    qb_put_u8(&ss, attach);               /* cs_attach_state */
    qb_put_u8(&ss, (reg == 1 && g_vhw.p.data_enabled) ? 1 : 2); /* ps_attach_state */
    qb_put_u8(&ss, rif ? 2 : 0);          /* selected_network: 2 = 3GPP */
    qb_put_u8(&ss, rif ? 1 : 0);          /* num_radio_interfaces */
    if (rif) { qb_put_u8(&ss, rif); }
    qb_tlv(r, 0x01, ss.data, (uint16_t)ss.len);

    /* TLV 0x10: Roaming Indicator (0 = ON/roaming, 1 = OFF/home) */
    qb_tlv_u8(r, 0x10, (g_vhw.p.reg_state == 2) ? 0 : 1);

    /* TLV 0x11: Data Service Capabilities */
    if (reg == 1 && rif) {
        uint8_t dcap[2] = { 1, (uint8_t)(rif == 8 ? 0x0B : (rif == 5 ? 0x05 : 0x02)) };
        qb_tlv(r, 0x11, dcap, 2);
    }

    /* TLV 0x12: Current PLMN (mcc, mnc, desc_len, desc) */
    if (reg == 1) {
        QmiBuf plmn = { .len = 0 };
        uint16_t mcc = (uint16_t)atoi(g_vhw.p.mcc);
        uint16_t mnc = (uint16_t)atoi(g_vhw.p.mnc);
        size_t dlen = strlen(g_vhw.p.carrier_name);
        if (dlen > 31) { dlen = 31; }
        qb_put_u16(&plmn, mcc);
        qb_put_u16(&plmn, mnc);
        qb_put_u8(&plmn, (uint8_t)dlen);
        qb_put_bytes(&plmn, g_vhw.p.carrier_name, (uint32_t)dlen);
        qb_tlv(r, 0x12, plmn.data, (uint16_t)plmn.len);
        qb_tlv_u16(r, ind ? 0x1D : 0x1C, 0x1234);      /* LAC */
        qb_tlv_u32(r, ind ? 0x1E : 0x1D, 0x00012345);  /* Cell ID */
        if (rif == 8) { qb_tlv_u16(r, ind ? 0x25 : 0x24, 0x0100); }
        /* TLV 0x29: mnc_pcs_digit_include_status { mcc(2), mnc(2), pcs_digit(1) } */
        uint8_t mnc_pcs[5];
        stw_le_p(mnc_pcs + 0, mcc);
        stw_le_p(mnc_pcs + 2, mnc);
        mnc_pcs[4] = (strlen(g_vhw.p.mnc) >= 3) ? 1 : 0;
        qb_tlv(r, ind ? 0x29 : 0x27, mnc_pcs, 5);
    }
    /* TLV 0x22: detailed_service_info { srv_status, srv_cap, hdr_srv_status, hdr_hybrid, forbidden } */
    uint8_t dsi[5] = { (uint8_t)(reg == 1 ? 2 : 0), 3, 0, 0, 0 };
    qb_tlv(r, ind ? 0x22 : 0x21, dsi, 5);
}

static void qmi_build_nas_event_report_tlvs(QmiBuf *r)
{
    uint8_t reg = qmi_nas_reg_state();
    uint8_t rif = (reg == 1) ? qmi_radio_if() : 0x00;
    int8_t  rssi = (reg == 1) ? (int8_t)g_vhw.p.rssi_dbm : (int8_t)-125;
    int16_t rsrp = (reg == 1) ? (int16_t)g_vhw.p.rsrp_dbm : (int16_t)-140;

    /* TLV 0x10: signal_strength { int8 rssi, uint8 radio_if } */
    uint8_t ss[2] = { (uint8_t)rssi, rif };
    qb_tlv(r, 0x10, ss, 2);
    if (rif) {
        uint8_t dbm[2] = { (uint8_t)-rssi, rif };
        qb_tlv(r, 0x13, dbm, sizeof(dbm));
    }

    /* TLV 0x11: rf_band_info_list (array: u8 len=1 + { u8 rif, u16 band, u16 chan }) */
    if (rif) {
        uint8_t rf[6];
        rf[0] = 1;
        rf[1] = rif;
        stw_le_p(rf + 2, (rif == 8) ? 124 : ((rif == 5) ? 80 : 47));
        stw_le_p(rf + 4, (rif == 8) ? 2500 : 10700);
        qb_tlv(r, 0x11, rf, 6);
    }
    if (rif == 8) {
        /* Exact TLV IDs verified from libqmiservices.so IND 0x0002:
         * 0x18 = rsrq { i8, u8 }, 0x19 = lte_snr (i16), 0x1A = lte_rsrp (i16) */
        uint8_t rsrq[2] = { (uint8_t)(int8_t)-8, rif };
        qb_tlv(r, 0x18, rsrq, 2);
        qb_tlv_u16(r, 0x19, (uint16_t)150);
        qb_tlv_u16(r, 0x1A, (uint16_t)rsrp);
    }
}

static void qmi_build_sys_info_tlvs(QmiBuf *r)
{
    uint8_t reg = qmi_nas_reg_state();
    uint8_t rif = (reg == 1) ? qmi_radio_if() : 0x00;
    if (!rif) { rif = qmi_radio_if(); }
    uint8_t srv_status = (reg == 1) ? 2 : 0; /* 2 = FULL_SRV, 0 = NO_SRV */
    /* In NAS_SYS_INFO, roam_status: 0 = OFF (HOME), 1 = ON (ROAMING) */
    uint8_t roam = (g_vhw.p.reg_state == 2) ? 1 : 0;

    /* Helper to build 3GPP sys_info (GSM 0x17, WCDMA 0x18, LTE 0x19) */
    uint8_t tlv_id = (rif == 8) ? 0x19 : ((rif == 5) ? 0x18 : 0x17);
    uint8_t srv_tlv_id = (rif == 8) ? 0x14 : ((rif == 5) ? 0x13 : 0x12);

    /* Service status TLV: { srv_status, true_srv_status, is_pref_data_path } */
    uint8_t ssts[3] = { srv_status, srv_status, 1 };
    qb_tlv(r, srv_tlv_id, ssts, 3);

    /* nas_sys_info_common_type_v01 (8 bytes) + nas_threegpp_specific_sys_info_type_v01 (18 bytes) */
    QmiBuf si = { .len = 0 };
    qb_put_u8(&si, 1);                          /* srv_domain_valid */
    qb_put_u8(&si, (reg == 1) ? (g_vhw.p.data_enabled ? 3 : 1) : 0);         /* srv_domain: 3 = CS_PS */
    qb_put_u8(&si, 1);                          /* srv_capability_valid */
    qb_put_u8(&si, 3);                          /* CS_PS */
    qb_put_u8(&si, 1);                          /* roam_status_valid */
    qb_put_u8(&si, roam);
    qb_put_u8(&si, 1);                          /* forbidden_valid */
    qb_put_u8(&si, 0);
    qb_put_u8(&si, 1);                          /* lac_valid */
    qb_put_u16(&si, 0x1234);
    qb_put_u8(&si, 1);                          /* cell_id_valid */
    qb_put_u32(&si, 0x00012345);
    qb_put_u8(&si, g_vhw.p.reg_state == 4);   /* reg_reject_info_valid */
    qb_put_u8(&si, 0);                          /* reject_srv_domain */
    qb_put_u8(&si, 0);                          /* rej_cause */
    qb_put_u8(&si, 1);                          /* network_id_valid */
    /* 3-byte ASCII MCC + 3-byte ASCII MNC */
    char mcc3[3] = { '0', '0', '0' }, mnc3[3] = { '0', '0', 0xff };
    for (int i = 0; i < 3 && g_vhw.p.mcc[i]; i++) { mcc3[i] = g_vhw.p.mcc[i]; }
    for (int i = 0; i < 3 && g_vhw.p.mnc[i]; i++) { mnc3[i] = g_vhw.p.mnc[i]; }
    qb_put_bytes(&si, mcc3, 3);
    qb_put_bytes(&si, mnc3, 3);
    if (rif == 8) {
        /* LTE specific: tac_valid(1), tac(2) -> total 29 bytes */
        qb_put_u8(&si, 1); qb_put_u16(&si, 0x0100);
    } else if (rif == 5) {
        /* WCDMA specific: hs_call_status(1+1), hs_ind(1+1), psc(1+2) -> total 33 bytes */
        qb_put_u8(&si, 1); qb_put_u8(&si, 0);
        qb_put_u8(&si, 1); qb_put_u8(&si, 2);
        qb_put_u8(&si, 1); qb_put_u16(&si, 100);
    } else {
        /* GSM specific: egprs_supp(1+1), dtm_supp(1+1) -> total 30 bytes */
        qb_put_u8(&si, 1); qb_put_u8(&si, 1);
        qb_put_u8(&si, 1); qb_put_u8(&si, 0);
    }
    qb_tlv(r, tlv_id, si.data, (uint16_t)si.len);
}

static void qmi_build_operator_name_tlvs(QmiBuf *r)
{
    /* NAS GET_PLMN_NAME (0x44), EONS SPN, short and long name. */
    QmiBuf names = { 0 };
    size_t len = MIN(strlen(g_vhw.p.carrier_name), (size_t)16);
    for (int i = 0; i < 3; i++) {
        qb_put_u8(&names, 0);  /* GSM default alphabet */
        if (i) {
            qb_put_u8(&names, 0);  /* no country initials */
            qb_put_u8(&names, 0);  /* no spare bits */
        }
        qb_put_u8(&names, len);
        qb_put_bytes(&names, g_vhw.p.carrier_name, len);
    }
    qb_tlv(r, 0x10, names.data, names.len);
}

static void qmi_build_sig_info_tlvs(QmiBuf *r)
{
    int8_t rssi = (int8_t)g_vhw.p.rssi_dbm;
    int16_t rsrp = (int16_t)g_vhw.p.rsrp_dbm;
    uint8_t rif = qmi_radio_if();
    if (qmi_nas_reg_state() != 1) { return; }

    if (rif == 8) { /* LTE SIG INFO TLV 0x14: rssi(1), rsrq(1), rsrp(2), snr(2) */
        QmiBuf lte = { .len = 0 };
        qb_put_u8(&lte, (uint8_t)rssi);
        qb_put_u8(&lte, (uint8_t)(int8_t)-8);   /* rsrq -8 dB */
        qb_put_u16(&lte, (uint16_t)rsrp);
        qb_put_u16(&lte, 150);                  /* snr 15.0 dB */
        qb_tlv(r, 0x14, lte.data, (uint16_t)lte.len);
    } else if (rif == 5) { /* WCDMA TLV 0x13: rssi(1), ecio(2) */
        QmiBuf w = { .len = 0 };
        qb_put_u8(&w, (uint8_t)rssi);
        qb_put_u16(&w, (uint16_t)(int16_t)-6);
        qb_tlv(r, 0x13, w.data, (uint16_t)w.len);
    } else { /* GSM TLV 0x12: rssi(1) */
        qb_tlv_u8(r, 0x12, (uint8_t)rssi);
    }
}

static void qmi_push_nas_state(void)
{
    QmiBuf ss = { .len = 0 }, ev = { .len = 0 };
    QmiBuf si = { .len = 0 }, sg = { .len = 0 };

    qmi_build_serving_system_tlvs(&ss, true);
    qmi_broadcast_ind(0x03, 0x0024, ss.data, ss.len); /* QMI_NAS_SERVING_SYSTEM_IND */

    qmi_build_nas_event_report_tlvs(&ev);
    qmi_broadcast_ind(0x03, 0x0002, ev.data, ev.len); /* QMI_NAS_EVENT_REPORT_IND */

    qmi_build_sys_info_tlvs(&si);
    qmi_broadcast_ind(0x03, 0x004E, si.data, si.len); /* QMI_NAS_SYS_INFO_IND */

    qmi_build_sig_info_tlvs(&sg);
    if (sg.len) { qmi_broadcast_ind(0x03, 0x0051, sg.data, sg.len); } /* QMI_NAS_SIG_INFO_IND */
}

static void qmi_build_uim_card_status(QmiBuf *r)
{
    /* TLV 0x10: QMI_UIM card_status */
    QmiBuf cs = { .len = 0 };
    bool present = (g_vhw.p.sim_state != 0);
    uint8_t app_state = 7; /* READY */
    uint8_t pin1_state = 3; /* DISABLED (no SIM PIN lock -> boots straight to watch face!) */
    if (g_vhw.p.sim_state == 2) { app_state = 2; pin1_state = 1; } /* PIN1_REQ */
    else if (g_vhw.p.sim_state == 3) { app_state = 3; pin1_state = 4; } /* PUK1_REQ */

    qb_put_u16(&cs, present ? 0x0000 : 0xffff); /* index_gw_pri (slot 0, app 0) */
    qb_put_u16(&cs, 0xffff);                    /* index_1x_pri */
    qb_put_u16(&cs, 0xffff);                    /* index_gw_sec */
    qb_put_u16(&cs, 0xffff);                    /* index_1x_sec */
    qb_put_u8(&cs, 1);                          /* num_slots = 1 */

    /* Slot 0 */
    qb_put_u8(&cs, present ? 1 : 0);            /* card_state: 0=ABSENT, 1=PRESENT */
    qb_put_u8(&cs, 0);                          /* upin_state: UNKNOWN */
    qb_put_u8(&cs, 0);                          /* upin_retries */
    qb_put_u8(&cs, 0);                          /* upuk_retries */
    qb_put_u8(&cs, present ? 0 : 2);            /* error_code: 0=NONE, 2=NO_CARD */
    qb_put_u8(&cs, present ? 1 : 0);            /* num_apps */
    if (present) {
        static const uint8_t usim_aid[7] = { 0xA0, 0x00, 0x00, 0x00, 0x87, 0x10, 0x02 };
        qb_put_u8(&cs, 2);                      /* app_type: 2 = USIM */
        qb_put_u8(&cs, app_state);
        qb_put_u8(&cs, 0);                      /* perso_state */
        qb_put_u8(&cs, 0);                      /* perso_feature */
        qb_put_u8(&cs, 0);                      /* perso_retries */
        qb_put_u8(&cs, 0);                      /* perso_unblock_retries */
        qb_put_u8(&cs, sizeof(usim_aid));
        qb_put_bytes(&cs, usim_aid, sizeof(usim_aid));
        qb_put_u8(&cs, 0);                      /* univ_pin */
        qb_put_u8(&cs, pin1_state);
        qb_put_u8(&cs, 3);                      /* pin1_retries */
        qb_put_u8(&cs, 10);                     /* puk1_retries */
        qb_put_u8(&cs, 3);                      /* pin2_state: DISABLED */
        qb_put_u8(&cs, 3);                      /* pin2_retries */
        qb_put_u8(&cs, 10);                     /* puk2_retries */
    }
    qb_tlv(r, 0x10, cs.data, (uint16_t)cs.len);
}

static void qmi_build_all_call_tlvs(QmiBuf *r, bool is_ind)
{
    uint8_t n = (g_qmi_m.call_state != 0) ? 1 : 0;
    /* TLV 0x01 (in IND) / TLV 0x10 (in GET_ALL_CALL_INFO RESP): call_info */
    QmiBuf ci = { .len = 0 };
    qb_put_u8(&ci, n);
    if (n) {
        qb_put_u8(&ci, g_qmi_m.call_id ? g_qmi_m.call_id : 1);
        qb_put_u8(&ci, g_qmi_m.call_state);
        qb_put_u8(&ci, 0x00);                   /* call_type: VOICE */
        qb_put_u8(&ci, g_qmi_m.call_dir);       /* 1=MO, 2=MT */
        qb_put_u8(&ci, 0x02);                   /* mode: GSM */
        qb_put_u8(&ci, 0);                      /* is_mpty */
        qb_put_u8(&ci, 0);                      /* als (exact 7 bytes per voice_call_info2_type_v02!) */
    }
    qb_tlv(r, is_ind ? 0x01 : 0x10, ci.data, (uint16_t)ci.len);

    /* Remote party number: TLV 0x10 (IND) / TLV 0x11 (RESP) */
    if (n) {
        QmiBuf rn = { .len = 0 };
        size_t nlen = strlen(g_qmi_m.call_num);
        if (nlen > 31) { nlen = 31; }
        qb_put_u8(&rn, 1);                      /* num entries */
        qb_put_u8(&rn, g_qmi_m.call_id ? g_qmi_m.call_id : 1);
        qb_put_u8(&rn, 0x00);                   /* number_pi: ALLOWED */
        qb_put_u8(&rn, (uint8_t)nlen);
        qb_put_bytes(&rn, g_qmi_m.call_num, (uint32_t)nlen);
        qb_tlv(r, is_ind ? 0x10 : 0x11, rn.data, (uint16_t)rn.len);
    }

    if (n && g_qmi_m.call_dir == 2 && g_vhw.p.call_name[0]) {
        /* Remote name: count, ID, presentation, coding, length, bytes. */
        QmiBuf name = { 0 };
        size_t len = strlen(g_vhw.p.call_name);
        qb_put_u8(&name, 1);
        qb_put_u8(&name, g_qmi_m.call_id);
        qb_put_u8(&name, 0);
        qb_put_u8(&name, 1);
        /* The LG caller-name decoder consumes the UTF-8 signature before
         * forwarding the display name to WDHome. */
        qb_put_u8(&name, len + 3);
        qb_put_bytes(&name, "\xef\xbb\xbf", 3);
        qb_put_bytes(&name, g_vhw.p.call_name, len);
        qb_tlv(r, is_ind ? 0x11 : 0x12, name.data, name.len);
    }
    if (n && g_qmi_m.call_state == 9) { /* END reason */
        uint8_t er[4] = { 1, g_qmi_m.call_id ? g_qmi_m.call_id : 1, 0x91, 0x00 }; /* NORMAL_CALL_CLEARING */
        qb_tlv(r, is_ind ? 0x14 : 0x18, er, 4);
    }
}

static void qmi_sync_vhw_call_state(void)
{
    W120lVhwPage *v = &g_vhw.p;
    switch (g_qmi_m.call_state) {
    case 1: case 4: case 5: v->live_call_state = 1; break; /* dialing */
    case 2: case 7:         v->live_call_state = 2; break; /* incoming */
    case 3:                 v->live_call_state = 3; break; /* active */
    case 6:                 v->live_call_state = 4; break; /* onHold */
    default:                v->live_call_state = 0; break; /* idle */
    }
    v->live_call_origin = (g_qmi_m.call_state == 0) ? 0 :
                          (g_qmi_m.call_dir == 2 ? 1 : 2);
    vhw_set_str(v->live_call_number, sizeof(v->live_call_number),
                (g_qmi_m.call_state == 0) ? "" : g_qmi_m.call_num);
}

static void qmi_push_voice_ind(void)
{
    QmiBuf ind = { .len = 0 };
    qmi_build_all_call_tlvs(&ind, true);
    qmi_broadcast_ind(0x09, 0x002E, ind.data, ind.len);
}

/* Encode 3GPP GSM SMS-DELIVER PDU and broadcast QMI_WMS EVENT_REPORT_IND (0x0001) */
static void qmi_push_fake_sms(const char *sender, const char *text)
{
    uint8_t pdu[256];
    int p = 0;

    /* SCA length = 0 (use default) */
    pdu[p++] = 0x00;
    /* First Octet: SMS-DELIVER (0x04 = MTI=00, MMS=1) */
    pdu[p++] = 0x04;

    /* Originating Address (OA) */
    char digits[24];
    int dn = 0;
    for (int i = 0; sender[i] && dn < 20; i++) {
        if (sender[i] >= '0' && sender[i] <= '9') { digits[dn++] = sender[i]; }
    }
    if (dn == 0) { strcpy(digits, "01098765432"); dn = 11; }
    else { digits[dn] = 0; }
    pdu[p++] = (uint8_t)dn;
    pdu[p++] = (sender[0] == '+') ? 0x91 : 0x81; /* TOA */
    p += encode_swapped_bcd(digits, pdu + p, 12);

    /* PID = 0x00, DCS = 0x00 (7-bit GSM default alphabet) */
    pdu[p++] = 0x00;
    pdu[p++] = 0x00;

    /* SCTS (7 bytes swapped BCD: YY MM DD HH MM SS TZ) */
    time_t now = time(NULL);
    struct tm tm_now;
#ifdef _WIN32
    gmtime_s(&tm_now, &now);
#else
    gmtime_r(&now, &tm_now);
#endif
    int vals[7] = {
        (tm_now.tm_year + 1900) % 100, tm_now.tm_mon + 1, tm_now.tm_mday,
        tm_now.tm_hour, tm_now.tm_min, tm_now.tm_sec, 0
    };
    for (int i = 0; i < 7; i++) {
        pdu[p++] = (uint8_t)(((vals[i] / 10) & 0xf) | (((vals[i] % 10) & 0xf) << 4));
    }

    /* Pack ASCII text into 7-bit GSM septets */
    size_t tlen = strlen(text);
    if (tlen > 140) { tlen = 140; }
    pdu[p++] = (uint8_t)tlen;
    uint32_t bitbuf = 0;
    int bits = 0;
    for (size_t i = 0; i < tlen; i++) {
        bitbuf |= ((uint32_t)(text[i] & 0x7f)) << bits;
        bits += 7;
        while (bits >= 8) {
            pdu[p++] = (uint8_t)(bitbuf & 0xff);
            bitbuf >>= 8;
            bits -= 8;
        }
    }
    if (bits > 0) {
        pdu[p++] = (uint8_t)(bitbuf & 0xff);
    }

    /* QMI_WMS EVENT_REPORT_IND (0x0001), TLV 0x11 = Transfer Route MT Message */
    QmiBuf ind = { .len = 0 };
    QmiBuf mt = { .len = 0 };
    qb_put_u8(&mt, 0x00);                   /* ack_indicator: 0 = send ACK */
    qb_put_u32(&mt, ++g_qmi_m.sms_msg_id);  /* transaction_id */
    qb_put_u8(&mt, 0x06);                   /* format: 6 = GW_PP (3GPP) */
    qb_put_u16(&mt, (uint16_t)p);
    qb_put_bytes(&mt, pdu, (uint32_t)p);
    qb_tlv(&ind, 0x11, mt.data, (uint16_t)mt.len);
    qb_tlv_u8(&ind, 0x12, 1); /* GW message mode */
    qb_tlv_u8(&ind, 0x16, 0); /* not over IMS */

    qmi_broadcast_ind(0x05, 0x0001, ind.data, ind.len);
}

/* Push QMI_LOC position report indication (0x0024) */
static void qmi_push_gps_ind(void)
{
    QmiBuf ind = { .len = 0 };
    /* TLV 0x01: sessionStatus (0 = SUCCESS, 1 = IN_PROGRESS) */
    qb_tlv_u32(&ind, 0x01, g_vhw.p.gps_fix ? 0 : 1);
    /* TLV 0x02: sessionId */
    qb_tlv_u8(&ind, 0x02, g_qmi_m.loc_session);
    if (g_vhw.p.gps_fix) {
        qb_tlv_f64(&ind, 0x10, g_vhw.p.gps_lat_e6 / 1000000.0); /* latitude */
        qb_tlv_f64(&ind, 0x11, g_vhw.p.gps_lon_e6 / 1000000.0); /* longitude */
        qb_tlv_f32(&ind, 0x12, g_vhw.p.gps_acc_x10 / 10.0f);                           /* horUncCircular (m) */
        qb_tlv_f32(&ind, 0x1A, g_vhw.p.gps_alt_x10 / 10.0f);    /* altitudeWrtEllipsoid */
        qb_tlv_f32(&ind, 0x1B, g_vhw.p.gps_alt_x10 / 10.0f);    /* altitudeWrtMeanSeaLevel */
        qb_tlv_f32(&ind, 0x18, g_vhw.p.gps_speed_x100 / 100.0f);/* speedHorizontal */
        qb_tlv_u64(&ind, 0x25, g_get_real_time() / 1000); /* timestampUtc (ms) */
    }
    qmi_broadcast_ind(0x10, 0x0024, ind.data, ind.len);
}

static void qmi_loc_timer_cb(void *opaque)
{
    if (!g_qmi_m.loc_active) { return; }
    qmi_push_gps_ind();
    timer_mod(g_qmi_m.loc_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000000LL);
}

/* ------------------------------------------------------------------ */
/* Core QMI Service Request Dispatcher (shared by QMUX & IPCRTR)      */
/* ------------------------------------------------------------------ */

/* PBM returns a count first and delivers records separately to the
 * requesting client. This is the phone number source used by Settings. */
#define PBM_MSISDN 0x0004
static bool qmi_pbm_record(const uint8_t *tlvs, uint16_t len, QmiBuf *ind)
{
    uint16_t n = 0;
    const uint8_t *req = qmi_find_tlv(tlvs, len, 1, &n);
    const char *number = g_vhw.p.own_number;
    char digits[32];
    int count = 0;

    if (!req || n < 7 || lduw_le_p(req + 1) != PBM_MSISDN ||
        lduw_le_p(req + 3) > 1 || lduw_le_p(req + 5) < 1 ||
        g_vhw.p.sim_state != 1) {
        return false;
    }
    for (int i = 0; number[i]; i++) {
        if (g_ascii_isdigit(number[i])) { digits[count++] = number[i]; }
    }
    if (!count) { return false; }
    if (ind) {
        QmiBuf rec = { 0 };
        qb_put_u16(&rec, 1);  /* sequence */
        qb_put_bytes(&rec, req, 3); /* session and phonebook */
        qb_put_u8(&rec, 1);
        qb_put_u16(&rec, 1); /* record ID */
        qb_put_u8(&rec, number[0] == '+' ? 1 : 0);
        qb_put_u8(&rec, 1); /* ISDN */
        qb_put_u8(&rec, count);
        qb_put_bytes(&rec, digits, count);
        qb_put_u8(&rec, 0); /* no alpha tag */
        qb_tlv(ind, 1, rec.data, rec.len);
    }
    return true;
}

static void qmi_modem_dispatch(uint8_t svc_id, uint16_t msg_id,
                               const uint8_t *tlvs, uint32_t tlv_len,
                               QmiBuf *resp)
{
    resp->len = 0;

    if (g_subsys.trace_qmi) {
        fprintf(stderr, "[qmi] REQ svc=0x%02x msg=0x%04x tlv_len=%u\n",
                svc_id, msg_id, tlv_len);
    }

    /* Mark guest_online so companion app knows modem daemon is live */
    g_vhw.p.guest_online = 1;

    switch (svc_id) {
    /* -------------------- QMI_WDS (0x01) -------------------- */
    case 0x01:
        qb_tlv_result(resp, 0, 0);
        switch (msg_id) {
        case 0x0020: /* START_NETWORK_INTERFACE */
            qb_tlv_u32(resp, 0x01, 1); /* pkt_data_handle = 1 */
            break;
        case 0x0022: /* GET_PKT_SRVC_STATUS */
            qb_tlv_u8(resp, 0x01,
                (g_vhw.p.data_enabled && qmi_nas_reg_state() == 1) ? 2 : 1);
            break;
        case 0x002D: /* GET_RUNTIME_SETTINGS */
            qb_tlv_u32(resp, 0x1E, 0x0a780002); /* 10.120.0.2 */
            qb_tlv_u32(resp, 0x20, 0x0a780001); /* gateway */
            qb_tlv_u32(resp, 0x21, 0xffffff00); /* netmask */
            qb_tlv_u32(resp, 0x15, 0x08080808); /* DNS1 8.8.8.8 */
            qb_tlv_u32(resp, 0x29, 1500);       /* MTU */
            break;
        case 0x0037: /* GET_CURRENT_DATA_BEARER_TECH */
            qb_tlv_u32(resp, 0x01, (g_vhw.p.net_type == 3) ? 0x01 : 0x01); /* 3GPP */
            break;
        case 0x0044: /* GET_DATA_BEARER_TECH */ {
            uint8_t b = (g_vhw.p.net_type == 3) ? 0x0A :
                        (g_vhw.p.net_type == 2 ? 0x04 : 0x02);
            qb_tlv_u8(resp, 0x01, b);
            break;
        }
        }
        break;

    /* -------------------- QMI_DMS (0x02) -------------------- */
    case 0x02:
        qb_tlv_result(resp, 0, 0);
        switch (msg_id) {
        case 0x0020: /* GET_CAPS */ {
            QmiBuf c = { .len = 0 };
            qb_put_u32(&c, 50000000); qb_put_u32(&c, 150000000);
            qb_put_u8(&c, 3); /* simultaneous CS+PS */
            qb_put_u8(&c, 1); /* SIM supported */
            qb_put_u8(&c, 3); qb_put_u8(&c, 4); qb_put_u8(&c, 5); qb_put_u8(&c, 8);
            qb_tlv(resp, 0x01, c.data, (uint16_t)c.len);
            break;
        }
        case 0x0021: qb_tlv_str(resp, 0x01, "LG Electronics"); break;
        case 0x0022: qb_tlv_str(resp, 0x01, "LG-W120L"); break;
        case 0x0023: qb_tlv_str(resp, 0x01, "MPSS.DI.2.0.1.c2-00055-M8926"); break;
        case 0x0024: qb_tlv_str(resp, 0x01, g_vhw.p.own_number); break;
        case 0x0025: /* GET_IDS */
            qb_tlv_str(resp, 0x11, g_vhw.p.imei);
            qb_tlv_str(resp, 0x12, g_vhw.p.imei);
            break;
        case 0x0026: {
            uint8_t ps[2] = { (uint8_t)(g_vhw.p.batt_charging ? 1 : 0),
                              (uint8_t)g_vhw.p.batt_pct };
            qb_tlv(resp, 0x01, ps, 2);
            break;
        }
        case 0x002D: /* GET_OPERATING_MODE */
            qb_tlv_u8(resp, 0x01, g_vhw.p.radio_power ? 0x00 : 0x01); /* 0=ONLINE, 1=LPM */
            break;
        case 0x002E: /* SET_OPERATING_MODE */ {
            uint16_t ml = 0;
            const uint8_t *m = qmi_find_tlv(tlvs, tlv_len, 0x01, &ml);
            if (m && ml >= 1) {
                g_vhw.p.radio_power = (m[0] == 0) ? 1 : 0;
                g_qmi_m.last_radio_power = g_vhw.p.radio_power;
            }
            break;
        }
        case 0x0031: qb_tlv_u16(resp, 0x01, 0x0002); break; /* ACTIVATED */
        case 0x0043: qb_tlv_str(resp, 0x01, g_vhw.p.imsi); break;
        case 0x0044: qb_tlv_u8(resp, 0x01, (g_vhw.p.sim_state == 1) ? 0x00 : 0xFF); break;
        case 0x0045: /* GET_BAND_CAP */
            qb_tlv_u64(resp, 0x01, 0x0000000007e80380ULL);
            qb_tlv_u64(resp, 0x10, 0x0000000000000055ULL); /* LTE bands 1,3,5,7 */
            break;
        case 0x0051: qb_tlv_str(resp, 0x01, "W120L10i"); break;
        }
        break;

    /* -------------------- QMI_NAS (0x03) -------------------- */
    case 0x03:
        qb_tlv_result(resp, 0, 0);
        switch (msg_id) {
        case 0x0020: /* GET_SIGNAL_STRENGTH (verified from libqmiservices.so RESP 0x0020) */ {
            uint8_t rif = (qmi_nas_reg_state() == 1) ? qmi_radio_if() : 0x00;
            uint8_t ss[2] = { (uint8_t)(int8_t)g_vhw.p.rssi_dbm, rif };
            uint8_t sl[4] = { 1, 0, (uint8_t)(int8_t)g_vhw.p.rssi_dbm, rif };
            uint8_t rsrq[2] = { (uint8_t)(int8_t)-8, rif };
            qb_tlv(resp, 0x01, ss, 2);
            if (!rif) { break; }
            qb_tlv(resp, 0x10, sl, 4);
            uint8_t dbm[4] = { 1, 0, (uint8_t)-g_vhw.p.rssi_dbm, rif };
            qb_tlv(resp, 0x11, dbm, sizeof(dbm));
            if (rif != 8) { break; }
            qb_tlv(resp, 0x16, rsrq, 2);                                /* RSRQ */
            qb_tlv_u16(resp, 0x17, (uint16_t)150);                      /* LTE SNR (TLV 0x17!) */
            qb_tlv_u16(resp, 0x18, (uint16_t)(int16_t)g_vhw.p.rsrp_dbm);/* LTE RSRP (TLV 0x18!) */
            break;
        }
        case 0x0024: /* GET_SERVING_SYSTEM */
            qmi_build_serving_system_tlvs(resp, false);
            break;
        case 0x0025: /* GET_HOME_NETWORK */ {
            QmiBuf hn = { .len = 0 };
            size_t dlen = strlen(g_vhw.p.carrier_name);
            if (dlen > 31) { dlen = 31; }
            qb_put_u16(&hn, (uint16_t)atoi(g_vhw.p.mcc));
            qb_put_u16(&hn, (uint16_t)atoi(g_vhw.p.mnc));
            qb_put_u8(&hn, (uint8_t)dlen);
            qb_put_bytes(&hn, g_vhw.p.carrier_name, (uint32_t)dlen);
            qb_tlv(resp, 0x01, hn.data, (uint16_t)hn.len);
            break;
        }
        case 0x0033: /* SET_SYSTEM_SELECTION_PREFERENCE */
            break;
        case 0x0034: /* GET_SYSTEM_SELECTION_PREFERENCE */
            qb_tlv_u16(resp, 0x11, 0x001C);                /* mode_pref: GSM+UMTS+LTE */
            qb_tlv_u64(resp, 0x12, 0x0000000007e80380ULL); /* band_pref */
            qb_tlv_u16(resp, 0x14, 0x00FF);                /* roam_pref: ANY */
            qb_tlv_u64(resp, 0x15, 0x0000000000000055ULL); /* lte_band_pref (u64!) */
            qb_tlv_u8(resp,  0x16, 0x00);                  /* net_sel_pref: AUTOMATIC */
            qb_tlv_u32(resp, 0x19, 0x00000002);            /* srv_domain_pref: CS_PS */
            break;
        case 0x0044: /* GET_PLMN_NAME */
            qmi_build_operator_name_tlvs(resp);
            break;
        case 0x004D: /* GET_SYS_INFO */
            qmi_build_sys_info_tlvs(resp);
            break;
        case 0x004F: /* GET_SIG_INFO */
            qmi_build_sig_info_tlvs(resp);
            break;
        }
        break;

    /* -------------------- QMI_WMS (0x05) -------------------- */
    case 0x05:
        qb_tlv_result(resp, 0, 0);
        switch (msg_id) {
        case 0x0020: /* RAW_SEND */
            qb_tlv_u16(resp, 0x01, (uint16_t)(++g_qmi_m.sms_msg_id));
            break;
        case 0x0034: { /* GET_SMSC_ADDRESS: type of address, length, digits */
            static const uint8_t smsc[] = "145\x0c" "821012345678";
            qb_tlv(resp, 1, smsc, sizeof(smsc) - 1);
            break;
        }
        case 0x0025: /* GET_ROUTES */ {
            uint8_t rt[6] = { 1, 0, 1, 0, 0, 3 }; /* 1 route: transfer only */
            qb_tlv(resp, 0x01, rt, 6);
            break;
        }
        }
        break;

    /* -------------------- QMI_VOICE (0x09) ------------------ */
    case 0x09:
        qb_tlv_result(resp, 0, 0);
        switch (msg_id) {
        case 0x0020: /* DIAL_CALL */ {
            uint16_t nl = 0;
            const uint8_t *num = qmi_find_tlv(tlvs, tlv_len, 0x01, &nl);
            g_qmi_m.call_id = 1;
            g_qmi_m.call_dir = 1; /* MO */
            g_qmi_m.call_state = 5; /* ALERTING (dialing) */
            if (num && nl > 0) {
                size_t cl = MIN((size_t)nl, sizeof(g_qmi_m.call_num) - 1);
                memcpy(g_qmi_m.call_num, num, cl);
                g_qmi_m.call_num[cl] = '\0';
            } else {
                strcpy(g_qmi_m.call_num, "010-0000-0000");
            }
            qb_tlv_u8(resp, 0x10, g_qmi_m.call_id);
            qmi_sync_vhw_call_state();
            qmi_push_voice_ind();
            break;
        }
        case 0x0021: /* END_CALL */
            qb_tlv_u8(resp, 0x10, g_qmi_m.call_id ? g_qmi_m.call_id : 1);
            if (g_qmi_m.call_state != 0) {
                g_qmi_m.call_state = 9; /* END */
                qmi_push_voice_ind();
                g_qmi_m.call_state = 0;
                qmi_sync_vhw_call_state();
            }
            break;
        case 0x0022: /* ANSWER_CALL */
            qb_tlv_u8(resp, 0x10, g_qmi_m.call_id ? g_qmi_m.call_id : 1);
            if (g_qmi_m.call_state == 2 || g_qmi_m.call_state == 7) {
                g_qmi_m.call_state = 3; /* CONVERSATION */
                qmi_sync_vhw_call_state();
                qmi_push_voice_ind();
            }
            break;
        case 0x002F: /* GET_ALL_CALL_INFO */
            qmi_build_all_call_tlvs(resp, false);
            break;
        case 0x0031: /* MANAGE_CALLS */ {
            uint16_t sl = 0;
            const uint8_t *st = qmi_find_tlv(tlvs, tlv_len, 0x01, &sl);
            if (st && sl >= 1 && g_qmi_m.call_state != 0) {
                if (st[0] == 1 || st[0] == 2) { /* release held/active */
                    g_qmi_m.call_state = 9;
                    qmi_push_voice_ind();
                    g_qmi_m.call_state = 0;
                } else if (st[0] == 3) { /* hold / swap */
                    g_qmi_m.call_state = (g_qmi_m.call_state == 6) ? 3 : 6;
                    qmi_push_voice_ind();
                }
                qmi_sync_vhw_call_state();
            }
            break;
        }
        }
        break;

    /* -------------------- QMI_UIM (0x0B) -------------------- */
    case 0x0B:
        qb_tlv_result(resp, 0, 0);
        switch (msg_id) {
        case 0x0020: /* READ_TRANSPARENT */ {
            uint16_t fl = 0;
            const uint8_t *fi = qmi_find_tlv(tlvs, tlv_len, 0x02, &fl);
            uint16_t fid = (fi && fl >= 2) ? lduw_le_p(fi) : 0;
            uint8_t data[32];
            uint16_t dlen = 0;
            memset(data, 0xff, sizeof(data));

            if (fid == 0x2FE2) { /* EF_ICCID: 10 bytes swapped BCD */
                dlen = 10;
                encode_swapped_bcd(g_vhw.p.iccid, data, 10);
            } else if (fid == 0x6F07) { /* EF_IMSI: 9 bytes (len + parity + BCD) */
                dlen = 9;
                char tmp[32];
                snprintf(tmp, sizeof(tmp), "9%s", g_vhw.p.imsi);
                data[0] = 8;
                encode_swapped_bcd(tmp, data + 1, 8);
            } else if (fid == 0x6F46) { /* EF_SPN: 17 bytes */
                dlen = 17;
                data[0] = 0x00;
                size_t cl = MIN(strlen(g_vhw.p.carrier_name), (size_t)16);
                memcpy(data + 1, g_vhw.p.carrier_name, cl);
            } else if (fid == 0x6FAD) { /* EF_AD: 4 bytes */
                dlen = 4;
                data[0] = 0x00; data[1] = 0x00; data[2] = 0x00;
                data[3] = (uint8_t)strlen(g_vhw.p.mnc);
                if (data[3] < 2) { data[3] = 2; }
            } else if (fid == 0x6F38) { /* EF_UST: 12 bytes USIM service table */
                dlen = 12;
                memset(data, 0xff, 12);
            } else {
                dlen = 16;
                memset(data, 0x00, 16);
            }
            /* TLV 0x10: card_result (SW1=0x90, SW2=0x00) */
            uint8_t sw[2] = { 0x90, 0x00 };
            qb_tlv(resp, 0x10, sw, 2);
            /* TLV 0x11: read_result (len u16 + bytes) */
            QmiBuf rr = { .len = 0 };
            qb_put_u16(&rr, dlen);
            qb_put_bytes(&rr, data, dlen);
            qb_tlv(resp, 0x11, rr.data, (uint16_t)rr.len);
            break;
        }
        case 0x0021: /* READ_RECORD (0x6F40 EF_MSISDN, 0x6FC5 EF_PNN, etc.) */ {
            uint16_t fl = 0;
            const uint8_t *fi = qmi_find_tlv(tlvs, tlv_len, 0x02, &fl);
            uint16_t fid = (fi && fl >= 2) ? lduw_le_p(fi) : 0x6F40;
            uint8_t rec[32];
            uint16_t rlen = 28;
            memset(rec, 0xff, sizeof(rec));
            if (fid == 0x6F40) { /* EF_MSISDN: 14-byte alpha-id + len + TON + BCD */
                rlen = 28;
                int nb = encode_swapped_bcd(g_vhw.p.own_number, rec + 16, 10);
                rec[14] = (uint8_t)(nb + 1);
                rec[15] = (g_vhw.p.own_number[0] == '+') ? 0x91 : 0x81;
            } else if (fid == 0x6FC5) { /* EF_PNN: 3GPP TLV 0x43 Full Network Name (GSM 7-bit) */
                rlen = 32;
                size_t clen = strlen(g_vhw.p.carrier_name);
                if (clen > 24) { clen = 24; }
                uint8_t packed[28];
                int pp = 0;
                uint32_t bb = 0; int bits = 0;
                for (size_t i = 0; i < clen; i++) {
                    bb |= ((uint32_t)(g_vhw.p.carrier_name[i] & 0x7f)) << bits;
                    bits += 7;
                    while (bits >= 8) { packed[pp++] = (uint8_t)(bb & 0xff); bb >>= 8; bits -= 8; }
                }
                uint8_t spare = 0;
                if (bits > 0) { packed[pp++] = (uint8_t)(bb & 0xff); spare = (uint8_t)(8 - bits); }
                rec[0] = 0x43;
                rec[1] = (uint8_t)(1 + pp);
                rec[2] = (uint8_t)(0x80 | (spare & 0x07));
                memcpy(rec + 3, packed, (size_t)pp);
            } else {
                rlen = 16;
            }
            uint8_t sw[2] = { 0x90, 0x00 };
            qb_tlv(resp, 0x10, sw, 2);
            QmiBuf rr = { .len = 0 };
            qb_put_u16(&rr, rlen);
            qb_put_bytes(&rr, rec, rlen);
            qb_tlv(resp, 0x11, rr.data, (uint16_t)rr.len);
            break;
        }
        case 0x0024: /* GET_FILE_ATTRIBUTES (26-byte uim_file_attributes_type_v01) */ {
            uint16_t fl = 0;
            const uint8_t *fi = qmi_find_tlv(tlvs, tlv_len, 0x02, &fl);
            uint16_t fid = (fi && fl >= 2) ? lduw_le_p(fi) : 0x2FE2;
            uint16_t fsize = 16, rsize = 0, rcnt = 0;
            uint8_t  ftype = 0; /* 0=TRANSPARENT, 2=LINEAR_FIXED */
            switch (fid) {
            case 0x2FE2: fsize = 10; break; /* EF_ICCID */
            case 0x6F07: fsize = 9;  break; /* EF_IMSI */
            case 0x6F46: fsize = 17; break; /* EF_SPN */
            case 0x6FAD: fsize = 4;  break; /* EF_AD */
            case 0x6F38: fsize = 12; break; /* EF_UST */
            case 0x6F40: fsize = 28; ftype = 2; rsize = 28; rcnt = 1; break; /* EF_MSISDN */
            case 0x6FC5: fsize = 32; ftype = 2; rsize = 32; rcnt = 1; break; /* EF_PNN */
            case 0x6FC9: fsize = 16; ftype = 2; rsize = 16; rcnt = 1; break; /* EF_MBI */
            case 0x6FCB: fsize = 16; ftype = 2; rsize = 16; rcnt = 1; break; /* EF_CFIS */
            }
            uint8_t sw[2] = { 0x90, 0x00 };
            qb_tlv(resp, 0x10, sw, 2);
            QmiBuf fa = { .len = 0 };
            qb_put_u16(&fa, fsize); /* +0: file_size */
            qb_put_u16(&fa, fid);   /* +2: file_id */
            qb_put_u8(&fa, ftype);  /* +4: file_type */
            qb_put_u16(&fa, rsize); /* +5: rec_size */
            qb_put_u16(&fa, rcnt);  /* +7: rec_count */
            /* 5 security attributes (read, write, inc, deact, act): each u8(0=ALWAYS) + u16(0) = 15 bytes */
            for (int i = 0; i < 15; i++) { qb_put_u8(&fa, 0); }
            qb_put_u16(&fa, 0);     /* +24: raw_value_len = 0 -> total = 26 bytes! */
            qb_tlv(resp, 0x11, fa.data, (uint16_t)fa.len);
            break;
        }
        case 0x002F: /* GET_CARD_STATUS */
            qmi_build_uim_card_status(resp);
            break;
        }
        break;

    case 0x0C: /* Phonebook manager */
        qb_tlv_result(resp, 0, 0);
        if (msg_id == 1) {
            qb_tlv_u32(resp, 0x10, 7);
        } else if (msg_id == 4) {
            qb_tlv_u16(resp, 0x10, qmi_pbm_record(tlvs, tlv_len, NULL));
        }
        break;

    /* -------------------- QMI_LOC (0x10) -------------------- */
    case 0x10:
        qb_tlv_result(resp, 0, 0);
        switch (msg_id) {
        case 0x0022: { /* START */
            uint16_t size = 0;
            const uint8_t *id = qmi_find_tlv(tlvs, tlv_len, 1, &size);
            g_qmi_m.loc_session = id && size ? *id : 1;
            g_qmi_m.loc_active = true;
            if (g_qmi_m.loc_timer) {
                timer_mod(g_qmi_m.loc_timer,
                          qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000000LL);
            }
            break;
        }
        case 0x0023: /* STOP */
            g_qmi_m.loc_active = false;
            if (g_qmi_m.loc_timer) { timer_del(g_qmi_m.loc_timer); }
            break;
        }
        break;

    default:
        qb_tlv_result(resp, 0, 0);
        break;
    }
}

/* ------------------------------------------------------------------ */
/* QMUX Transport Entrypoint (from SMD DATA*_CNTL channels)           */
/* ------------------------------------------------------------------ */

static void qmi_modem_handle_ctl(SmdChan *c, uint8_t tx_id, uint16_t msg_id,
                                 const uint8_t *tlvs, uint32_t tlv_len)
{
    QmiBuf r = { .len = 0 };
    if (g_subsys.trace_qmi) {
        fprintf(stderr, "[qmi-ctl] chan=%s msg=0x%04x tx=%u\n", c->name, msg_id, tx_id);
    }

    switch (msg_id) {
    case 0x0020: /* SET_INSTANCE_ID */
        qb_tlv_result(&r, 0, 0);
        qb_tlv_u16(&r, 0x01, 0);
        break;
    case 0x0021: /* GET_VERSION_INFO */ {
        static const struct { uint8_t s; uint16_t maj, min; } vers[] = {
            { 0x00, 1, 5 },  { 0x01, 1, 36 }, { 0x02, 1, 14 }, { 0x03, 1, 25 },
            { 0x04, 1, 3 },  { 0x05, 1, 10 }, { 0x06, 1, 10 }, { 0x07, 1, 2 },
            { 0x08, 1, 2 },  { 0x09, 2, 1 },  { 0x0A, 2, 1 },  { 0x0B, 1, 25 },
            { 0x0C, 1, 4 },  { 0x10, 2, 0 },  { 0x11, 1, 1 },  { 0x17, 1, 0 },
            { 0x18, 1, 0 },  { 0x1A, 1, 0 },  { 0x22, 1, 0 },
        };
        qb_tlv_result(&r, 0, 0);
        QmiBuf vl = { .len = 0 };
        qb_put_u8(&vl, (uint8_t)ARRAY_SIZE(vers));
        for (size_t i = 0; i < ARRAY_SIZE(vers); i++) {
            qb_put_u8(&vl, vers[i].s);
            qb_put_u16(&vl, vers[i].maj);
            qb_put_u16(&vl, vers[i].min);
        }
        qb_tlv(&r, 0x01, vl.data, (uint16_t)vl.len);
        break;
    }
    case 0x0022: /* GET_CLIENT_ID */ {
        uint16_t sl = 0;
        const uint8_t *sv = qmi_find_tlv(tlvs, tlv_len, 0x01, &sl);
        uint8_t svc = (sv && sl >= 1) ? sv[0] : 0;
        uint8_t cid = ++g_qmi_m.next_cid[svc];
        if (cid == 0 || cid == 0xff) { cid = g_qmi_m.next_cid[svc] = 1; }
        for (int i = 0; i < QMI_MAX_CLIENTS; i++) {
            if (!g_qmi_m.clients[i].used) {
                QmiClient *cl = &g_qmi_m.clients[i];
                memset(cl, 0, sizeof(*cl));
                cl->used      = true;
                cl->is_ipcrtr = false;
                cl->svc_id    = svc;
                cl->client_id = cid;
                cl->qmux_chan = c;
                break;
            }
        }
        qb_tlv_result(&r, 0, 0);
        uint8_t pair[2] = { svc, cid };
        qb_tlv(&r, 0x01, pair, 2);
        break;
    }
    case 0x0023: /* RELEASE_CLIENT_ID */ {
        uint16_t sl = 0;
        const uint8_t *sv = qmi_find_tlv(tlvs, tlv_len, 0x01, &sl);
        if (sv && sl >= 2) {
            for (int i = 0; i < QMI_MAX_CLIENTS; i++) {
                if (g_qmi_m.clients[i].used && !g_qmi_m.clients[i].is_ipcrtr &&
                    g_qmi_m.clients[i].svc_id == sv[0] &&
                    g_qmi_m.clients[i].client_id == sv[1]) {
                    g_qmi_m.clients[i].used = false;
                }
            }
            qb_tlv_result(&r, 0, 0);
            qb_tlv(&r, 0x01, sv, 2);
        } else {
            qb_tlv_result(&r, 0, 0);
        }
        break;
    }
    default:
        qb_tlv_result(&r, 0, 0);
        break;
    }
    qmi_send_qmux(c, 0x00, 0x00, 0x01, tx_id, msg_id, r.data, r.len);
}

static void qmi_modem_handle_qmux(SmdChan *c, const uint8_t *pkt, uint32_t len)
{
    if (len < 12 || pkt[0] != 0x01) { return; }
    uint8_t svc_id    = pkt[4];
    uint8_t client_id = pkt[5];

    if (svc_id == 0x00) {
        uint8_t  tx_id   = pkt[7];
        uint16_t msg_id  = lduw_le_p(pkt + 8);
        uint16_t tlv_len = lduw_le_p(pkt + 10);
        if (12 + tlv_len > len) { tlv_len = (uint16_t)(len - 12); }
        qmi_modem_handle_ctl(c, tx_id, msg_id, pkt + 12, tlv_len);
    } else {
        if (len < 13) { return; }
        uint16_t tx_id   = lduw_le_p(pkt + 7);
        uint16_t msg_id  = lduw_le_p(pkt + 9);
        uint16_t tlv_len = lduw_le_p(pkt + 11);
        if (13 + tlv_len > len) { tlv_len = (uint16_t)(len - 13); }
        QmiBuf resp;
        if ((svc_id == 0x01 && msg_id == 0x0001) ||
            (svc_id == 0x02 && msg_id == 0x0001) ||
            (svc_id == 0x03 && (msg_id == 0x0002 || msg_id == 0x0003)) ||
            (svc_id == 0x05 && msg_id == 0x0001) ||
            (svc_id == 0x0c && msg_id == 0x0001) ||
            (svc_id == 0x10 && (msg_id == 0x0021 || msg_id == 0x0022)) ||
            (svc_id == 0x09 && msg_id == 0x0003) ||
            (svc_id == 0x0B && msg_id == 0x002E)) {
            qmi_enable_ind_for_qmux(c, svc_id, client_id);
        }
        qmi_modem_dispatch(svc_id, msg_id, pkt + 13, tlv_len, &resp);
        qmi_send_qmux(c, svc_id, client_id, 0x02, tx_id, msg_id, resp.data, resp.len);
        if (svc_id == 0x0c && msg_id == 4) {
            QmiBuf ind = { 0 };
            if (qmi_pbm_record(pkt + 13, tlv_len, &ind)) {
                qmi_send_qmux(c, svc_id, client_id, 4, tx_id, msg_id, ind.data, ind.len);
            }
        }
        /* Post-response indications for DMS SET_OPERATING_MODE (0x002E) */
        if (svc_id == 0x02 && msg_id == 0x002E) {
            QmiBuf ind = { .len = 0 };
            qb_tlv_u8(&ind, 0x14, g_vhw.p.radio_power ? 0x00 : 0x01);
            qmi_broadcast_ind(0x02, 0x0001, ind.data, ind.len);
            if (g_vhw.p.radio_power) {
                qmi_push_nas_state();
            }
        } else if (svc_id == 0x03 && (msg_id == 0x0002 || (msg_id == 0x0003 && tlv_len >= 20)) &&
                   g_vhw.p.radio_power) {
            /* Only push full NAS indications once ServiceQmiNetwork registers (SET_EVENT_REPORT
             * or full INDICATION_REGISTER tlv_len>=20), not during early ilQmi::initialize! */
            qmi_push_nas_state();
        }
    }
}

static void qmi_modem_handle_ipcrtr(uint32_t svc_id, uint32_t dst_port,
                                    uint32_t src_node, uint32_t src_port,
                                    const uint8_t *qmi, uint32_t len)
{
    if (len < 7) { return; }
    uint16_t tx_id   = lduw_le_p(qmi + 1);
    uint16_t msg_id  = lduw_le_p(qmi + 3);
    uint16_t tlv_len = lduw_le_p(qmi + 5);
    if (7 + tlv_len > len) { tlv_len = (uint16_t)(len - 7); }

    qmi_track_ipcrtr_client((uint8_t)svc_id, dst_port, src_node, src_port);
    QmiBuf resp;
    qmi_modem_dispatch((uint8_t)svc_id, msg_id, qmi + 7, tlv_len, &resp);
    qmi_send_ipcrtr(SMD_EDGE_MODEM, dst_port, src_node, src_port,
                    0x02, tx_id, msg_id, resp.data, resp.len);
}

/* ------------------------------------------------------------------ */
/* Live QMP Host Change Listener -> Push QMI Indications Immediately! */
/* ------------------------------------------------------------------ */

static void msm_qmi_modem_vhw_cb(bool s_chg, bool b_chg, bool r_chg)
{
    W120lVhwPage *v = &g_vhw.p;

    if (s_chg && g_qmi_m.loc_active) {
        qmi_push_gps_ind();
    }
    if (!r_chg) { return; }

    if (strcmp(g_qmi_m.last_number, v->own_number) != 0) {
        uint8_t ready[] = { 0, PBM_MSISDN, 0 };
        QmiBuf ind = { 0 };
        vhw_set_str(g_qmi_m.last_number, sizeof(g_qmi_m.last_number), v->own_number);
        qb_tlv(&ind, 1, ready, sizeof(ready));
        qmi_broadcast_ind(0x0c, 0x0b, ind.data, ind.len);
    }
    /* 1. SIM status changed -> push QMI_UIM STATUS_CHANGE_IND (0x0032) */
    if (v->sim_state != g_qmi_m.last_sim_state) {
        g_qmi_m.last_sim_state = v->sim_state;
        QmiBuf ind = { .len = 0 };
        qmi_build_uim_card_status(&ind);
        qmi_broadcast_ind(0x0B, 0x0032, ind.data, ind.len);
    }

    /* 2. Radio power changed -> push QMI_DMS EVENT_REPORT_IND (0x0001) */
    if (v->radio_power != g_qmi_m.last_radio_power) {
        g_qmi_m.last_radio_power = v->radio_power;
        QmiBuf ind = { .len = 0 };
        qb_tlv_u8(&ind, 0x14, v->radio_power ? 0x00 : 0x01);
        qmi_broadcast_ind(0x02, 0x0001, ind.data, ind.len);
    }

    /* 3. Push NAS Serving System (0x0024), Event Report (0x0002), Sys Info (0x004E),
     *    and Sig Info (0x0051) when radio settings changed
     *    (skip when only a call/SMS action was triggered) */
    bool is_call_or_sms = (v->call_cmd_seq != g_qmi_m.last_call_cmd_seq) ||
                          (v->sms_cmd_seq  != g_qmi_m.last_sms_cmd_seq);
    if (!is_call_or_sms || v->radio_seq != g_qmi_m.last_radio_seq) {
        g_qmi_m.last_radio_seq = v->radio_seq;
        qmi_push_nas_state();
    }

    /* 4. Host Call Commands (incoming / answer / hangup / hold / resume) */
    if (v->call_cmd_seq != g_qmi_m.last_call_cmd_seq) {
        g_qmi_m.last_call_cmd_seq = v->call_cmd_seq;
        switch (v->call_cmd) {
        case 1: /* incoming */
            g_qmi_m.call_id = 1;
            g_qmi_m.call_dir = 2; /* MT */
            g_qmi_m.call_state = 2; /* INCOMING */
            vhw_set_str(g_qmi_m.call_num, sizeof(g_qmi_m.call_num), v->call_number);
            qmi_sync_vhw_call_state();
            qmi_push_voice_ind();
            break;
        case 2: /* remote answer */
            if (g_qmi_m.call_state != 0) {
                g_qmi_m.call_state = 3; /* CONVERSATION */
                qmi_sync_vhw_call_state();
                qmi_push_voice_ind();
            }
            break;
        case 3: /* remote hangup */
            if (g_qmi_m.call_state != 0) {
                g_qmi_m.call_state = 9; /* END */
                qmi_push_voice_ind();
                g_qmi_m.call_state = 0;
                qmi_sync_vhw_call_state();
            }
            break;
        case 4: /* hold */
            if (g_qmi_m.call_state == 3) {
                g_qmi_m.call_state = 6; /* HOLD */
                qmi_sync_vhw_call_state();
                qmi_push_voice_ind();
            }
            break;
        case 5: /* resume */
            if (g_qmi_m.call_state == 6) {
                g_qmi_m.call_state = 3; /* CONVERSATION */
                qmi_sync_vhw_call_state();
                qmi_push_voice_ind();
            }
            break;
        }
    }

    /* 5. Host Fake SMS Command */
    if (v->sms_cmd_seq != g_qmi_m.last_sms_cmd_seq) {
        g_qmi_m.last_sms_cmd_seq = v->sms_cmd_seq;
        qmi_push_fake_sms(v->sms_sender, v->sms_text);
    }
}

static void msm_qmi_modem_init(void)
{
    memset(&g_qmi_m, 0, sizeof(g_qmi_m));
    vhw_set_str(g_qmi_m.last_number, sizeof(g_qmi_m.last_number), g_vhw.p.own_number);
    g_qmi_m.last_radio_seq = g_vhw.p.radio_seq;
    g_qmi_m.last_sim_state   = g_vhw.p.sim_state;
    g_qmi_m.last_radio_power = g_vhw.p.radio_power;
    g_qmi_m.loc_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, qmi_loc_timer_cb, NULL);
    vhw_register_cb(msm_qmi_modem_vhw_cb);
}
