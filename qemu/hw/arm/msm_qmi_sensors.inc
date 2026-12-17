/*
 * Qualcomm ADSP QMI Sensors (SNS_SMGR, SNS_REG2, SNS_TIME2, SNS_SAM_*)
 * Emulation over BOTH ADSP SMD "SENSOR" (/dev/smd_sns_adsp) and ADSP IPCRTR.
 *
 * All live sensor readings come from g_vhw.p (accel, gyro, mag, orient,
 * pressure, heart_rate, ppg_touch, ppg_raw, on_wrist, steps, light, prox,
 * temp, humidity, wake_gesture) so unmodified sensordaemon -> libsensors ->
 * sensord -> bioservice / LG Health / Watch UI work natively with ZERO OS changes.
 */

/* Qualcomm SNS_SMGR Sensor IDs (standard sns_smgr_api_v01.h) */
#define SNS_SMGR_ID_ACCEL           0
#define SNS_SMGR_ID_GYRO            10
#define SNS_SMGR_ID_MAG             20
#define SNS_SMGR_ID_PRESSURE        30
#define SNS_SMGR_ID_PROX_LIGHT      40
#define SNS_SMGR_ID_HUMIDITY        50
#define SNS_SMGR_ID_HEART_RATE      60  /* Optical PPG / HRM */
#define SNS_SMGR_ID_STEP_EVENT      70

/* SNS_SMGR_SVC message IDs */
#define SNS_SMGR_CANCEL_REQ         0x0000
#define SNS_SMGR_VERSION_REQ        0x0001
#define SNS_SMGR_REPORT_REQ         0x0002
#define SNS_SMGR_REPORT_IND         0x0003
#define SNS_SMGR_ALL_SENSOR_INFO_REQ    0x0005
#define SNS_SMGR_SINGLE_SENSOR_INFO_REQ 0x0006
#define SNS_SMGR_BUFFERING_REQ      0x0021
#define SNS_SMGR_BUFFERING_IND      0x0022
#define SNS_SMGR_BUFFERING_QUERY_REQ 0x0023

/* Qualcomm SMR header (16 bytes) used over /dev/smd_sns_adsp:
 *   0..3:  uint32_t dst_module / svc_num (or msg_id/svc)
 *   In MSM8226 sensordaemon (QMI-over-SMD or SMR-over-SMD), we detect
 *   both formats and trace raw bytes when MSM_SNSTRACE=1.
 */
#define SNS_MAX_REPORTS 16

typedef struct SnsReportSlot {
    bool     active;
    bool     is_ipcrtr;
    bool     is_buffering;
    uint32_t service;
    uint32_t last_seq;
    uint8_t  report_id;
    uint8_t  sensor_id;
    uint8_t  data_type;   /* 0=PRIMARY, 1=SECONDARY */
    uint16_t rate_hz;
    /* Routing back to requester */
    SmdChan *smd_chan;
    uint32_t ipc_edge;
    uint32_t dst_port;
    uint32_t cli_node;
    uint32_t cli_port;
    uint8_t  smr_src_mod;
    uint8_t  smr_dst_mod;
    uint8_t  smr_svc;
    uint16_t ind_txid;
} SnsReportSlot;

typedef struct MsmQmiSensors {
    SnsReportSlot reports[SNS_MAX_REPORTS];
    QEMUTimer    *tick_timer;
    uint32_t      sample_ts;
} MsmQmiSensors;

static MsmQmiSensors g_qmi_s;

/* Encode a Q16 fixed-point signed 32-bit value (Qualcomm SMGR format: val * 65536) */
static int32_t sns_q16(double v)
{
    return (int32_t)llround(CLAMP(v * 65536.0, INT32_MIN, INT32_MAX));
}

/* Fill 3-axis Q16 sample for (sensor_id, data_type) from live g_vhw.p */
static void sns_get_sample_q16(uint8_t sensor_id, uint8_t data_type, int32_t out[3])
{
    const W120lVhwPage *v = &g_vhw.p;
    out[0] = out[1] = out[2] = 0;

    switch (sensor_id) {
    case SNS_SMGR_ID_ACCEL: /* m/s^2 in Q16 */
        out[0] = sns_q16(v->accel_x / 1000.0);
        out[1] = sns_q16(v->accel_y / 1000.0);
        out[2] = sns_q16(v->accel_z / 1000.0);
        break;
    case SNS_SMGR_ID_GYRO: /* rad/s in Q16 */
        out[0] = sns_q16(v->gyro_x / 1000.0);
        out[1] = sns_q16(v->gyro_y / 1000.0);
        out[2] = sns_q16(v->gyro_z / 1000.0);
        break;
    case SNS_SMGR_ID_MAG: /* Gauss (uT / 100) in Q16 */
        out[0] = sns_q16(v->mag_x / 100000.0);
        out[1] = sns_q16(v->mag_y / 100000.0);
        out[2] = sns_q16(v->mag_z / 100000.0);
        break;
    case SNS_SMGR_ID_PRESSURE:
        if (data_type == 0) {
            out[0] = sns_q16(v->pressure_x100 / 100.0); /* hPa in Q16 */
        } else {
            out[0] = sns_q16(v->temp_x100 / 100.0);     /* deg C in Q16 */
        }
        break;
    case SNS_SMGR_ID_PROX_LIGHT:
        if (data_type == 0) { /* PRIMARY = Prox (0=FAR, 1=NEAR; + cm in out[1]) */
            out[0] = (v->prox_mm < 50) ? sns_q16(1.0) : 0;
            out[1] = sns_q16(v->prox_mm / 10.0);
        } else {              /* SECONDARY = Ambient Light (lux in Q16) */
            out[0] = sns_q16((double)v->light_lux);
        }
        break;
    case SNS_SMGR_ID_HUMIDITY:
        if (data_type == 0) {
            out[0] = sns_q16(v->humidity_x100 / 100.0); /* %RH */
        } else {
            out[0] = sns_q16(v->temp_x100 / 100.0);     /* deg C */
        }
        break;
    case SNS_SMGR_ID_HEART_RATE:
        if (data_type == 0) {
            out[0] = sns_q16((double)v->heart_rate);    /* BPM */
            out[1] = sns_q16((double)v->ppg_touch);     /* touch/quality */
            out[2] = sns_q16((double)v->ppg_raw);       /* raw PPG */
        } else {
            out[0] = sns_q16((double)v->ppg_raw);
        }
        break;
    case SNS_SMGR_ID_STEP_EVENT:
        out[0] = sns_q16((double)v->steps);
        out[1] = sns_q16((double)v->on_wrist);
        break;
    }
}

/* Build standard Qualcomm sns_common_resp_s_v01 TLV (type 0x02, 2 bytes: result, err) */
static void sns_tlv_common_resp(QmiBuf *b, uint8_t res, uint8_t err)
{
    uint8_t tmp[2] = { res, err };
    qb_tlv(b, 0x02, tmp, 2);
}

static void sns_build_single_sensor_info(QmiBuf *r, uint8_t sid)
{
    static const struct {
        uint8_t id;
        const char *name;
        const char *vendor;
        uint8_t has_sec;
        const char *sec_name;
        uint16_t max_rate;
        uint32_t max_range; /* Q16 */
        uint32_t resolution; /* Q16 */
    } sdefs[] = {
        { SNS_SMGR_ID_ACCEL,      "MPU6515 Accel",   "InvenSense", 0, "",          200, 157u<<16,  16 },
        { SNS_SMGR_ID_GYRO,       "MPU6515 Gyro",    "InvenSense", 0, "",          200, 35u<<16,   16 },
        { SNS_SMGR_ID_MAG,        "AK09911 Mag",     "AKM",        0, "",          100, 49u<<16,   16 },
        { SNS_SMGR_ID_PRESSURE,   "BMP280 Pressure", "Bosch",      1, "BMP280 Temp",25, 1100u<<16, 16 },
        { SNS_SMGR_ID_PROX_LIGHT, "APDS9930 Prox",   "Avago",      1, "APDS9930 ALS",20,10000u<<16,16 },
        { SNS_SMGR_ID_HUMIDITY,   "SHTC1 Humidity",  "Sensirion",  1, "SHTC1 Temp", 10, 100u<<16,  16 },
        { SNS_SMGR_ID_HEART_RATE, "ADPD142 PPG/HRM", "ADI",        1, "ADPD142 Raw",25, 250u<<16,  65536 },
        { SNS_SMGR_ID_STEP_EVENT, "W120L Pedometer", "LG",         0, "",           5,  1000000u,  65536 },
    };

    const typeof(sdefs[0]) *d = &sdefs[0];
    for (size_t i = 0; i < ARRAY_SIZE(sdefs); i++) {
        if (sdefs[i].id == sid) { d = &sdefs[i]; break; }
    }

    /* TLV 0x03: sns_smgr_sensor_datatype_info_s_v01 array */
    QmiBuf si = { .len = 0 };
    uint8_t count = d->has_sec ? 2 : 1;
    qb_put_u8(&si, count);
    for (uint8_t dt = 0; dt < count; dt++) {
        const char *nm = (dt == 0) ? d->name : d->sec_name;
        uint8_t nlen = (uint8_t)strlen(nm);
        uint8_t vlen = (uint8_t)strlen(d->vendor);
        qb_put_u8(&si, d->id);
        qb_put_u8(&si, dt);            /* DataType: 0=PRIMARY, 1=SECONDARY */
        qb_put_u8(&si, nlen);
        qb_put_bytes(&si, nm, nlen);
        qb_put_u8(&si, vlen);
        qb_put_bytes(&si, d->vendor, vlen);
        qb_put_u32(&si, 1);            /* Version */
        qb_put_u16(&si, d->max_rate);  /* MaxSampleRate */
        qb_put_u16(&si, 10);           /* IdlePower (uA) */
        qb_put_u16(&si, 200);          /* MaxPower (uA) */
        qb_put_u32(&si, d->max_range); /* MaxRange */
        qb_put_u32(&si, d->resolution);/* Resolution */
    }
    qb_tlv(r, 0x03, si.data, (uint16_t)si.len);
}

static uint32_t sns_ticks(void)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / msm_clock_div(),
                    32768, 1000000000U);
}

static void qmi_release_ipcrtr_client(uint32_t edge, uint32_t node, uint32_t port)
{
    for (int i = 0; i < SNS_MAX_REPORTS; i++) {
        SnsReportSlot *sl = &g_qmi_s.reports[i];
        if (sl->is_ipcrtr && sl->ipc_edge == edge &&
            sl->cli_node == node && sl->cli_port == port) {
            sl->active = false;
        }
    }
    for (int i = 0; i < QMI_MAX_CLIENTS; i++) {
        QmiClient *cl = &g_qmi_m.clients[i];
        if (edge == SMD_EDGE_MODEM && cl->is_ipcrtr &&
            cl->cli_node == node && cl->cli_port == port) {
            cl->used = false;
        }
    }
}

/* Report IDs and SAM instances belong to a client, not to the entire DSP. */
static SnsReportSlot *sns_slot(uint32_t edge, uint32_t port, uint32_t node,
                               uint32_t client, uint32_t service, int id,
                               bool enable)
{
    SnsReportSlot *slot = NULL;
    for (int i = 0; i < SNS_MAX_REPORTS; i++) {
        SnsReportSlot *sl = &g_qmi_s.reports[i];
        if (!sl->active) {
            if (!slot) { slot = sl; }
        } else if (sl->ipc_edge == edge && sl->dst_port == port &&
                   sl->cli_node == node && sl->cli_port == client &&
                   sl->service == service && (id < 0 || sl->report_id == id)) {
            if (!enable) {
                sl->active = false;
            } else {
                slot = sl;
                break;
            }
        }
    }
    if (!slot || !enable) { return NULL; }
    *slot = (SnsReportSlot) {
        .active = true, .is_ipcrtr = true, .ipc_edge = edge, .dst_port = port,
        .cli_node = node, .cli_port = client, .service = service,
        .report_id = id, .rate_hz = 10,
        .last_seq = service == 0x2e ? g_vhw.p.wake_gesture_seq : 0,
    };
    timer_mod(g_qmi_s.tick_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000000LL);
    return slot;
}

/* SNS_SAM_PED uses two byte fields followed by count, rate and error.
 * LG's HAL copies the three OEM words verbatim to bioservice. The watch
 * reads them as integers, even where the HAL names the field float. */
static void sns_algorithm_result(QmiBuf *b, uint8_t tag, uint32_t svc)
{
    const W120lVhwPage *v = &g_vhw.p;
    uint8_t data[14] = { 0 };
    int32_t xyz[3] = { 0 };
    if (svc == 0x125) {
        data[0] = v->steps != 0;
        data[1] = 100;
        stl_le_p(data + 2, v->steps);
        qb_tlv(b, tag, data, 14);
        return;
    }
    switch (svc) {
    case 0x1f: xyz[0] = v->steps; break;
    case 0x2c:
        /* bioservice publishes originalBPM, filteredBPM, reliability.
         * Raw PPG belongs to the SMGR optical channel. */
        xyz[0] = xyz[1] = v->ppg_touch ? v->heart_rate : 0;
        xyz[2] = !v->ppg_touch ? 101 : (v->heart_rate ? 3 : 100);
        break;
    case 0x2d: xyz[0] = v->on_wrist; break;
    case 0x2e: xyz[0] = 1; break;
    }
    data[0] = 3;
    for (int i = 0; i < 3; i++) {
        stl_le_p(data + 1 + i * 4, xyz[i]);
    }
    qb_tlv(b, tag, data, 13);
}

static void sns_push_report_ind(SnsReportSlot *sl)
{
    if (!sl->active) { return; }
    int32_t d[3];
    sns_get_sample_q16(sl->sensor_id, sl->data_type, d);
    g_qmi_s.sample_ts = sns_ticks();

    QmiBuf ind = { .len = 0 };
    uint16_t msg_id;
    if (sl->service != 0x100) {
        uint32_t seq = sl->service == 0x2e ? g_vhw.p.wake_gesture_seq :
                                           g_vhw.p.sensor_seq;
        if (sl->service != 0x2c && sl->last_seq == seq) { return; }
        sl->last_seq = seq;
        msg_id = 5;
        qb_tlv_u8(&ind, 1, sl->report_id);
        qb_tlv_u32(&ind, 2, g_qmi_s.sample_ts);
        sns_algorithm_result(&ind, 3, sl->service);
        if (g_subsys.trace_sns) {
            fprintf(stderr, "[sns] report svc=%#x port=%u seq=%u steps=%d hr=%d\n",
                    sl->service, sl->cli_port, seq, g_vhw.p.steps, g_vhw.p.heart_rate);
        }
    } else if (!sl->is_buffering) {
        msg_id = SNS_SMGR_REPORT_IND;
        qb_tlv_u8(&ind, 0x01, sl->report_id);
        qb_tlv_u8(&ind, 0x02, 0); /* status = OK */
        qb_tlv_u16(&ind, 0x03, sl->rate_hz ? sl->rate_hz : 10); /* CurrentRate is u16 */
        /* TLV 0x04: Item array (1 item: SensorId, DataType, Data[3], TimeStamp, Flags, Quality) */
        QmiBuf it = { .len = 0 };
        qb_put_u8(&it, 1); /* Item_len = 1 */
        qb_put_u8(&it, sl->sensor_id);
        qb_put_u8(&it, sl->data_type);
        qb_put_u32(&it, (uint32_t)d[0]);
        qb_put_u32(&it, (uint32_t)d[1]);
        qb_put_u32(&it, (uint32_t)d[2]);
        qb_put_u32(&it, g_qmi_s.sample_ts);
        qb_put_u8(&it, 0); /* ItemFlags */
        qb_put_u8(&it, 0); /* ItemQuality = CURRENT_SAMPLE */
        qb_put_u8(&it, 0); /* ItemSensitivity */
        qb_tlv(&ind, 0x04, it.data, (uint16_t)it.len);
    } else {
        msg_id = SNS_SMGR_BUFFERING_IND;
        qb_tlv_u8(&ind, 0x01, sl->report_id);
        /* One index and one sample, both have a one-byte item count. */
        QmiBuf ix = { .len = 0 };
        qb_put_u8(&ix, 1);
        qb_put_u8(&ix, sl->sensor_id);
        qb_put_u8(&ix, sl->data_type);
        qb_put_u8(&ix, 0);
        qb_put_u8(&ix, 1);
        qb_put_u32(&ix, g_qmi_s.sample_ts);
        qb_put_u32(&ix, (uint32_t)sl->rate_hz << 16);
        qb_tlv(&ind, 0x02, ix.data, ix.len);
        QmiBuf sm = { .len = 0 };
        qb_put_u8(&sm, 1);
        qb_put_u32(&sm, (uint32_t)d[0]);
        qb_put_u32(&sm, (uint32_t)d[1]);
        qb_put_u32(&sm, (uint32_t)d[2]);
        qb_put_u16(&sm, 0);
        qb_put_u8(&sm, 0);
        qb_put_u8(&sm, 0);
        qb_tlv(&ind, 0x03, sm.data, (uint16_t)sm.len);
        qb_tlv_u8(&ind, 0x10, 0); /* IndType = ONLY_IND */
    }

    uint16_t tx = ++sl->ind_txid;
    if (!tx) { tx = ++sl->ind_txid; }
    if (sl->is_ipcrtr) {
        qmi_send_ipcrtr(sl->ipc_edge, sl->dst_port, sl->cli_node, sl->cli_port,
                        0x04, tx, msg_id, ind.data, ind.len);
    }
}

static void sns_tick_cb(void *opaque)
{
    bool any = false;
    for (int i = 0; i < SNS_MAX_REPORTS; i++) {
        if (g_qmi_s.reports[i].active) {
            any = true;
            sns_push_report_ind(&g_qmi_s.reports[i]);
        }
    }
    if (any && g_qmi_s.tick_timer) {
        timer_mod(g_qmi_s.tick_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 100000000LL); /* 10 Hz */
    }
}

static void qmi_sensors_dispatch(uint32_t edge, uint32_t svc_id, uint16_t msg_id,
                                 const uint8_t *tlvs, uint32_t tlv_len,
                                 bool is_ipcrtr, SmdChan *smd_chan,
                                 uint32_t dst_port, uint32_t cli_node, uint32_t cli_port,
                                 QmiBuf *resp)
{
    resp->len = 0;
    if (g_subsys.trace_sns) {
        fprintf(stderr, "[sns] REQ svc=0x%x msg=0x%04x len=%u\n",
                svc_id, msg_id, tlv_len);
    }

    if (msg_id == 0) { /* CANCEL */
        sns_slot(edge, dst_port, cli_node, cli_port, svc_id, -1, false);
        sns_tlv_common_resp(resp, 0, 0);
        return;
    }
    if (svc_id == 0x100 || svc_id == 0x00) {
        /* SNS_SMGR_SVC */
        switch (msg_id) {
        case SNS_SMGR_VERSION_REQ:
            sns_tlv_common_resp(resp, 0, 0);
            qb_tlv_u32(resp, 0x03, 19); /* interface_version_number */
            qb_tlv_u16(resp, 0x04, 0x26); /* max_message_id */
            break;

        case SNS_SMGR_ALL_SENSOR_INFO_REQ: {
            static const struct { uint8_t id; const char *short_name; } list[] = {
                { SNS_SMGR_ID_ACCEL,      "ACCEL" },
                { SNS_SMGR_ID_GYRO,       "GYRO" },
                { SNS_SMGR_ID_MAG,        "MAG" },
                { SNS_SMGR_ID_PRESSURE,   "PRESSURE" },
                { SNS_SMGR_ID_PROX_LIGHT, "PROX_LIGHT" },
                { SNS_SMGR_ID_HUMIDITY,   "HUMIDITY" },
                { SNS_SMGR_ID_HEART_RATE, "HEART_RATE" },
                { SNS_SMGR_ID_STEP_EVENT, "PEDOMETER" },
            };
            sns_tlv_common_resp(resp, 0, 0);
            QmiBuf ai = { .len = 0 };
            qb_put_u8(&ai, (uint8_t)ARRAY_SIZE(list));
            for (size_t i = 0; i < ARRAY_SIZE(list); i++) {
                uint8_t nl = (uint8_t)strlen(list[i].short_name);
                qb_put_u8(&ai, list[i].id);
                qb_put_u8(&ai, nl);
                qb_put_bytes(&ai, list[i].short_name, nl);
            }
            qb_tlv(resp, 0x03, ai.data, (uint16_t)ai.len);
            break;
        }

        case SNS_SMGR_SINGLE_SENSOR_INFO_REQ: {
            uint16_t sl = 0;
            const uint8_t *sv = qmi_find_tlv(tlvs, tlv_len, 0x01, &sl);
            uint8_t sid = (sv && sl >= 1) ? sv[0] : SNS_SMGR_ID_ACCEL;
            sns_tlv_common_resp(resp, 0, 0);
            sns_build_single_sensor_info(resp, sid);
            break;
        }

        case SNS_SMGR_REPORT_REQ:
        case SNS_SMGR_BUFFERING_REQ: {
            uint16_t l1 = 0, l2 = 0, l3 = 0;
            const uint8_t *t_rid = qmi_find_tlv(tlvs, tlv_len, 0x01, &l1);
            const uint8_t *t_act = qmi_find_tlv(tlvs, tlv_len, 0x02, &l2);
            const uint8_t *t_itm = qmi_find_tlv(tlvs, tlv_len,
                                                (msg_id == SNS_SMGR_REPORT_REQ) ? 0x05 : 0x04, &l3);
            uint8_t rid = (t_rid && l1 >= 1) ? t_rid[0] : 1;
            uint8_t act = (t_act && l2 >= 1) ? t_act[0] : 1; /* 1=ADD, 2=DELETE */
            uint8_t sid = (t_itm && l3 >= 2) ? t_itm[1] : SNS_SMGR_ID_ACCEL;
            uint8_t dt  = (t_itm && l3 >= 3) ? t_itm[2] : 0;

            SnsReportSlot *slot = sns_slot(edge, dst_port, cli_node, cli_port,
                                           svc_id, rid, act != 2);
            if (slot) {
                slot->is_ipcrtr = is_ipcrtr;
                slot->smd_chan = smd_chan;
                slot->is_buffering = (msg_id == SNS_SMGR_BUFFERING_REQ);
                slot->sensor_id = sid;
                slot->data_type = dt;
            } else if (act != 2) {
                sns_tlv_common_resp(resp, 1, 2);
                break;
            }
            sns_tlv_common_resp(resp, 0, 0);
            if (msg_id == SNS_SMGR_BUFFERING_REQ) {
                qb_tlv_u8(resp, 0x10, rid);
                qb_tlv_u8(resp, 0x11, 0); /* AckNak = ACK */
            } else {
                qb_tlv_u8(resp, 0x03, rid);
                qb_tlv_u8(resp, 0x04, 0); /* AckNak = ACK */
                qb_tlv_u8(resp, 0x05, 0); /* empty reason list */
            }
            break;
        }

        default:
            sns_tlv_common_resp(resp, 0, 0);
            break;
        }
    } else if (svc_id == 0x125 || svc_id == 0x1f ||
               (svc_id >= 0x2c && svc_id <= 0x2e)) {
        bool enable = msg_id == 2;
        if (enable || msg_id == 3) {
            if (!sns_slot(edge, dst_port, cli_node, cli_port, svc_id, 1, enable)
                && enable) {
                sns_tlv_common_resp(resp, 1, 2);
                return;
            }
        }
        sns_tlv_common_resp(resp, 0, 0);
        if (msg_id == 1) {
            qb_tlv_u32(resp, 3, 1);
            qb_tlv_u16(resp, 4, 0x23);
        } else {
            qb_tlv_u8(resp, 0x10, 1);
            if (msg_id == 4) {
                qb_tlv_u32(resp, 0x11, sns_ticks());
                sns_algorithm_result(resp, 0x12, svc_id);
            } else if (msg_id == 0x21) {
                qb_tlv_u32(resp, 0x11, 1);
                qb_tlv_u32(resp, 0x12, sns_ticks());
            } else if (msg_id == 0x23) {
                qb_tlv_u32(resp, 0x11, sns_ticks());
            }
        }
    } else if (svc_id == 0x118) {
        /* SNS_TIME2_SVC */
        sns_tlv_common_resp(resp, 0, 0);
        if (msg_id == 0x0002) { /* TIMESTAMP_REQ */
            uint64_t ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / msm_clock_div();
            qb_tlv_u32(resp, 0x10, sns_ticks());
            qb_tlv_u64(resp, 0x11, ns);
        }
    } else {
        /* SNS_DEBUG (0x107), SNS_DIAG_DSPS (0x108), SNS_SMGR_INTERNAL (0x10d),
         * SNS_SAM_* (0x104..0x129), and LG SNS_OEM_* (0x01f, 0x02c) */
        sns_tlv_common_resp(resp, 0, 0);
        if (msg_id == 0x0001) { /* VERSION_REQ */
            qb_tlv_u32(resp, 0x03, 1);
            qb_tlv_u16(resp, 0x04, 0x25);
        } else if (msg_id == 0x0002) { /* SAM/OEM ENABLE_REQ -> return instance_id */
            qb_tlv_u8(resp, 0x10, 1);
        } else if (msg_id == 0x0003) { /* SAM/OEM DISABLE_REQ -> return instance_id */
            qb_tlv_u8(resp, 0x10, 1);
        } else if (msg_id == 0x0004) { /* SAM/OEM GET_REPORT_REQ */
            qb_tlv_u8(resp, 0x10, 1);
            qb_tlv_u32(resp, 0x11, g_qmi_s.sample_ts);
        }
    }
}

static void qmi_sensors_handle_ipcrtr(uint32_t edge, uint32_t svc_id, uint32_t dst_port,
                                      uint32_t src_node, uint32_t src_port,
                                      const uint8_t *qmi, uint32_t len)
{
    if (len < 7) { return; }
    uint16_t tx_id   = lduw_le_p(qmi + 1);
    uint16_t msg_id  = lduw_le_p(qmi + 3);
    uint16_t tlv_len = lduw_le_p(qmi + 5);
    if (7 + tlv_len > len) { tlv_len = (uint16_t)(len - 7); }

    QmiBuf resp;
    qmi_sensors_dispatch(edge, svc_id, msg_id, qmi + 7, tlv_len,
                         true, NULL, dst_port, src_node, src_port, &resp);
    qmi_send_ipcrtr(edge, dst_port, src_node, src_port,
                    0x02, tx_id, msg_id, resp.data, resp.len);
}

/* Handle packets arriving on ADSP SMD "SENSOR" (/dev/smd_sns_adsp) */
static void qmi_sensors_handle_smd(SmdChan *c, const uint8_t *pkt, uint32_t len)
{
    if (g_subsys.trace_sns) {
        fprintf(stderr, "[sns-smd] RX %u bytes:", len);
        for (uint32_t i = 0; i < len && i < 32; i++) {
            fprintf(stderr, " %02x", pkt[i]);
        }
        fprintf(stderr, "\n");
    }
    /* Standard Qualcomm SMR header (12 bytes):
     *   [0..3]: dst_module(1), src_module(1), priority(1), txn_id(1)
     *   [4..7]: ext_clnt_id(1), msg_type(1: 0=REQ,1=RESP,2=IND), svc_num(1), pad(1)
     *   [8..11]: msg_id(2), body_len(2)
     */
    if (len < 12) { return; }
    uint8_t  dst_mod = pkt[0];
    uint8_t  src_mod = pkt[1];
    uint8_t  txn_id  = pkt[3];
    uint8_t  ext_cid = pkt[4];
    uint8_t  svc_num = pkt[6];
    uint16_t msg_id  = lduw_le_p(pkt + 8);
    uint16_t blen    = lduw_le_p(pkt + 10);
    if (12 + blen > len) { blen = (uint16_t)(len - 12); }

    QmiBuf resp;
    qmi_sensors_dispatch(SMD_EDGE_ADSP, 0x100 + svc_num, msg_id, pkt + 12, blen,
                         false, c, 0, 0, 0, &resp);

    uint8_t out[4200];
    if (12 + resp.len > sizeof(out)) { return; }
    out[0] = src_mod;   /* swap src/dst */
    out[1] = dst_mod;
    out[2] = pkt[2];    /* priority */
    out[3] = txn_id;
    out[4] = ext_cid;
    out[5] = 1;         /* SNS_SMR_MSG_TYPE_RESP */
    out[6] = svc_num;
    out[7] = 0;
    stw_le_p(out + 8, msg_id);
    stw_le_p(out + 10, (uint16_t)resp.len);
    if (resp.len) { memcpy(out + 12, resp.data, resp.len); }
    smd_send_pkt(c, out, 12 + resp.len);
}

static void msm_qmi_sensors_vhw_cb(bool s_chg, bool b_chg, bool r_chg)
{
    if (!s_chg) { return; }
    for (int i = 0; i < SNS_MAX_REPORTS; i++) {
        if (g_qmi_s.reports[i].active) {
            sns_push_report_ind(&g_qmi_s.reports[i]);
        }
    }
}

static void msm_qmi_sensors_init(void)
{
    memset(&g_qmi_s, 0, sizeof(g_qmi_s));
    g_qmi_s.tick_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sns_tick_cb, NULL);
    vhw_register_cb(msm_qmi_sensors_vhw_cb);
}
