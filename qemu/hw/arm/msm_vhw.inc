/*
 * Virtual Sensors, Battery, GPS, and Radio/Telephony MMIO + QOM control device
 * for the LG W120L QEMU machine.
 *
 * Mapped at MSM_VHW_BASE (0xf9ff1000, 4 KB).
 *   0x000..0x7ff : Host -> Guest state (read-only from guest)
 *   0x800..0xfff : Guest -> Host writeback (live call state, outgoing SMS, online flag)
 *
 * Host control via standard QEMU QMP on /machine/w120l-hw:
 *   {"execute":"qom-set","arguments":{"path":"/machine/w120l-hw","property":"cmd","value":"carrier=SKT;bars=5;battery=92,1,29.5,4150"}}
 *   {"execute":"qom-get","arguments":{"path":"/machine/w120l-hw","property":"state"}}
 */

#include <math.h>

#define MSM_VHW_BASE  0xf9ff1000u
#define MSM_VHW_MAGIC 0x57485631u   /* "1VHW" */

typedef struct __attribute__((packed)) W120lVhwPage {
    /* 0x000: Header */
    uint32_t magic;
    uint32_t version;
    uint32_t host_seq;
    uint32_t sensor_seq;

    /* 0x010: Motion sensors (int32 * 1000, orientation * 100) */
    int32_t accel_x, accel_y, accel_z;
    int32_t gyro_x, gyro_y, gyro_z;
    int32_t mag_x, mag_y, mag_z;
    int32_t orient_az, orient_pitch, orient_roll;

    /* 0x040: Health & environment sensors */
    int32_t pressure_x100;
    int32_t heart_rate;
    int32_t ppg_touch;
    int32_t ppg_raw;
    int32_t on_wrist;
    int32_t steps;
    int32_t light_lux;
    int32_t prox_mm;
    int32_t temp_x100;
    int32_t humidity_x100;
    uint32_t wake_gesture_seq;
    uint32_t reserved0;

    /* 0x070: GPS */
    int32_t gps_lat_e6;
    int32_t gps_lon_e6;
    int32_t gps_alt_x10;
    int32_t gps_speed_x100;
    int32_t gps_fix;
    int32_t gps_acc_x10;
    uint32_t pad_gps[2];

    /* 0x090: Battery */
    uint32_t batt_seq;
    int32_t batt_pct;
    int32_t batt_charging;      /* 0=discharging, 1=charging, 2=full */
    int32_t batt_temp_x10;
    int32_t batt_mv;
    uint32_t pad_batt[23];      /* pad to 0x100 */

    /* 0x100: Radio / Telephony config */
    uint32_t radio_seq;
    uint32_t radio_power;       /* 0=off, 1=on */
    uint32_t sim_state;         /* 0=absent, 1=ready, 2=pin, 3=puk */
    uint32_t reg_state;         /* 0=noservice, 1=home, 2=roaming, 3=searching, 4=denied */
    uint32_t net_type;          /* 0=none, 1=gsm, 2=umts, 3=lte */
    uint32_t signal_bars;       /* 0..5 */
    int32_t rssi_dbm;
    int32_t rsrp_dbm;
    uint32_t data_enabled;
    char carrier_name[64];      /* 0x124 */
    char mcc[8];                /* 0x164 */
    char mnc[8];                /* 0x16c */
    char imei[24];              /* 0x174 */
    char imsi[24];              /* 0x18c */
    char iccid[24];             /* 0x1a4 */
    char own_number[32];        /* 0x1bc */
    uint8_t pad_radio[0x200 - 0x1dc];

    /* 0x200: Host -> Guest call command */
    uint32_t call_cmd_seq;
    uint32_t call_cmd;          /* 1=incoming, 2=remote_answer, 3=remote_hangup, 4=hold, 5=resume */
    char call_number[32];       /* 0x208 */
    char call_name[64];         /* 0x228 */
    uint8_t pad_call[0x280 - 0x268];

    /* 0x280: Host -> Guest SMS command */
    uint32_t sms_cmd_seq;
    char sms_sender[32];        /* 0x284 */
    char sms_text[160];         /* 0x2a4 */
    uint8_t pad_host[0x800 - 0x344];

    /* 0x800: Guest -> Host writeback */
    uint32_t guest_seq;
    uint32_t guest_online;
    uint32_t live_call_state;   /* 0=idle, 1=dialing, 2=incoming, 3=active, 4=onHold */
    uint32_t live_call_origin;  /* 0=none, 1=incoming, 2=outgoing */
    uint32_t live_radio_power;
    char live_call_number[32];  /* 0x814 */
    uint32_t live_sms_out_seq;  /* 0x834 */
    char live_sms_out_to[32];   /* 0x838 */
    char live_sms_out_text[160];/* 0x858 */
    uint8_t pad_guest[0x1000 - 0x8f8];
} W120lVhwPage;

QEMU_BUILD_BUG_ON(sizeof(W120lVhwPage) != 0x1000);

static union {
    W120lVhwPage p;
    uint8_t raw[0x1000];
} g_vhw;

static void vhw_set_str(char *dst, size_t cap, const char *src)
{
    size_t n = strlen(src);
    if (n >= cap) { n = cap - 1; }
    memcpy(dst, src, n);
    memset(dst + n, 0, cap - n);
}

static void vhw_init_defaults(void)
{
    W120lVhwPage *v = &g_vhw.p;
    memset(v, 0, sizeof(*v));
    v->magic = MSM_VHW_MAGIC;
    v->version = 1;
    v->host_seq = 1;
    v->sensor_seq = 1;
    v->batt_seq = 1;
    v->radio_seq = 1;

    /* Default sensors: flat on table, Seoul, comfortable room, healthy pulse */
    v->accel_x = 0; v->accel_y = 0; v->accel_z = 9810;
    v->gyro_x = 0; v->gyro_y = 0; v->gyro_z = 0;
    v->mag_x = 0; v->mag_y = 45000; v->mag_z = 0;
    v->orient_az = 0; v->orient_pitch = 0; v->orient_roll = 0;
    v->pressure_x100 = 101325;
    v->heart_rate = 72;
    v->ppg_touch = 1;
    v->ppg_raw = 24500;
    v->on_wrist = 1;
    v->steps = 2540;
    v->light_lux = 300;
    v->prox_mm = 50;
    v->temp_x100 = 2450;
    v->humidity_x100 = 4500;

    /* Default GPS: Seoul */
    v->gps_lat_e6 = 37566500;
    v->gps_lon_e6 = 126978000;
    v->gps_alt_x10 = 500;
    v->gps_speed_x100 = 0;
    v->gps_fix = 1;
    v->gps_acc_x10 = 50;

    /* Default Battery */
    v->batt_pct = 85;
    v->batt_charging = 0;
    v->batt_temp_x10 = 285;
    v->batt_mv = 4050;

    /* Default Radio: LG U+ LTE Home, 4 bars, SIM ready */
    v->radio_power = 1;
    v->sim_state = 1;
    v->reg_state = 1;
    v->net_type = 3;
    v->signal_bars = 4;
    v->rssi_dbm = -75;
    v->rsrp_dbm = -112;
    v->data_enabled = 1;
    vhw_set_str(v->carrier_name, sizeof(v->carrier_name), "LG U+");
    vhw_set_str(v->mcc, sizeof(v->mcc), "450");
    vhw_set_str(v->mnc, sizeof(v->mnc), "06");
    vhw_set_str(v->imei, sizeof(v->imei), "358240051111110");
    vhw_set_str(v->imsi, sizeof(v->imsi), "450061234567890");
    vhw_set_str(v->iccid, sizeof(v->iccid), "89820612345678901234");
    vhw_set_str(v->own_number, sizeof(v->own_number), "010-1234-5678");
    v->live_radio_power = 1;
}

static uint64_t msm_vhw_read(void *opaque, hwaddr off, unsigned size)
{
    uint64_t val = 0;
    if (off + size <= 0x1000) {
        memcpy(&val, g_vhw.raw + off, size);
    }
    return val;
}

static void msm_vhw_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    /* Guest may only write to 0x800..0xfff writeback region */
    if (off >= 0x800 && off + size <= 0x1000) {
        memcpy(g_vhw.raw + off, &val, size);
    }
}

static const MemoryRegionOps msm_vhw_ops = {
    .read = msm_vhw_read,
    .write = msm_vhw_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void vhw_apply_kv(const char *key, const char *val, bool *s_chg, bool *b_chg, bool *r_chg)
{
    W120lVhwPage *v = &g_vhw.p;
    double a = 0, b = 0, c = 0, d = 0, e = 0;

    if (strcmp(key, "accel") == 0) {
        if (sscanf(val, "%lf,%lf,%lf", &a, &b, &c) == 3) {
            v->accel_x = (int32_t)llround(a * 1000.0);
            v->accel_y = (int32_t)llround(b * 1000.0);
            v->accel_z = (int32_t)llround(c * 1000.0);
            *s_chg = true;
        }
    } else if (strcmp(key, "gyro") == 0) {
        if (sscanf(val, "%lf,%lf,%lf", &a, &b, &c) == 3) {
            v->gyro_x = (int32_t)llround(a * 1000.0);
            v->gyro_y = (int32_t)llround(b * 1000.0);
            v->gyro_z = (int32_t)llround(c * 1000.0);
            *s_chg = true;
        }
    } else if (strcmp(key, "mag") == 0) {
        if (sscanf(val, "%lf,%lf,%lf", &a, &b, &c) == 3) {
            v->mag_x = (int32_t)llround(a * 1000.0);
            v->mag_y = (int32_t)llround(b * 1000.0);
            v->mag_z = (int32_t)llround(c * 1000.0);
            *s_chg = true;
        }
    } else if (strcmp(key, "orient") == 0) {
        if (sscanf(val, "%lf,%lf,%lf", &a, &b, &c) == 3) {
            v->orient_az = (int32_t)llround(a * 100.0);
            v->orient_pitch = (int32_t)llround(b * 100.0);
            v->orient_roll = (int32_t)llround(c * 100.0);
            *s_chg = true;
        }
    } else if (strcmp(key, "pressure") == 0) {
        v->pressure_x100 = (int32_t)llround(atof(val) * 100.0); *s_chg = true;
    } else if (strcmp(key, "heart_rate") == 0) {
        v->heart_rate = atoi(val); *s_chg = true;
    } else if (strcmp(key, "ppg_touch") == 0) {
        v->ppg_touch = atoi(val) ? 1 : 0; *s_chg = true;
    } else if (strcmp(key, "ppg_raw") == 0) {
        v->ppg_raw = atoi(val); *s_chg = true;
    } else if (strcmp(key, "on_wrist") == 0) {
        v->on_wrist = atoi(val) ? 1 : 0; *s_chg = true;
    } else if (strcmp(key, "steps") == 0) {
        v->steps = MAX(0, atoi(val)); *s_chg = true;
    } else if (strcmp(key, "light") == 0) {
        v->light_lux = atoi(val); *s_chg = true;
    } else if (strcmp(key, "prox") == 0) {
        v->prox_mm = (int32_t)llround(atof(val) * 10.0); *s_chg = true;
    } else if (strcmp(key, "temp") == 0) {
        v->temp_x100 = (int32_t)llround(atof(val) * 100.0); *s_chg = true;
    } else if (strcmp(key, "humidity") == 0) {
        v->humidity_x100 = (int32_t)llround(atof(val) * 100.0); *s_chg = true;
    } else if (strcmp(key, "wake_gesture") == 0) {
        v->wake_gesture_seq++; *s_chg = true;
    } else if (strcmp(key, "gps") == 0) {
        int n = sscanf(val, "%lf,%lf,%lf,%lf,%lf", &a, &b, &c, &d, &e);
        if (n >= 2) {
            v->gps_lat_e6 = (int32_t)llround(a * 1000000.0);
            v->gps_lon_e6 = (int32_t)llround(b * 1000000.0);
            if (n >= 3) { v->gps_alt_x10 = (int32_t)llround(c * 10.0); }
            if (n >= 4) { v->gps_speed_x100 = (int32_t)llround(d * 100.0); }
            if (n >= 5) { v->gps_fix = ((int)e) ? 1 : 0; }
            *s_chg = true;
        }
    } else if (strcmp(key, "battery") == 0) {
        int n = sscanf(val, "%lf,%lf,%lf,%lf", &a, &b, &c, &d);
        if (n >= 1) {
            int pct = (int)a;
            if (pct < 0) { pct = 0; } else if (pct > 100) { pct = 100; }
            v->batt_pct = pct;
            if (n >= 2) { v->batt_charging = b != 0; }
            if (n >= 3) { v->batt_temp_x10 = (int32_t)llround(CLAMP(c, -30.0, 79.0) * 10.0); }
            if (n >= 4) { v->batt_mv = (int32_t)CLAMP(d, 0.0, 5000.0); }
            *b_chg = true;
        }
    } else if (strcmp(key, "radio_power") == 0) {
        v->radio_power = atoi(val) ? 1 : 0; *r_chg = true;
    } else if (strcmp(key, "sim") == 0) {
        if (strcmp(val, "absent") == 0 || strcmp(val, "0") == 0) { v->sim_state = 0; }
        else if (strcmp(val, "ready") == 0 || strcmp(val, "1") == 0) { v->sim_state = 1; }
        else if (strcmp(val, "pin") == 0 || strcmp(val, "2") == 0) { v->sim_state = 2; }
        else if (strcmp(val, "puk") == 0 || strcmp(val, "3") == 0) { v->sim_state = 3; }
        *r_chg = true;
    } else if (strcmp(key, "reg") == 0) {
        if (strcmp(val, "noservice") == 0 || strcmp(val, "0") == 0) { v->reg_state = 0; }
        else if (strcmp(val, "home") == 0 || strcmp(val, "1") == 0) { v->reg_state = 1; }
        else if (strcmp(val, "roaming") == 0 || strcmp(val, "2") == 0) { v->reg_state = 2; }
        else if (strcmp(val, "searching") == 0 || strcmp(val, "3") == 0) { v->reg_state = 3; }
        else if (strcmp(val, "denied") == 0 || strcmp(val, "4") == 0) { v->reg_state = 4; }
        *r_chg = true;
    } else if (strcmp(key, "net_type") == 0) {
        if (strcmp(val, "none") == 0 || strcmp(val, "0") == 0) { v->net_type = 0; }
        else if (strcmp(val, "gsm") == 0 || strcmp(val, "2g") == 0 || strcmp(val, "1") == 0) { v->net_type = 1; }
        else if (strcmp(val, "umts") == 0 || strcmp(val, "3g") == 0 || strcmp(val, "2") == 0) { v->net_type = 2; }
        else if (strcmp(val, "lte") == 0 || strcmp(val, "4g") == 0 || strcmp(val, "3") == 0) { v->net_type = 3; }
        *r_chg = true;
    } else if (strcmp(key, "bars") == 0) {
        int bars = atoi(val);
        if (bars < 0) { bars = 0; } else if (bars > 5) { bars = 5; }
        v->signal_bars = (uint32_t)bars;
        v->rssi_dbm = -113 + bars * 10;
        /* W120L U+ thresholds: -125, -122, -118, -114, -110. */
        static const int rsrp[] = { -130, -124, -120, -116, -112, -88 };
        v->rsrp_dbm = rsrp[bars];
        *r_chg = true;
    } else if (strcmp(key, "rssi") == 0) {
        v->rssi_dbm = CLAMP(atoi(val), -125, 0); *r_chg = true;
    } else if (strcmp(key, "rsrp") == 0) {
        v->rsrp_dbm = CLAMP(atoi(val), -140, -44); *r_chg = true;
    } else if (strcmp(key, "data") == 0) {
        v->data_enabled = atoi(val) ? 1 : 0; *r_chg = true;
    } else if (strcmp(key, "carrier") == 0) {
        vhw_set_str(v->carrier_name, sizeof(v->carrier_name), val); *r_chg = true;
    } else if (strcmp(key, "mcc") == 0) {
        vhw_set_str(v->mcc, sizeof(v->mcc), val); *r_chg = true;
    } else if (strcmp(key, "mnc") == 0) {
        vhw_set_str(v->mnc, sizeof(v->mnc), val); *r_chg = true;
    } else if (strcmp(key, "imei") == 0) {
        vhw_set_str(v->imei, sizeof(v->imei), val); *r_chg = true;
    } else if (strcmp(key, "imsi") == 0) {
        vhw_set_str(v->imsi, sizeof(v->imsi), val); *r_chg = true;
    } else if (strcmp(key, "iccid") == 0) {
        vhw_set_str(v->iccid, sizeof(v->iccid), val); *r_chg = true;
    } else if (strcmp(key, "own_number") == 0) {
        vhw_set_str(v->own_number, sizeof(v->own_number), val); *r_chg = true;
    } else if (strcmp(key, "call_incoming") == 0) {
        const char *bar = strchr(val, '|');
        if (bar) {
            char num[32];
            size_t nl = MIN((size_t)(bar - val), sizeof(num) - 1);
            memcpy(num, val, nl); num[nl] = 0;
            vhw_set_str(v->call_number, sizeof(v->call_number), num);
            vhw_set_str(v->call_name, sizeof(v->call_name), bar + 1);
        } else {
            vhw_set_str(v->call_number, sizeof(v->call_number), val);
            vhw_set_str(v->call_name, sizeof(v->call_name), "");
        }
        v->call_cmd = 1;
        v->call_cmd_seq++;
        *r_chg = true;
    } else if (strcmp(key, "call_answer") == 0) {
        v->call_cmd = 2; v->call_cmd_seq++; *r_chg = true;
    } else if (strcmp(key, "call_hangup") == 0) {
        v->call_cmd = 3; v->call_cmd_seq++; *r_chg = true;
    } else if (strcmp(key, "call_hold") == 0) {
        v->call_cmd = 4; v->call_cmd_seq++; *r_chg = true;
    } else if (strcmp(key, "call_resume") == 0) {
        v->call_cmd = 5; v->call_cmd_seq++; *r_chg = true;
    } else if (strcmp(key, "sms") == 0) {
        const char *bar = strchr(val, '|');
        if (bar) {
            char snd[32];
            size_t sl = MIN((size_t)(bar - val), sizeof(snd) - 1);
            memcpy(snd, val, sl); snd[sl] = 0;
            vhw_set_str(v->sms_sender, sizeof(v->sms_sender), snd);
            vhw_set_str(v->sms_text, sizeof(v->sms_text), bar + 1);
        } else {
            vhw_set_str(v->sms_sender, sizeof(v->sms_sender), "010-9876-5432");
            vhw_set_str(v->sms_text, sizeof(v->sms_text), val);
        }
        v->sms_cmd_seq++;
        *r_chg = true;
    }
}

typedef void (*VhwChangeCb)(bool s_chg, bool b_chg, bool r_chg);
static VhwChangeCb g_vhw_cbs[8];
static int g_vhw_ncbs;

static void vhw_register_cb(VhwChangeCb cb)
{
    if (g_vhw_ncbs < (int)ARRAY_SIZE(g_vhw_cbs)) {
        g_vhw_cbs[g_vhw_ncbs++] = cb;
    }
}

static void vhw_prop_set_cmd(Object *obj, const char *value, Error **errp)
{
    W120lVhwPage old = g_vhw.p;
    char *copy = g_strdup(value);
    char *p = copy;
    bool s_chg = false, b_chg = false, r_chg = false;

    while (p && *p) {
        char *semi = strchr(p, ';');
        if (semi) { *semi = '\0'; }
        char *eq = strchr(p, '=');
        if (eq) {
            *eq = '\0';
            vhw_apply_kv(p, eq + 1, &s_chg, &b_chg, &r_chg);
        }
        p = semi ? semi + 1 : NULL;
    }
    if (s_chg) { g_vhw.p.sensor_seq++; }
    if (b_chg) { g_vhw.p.batt_seq++; }
    /* A call or SMS can share a command with an independent radio edit. */
    if (r_chg && memcmp(&old.radio_power, &g_vhw.p.radio_power,
                        offsetof(W120lVhwPage, pad_radio) -
                        offsetof(W120lVhwPage, radio_power))) {
        g_vhw.p.radio_seq++;
    }
    if (s_chg || b_chg || r_chg) {
        smp_wmb();
        g_vhw.p.host_seq++;
        for (int i = 0; i < g_vhw_ncbs; i++) {
            g_vhw_cbs[i](s_chg, b_chg, r_chg);
        }
    }
    g_free(copy);
}

static char *vhw_prop_get_cmd(Object *obj, Error **errp)
{
    return g_strdup("");
}

static void vhw_json_esc(GString *gs, const char *s, size_t maxlen)
{
    size_t i;
    g_string_append_c(gs, '"');
    for (i = 0; i < maxlen && s[i]; i++) {
        unsigned char ch = (unsigned char)s[i];
        if (ch == '"' || ch == '\\') { g_string_append_c(gs, '\\'); g_string_append_c(gs, ch); }
        else if (ch >= 0x20) { g_string_append_c(gs, ch); }
    }
    g_string_append_c(gs, '"');
}

static char *vhw_prop_get_state(Object *obj, Error **errp)
{
    const W120lVhwPage *v = &g_vhw.p;
    static const char *sim_s[] = { "absent", "ready", "pin", "puk" };
    static const char *reg_s[] = { "noservice", "home", "roaming", "searching", "denied" };
    static const char *net_s[] = { "none", "gsm", "umts", "lte" };
    static const char *call_s[] = { "idle", "dialing", "incoming", "active", "onHold" };
    static const char *orig_s[] = { "none", "incoming", "outgoing" };
    GString *gs = g_string_sized_new(1024);

    g_string_append_printf(gs,
        "{\"host_seq\":%u,\"guest_online\":%u,"
        "\"accel\":[%.3f,%.3f,%.3f],\"gyro\":[%.3f,%.3f,%.3f],\"mag\":[%.3f,%.3f,%.3f],"
        "\"orient\":[%.2f,%.2f,%.2f],\"pressure\":%.2f,\"heart_rate\":%d,"
        "\"ppg_raw\":%d,\"ppg_touch\":%d,\"on_wrist\":%d,\"steps\":%d,\"light\":%d,\"prox\":%.1f,"
        "\"temp\":%.2f,\"humidity\":%.2f,"
        "\"gps\":[%.6f,%.6f,%.1f,%.2f,%d],"
        "\"battery\":[%d,%d,%.1f,%d],"
        "\"radio_power\":%u,\"sim\":\"%s\",\"reg\":\"%s\",\"net_type\":\"%s\","
        "\"bars\":%u,\"rssi\":%d,\"rsrp\":%d,\"data\":%u,\"carrier\":",
        v->host_seq, v->guest_online,
        v->accel_x / 1000.0, v->accel_y / 1000.0, v->accel_z / 1000.0,
        v->gyro_x / 1000.0, v->gyro_y / 1000.0, v->gyro_z / 1000.0,
        v->mag_x / 1000.0, v->mag_y / 1000.0, v->mag_z / 1000.0,
        v->orient_az / 100.0, v->orient_pitch / 100.0, v->orient_roll / 100.0,
        v->pressure_x100 / 100.0, v->heart_rate,
        v->ppg_raw, v->ppg_touch, v->on_wrist, v->steps, v->light_lux, v->prox_mm / 10.0,
        v->temp_x100 / 100.0, v->humidity_x100 / 100.0,
        v->gps_lat_e6 / 1000000.0, v->gps_lon_e6 / 1000000.0, v->gps_alt_x10 / 10.0,
        v->gps_speed_x100 / 100.0, v->gps_fix,
        v->batt_pct, v->batt_charging, v->batt_temp_x10 / 10.0, v->batt_mv,
        v->radio_power,
        sim_s[v->sim_state < 4 ? v->sim_state : 0],
        reg_s[v->reg_state < 5 ? v->reg_state : 0],
        net_s[v->net_type < 4 ? v->net_type : 0],
        v->signal_bars, v->rssi_dbm, v->rsrp_dbm, v->data_enabled);
    vhw_json_esc(gs, v->carrier_name, sizeof(v->carrier_name));
    g_string_append(gs, ",\"mcc\":"); vhw_json_esc(gs, v->mcc, sizeof(v->mcc));
    g_string_append(gs, ",\"mnc\":"); vhw_json_esc(gs, v->mnc, sizeof(v->mnc));
    g_string_append(gs, ",\"imei\":"); vhw_json_esc(gs, v->imei, sizeof(v->imei));
    g_string_append(gs, ",\"imsi\":"); vhw_json_esc(gs, v->imsi, sizeof(v->imsi));
    g_string_append(gs, ",\"iccid\":"); vhw_json_esc(gs, v->iccid, sizeof(v->iccid));
    g_string_append(gs, ",\"own_number\":"); vhw_json_esc(gs, v->own_number, sizeof(v->own_number));
    g_string_append_printf(gs, ",\"call_state\":\"%s\",\"call_origin\":\"%s\",\"call_number\":",
        call_s[v->live_call_state < 5 ? v->live_call_state : 0],
        orig_s[v->live_call_origin < 3 ? v->live_call_origin : 0]);
    vhw_json_esc(gs, v->live_call_number, sizeof(v->live_call_number));
    g_string_append_c(gs, '}');
    return g_string_free(gs, FALSE);
}

static void msm_vhw_init(MemoryRegion *sysmem, Object *machine_obj)
{
    MemoryRegion *mr = g_new0(MemoryRegion, 1);
    Object *ctl = object_new("container");

    vhw_init_defaults();
    memory_region_init_io(mr, NULL, &msm_vhw_ops, NULL, "msm-vhw", 0x1000);
    memory_region_add_subregion_overlap(sysmem, MSM_VHW_BASE, mr, 40);

    object_property_add_child(machine_obj, "w120l-hw", ctl);
    object_property_add_str(ctl, "cmd", vhw_prop_get_cmd, vhw_prop_set_cmd);
    object_property_add_str(ctl, "state", vhw_prop_get_state, NULL);
    object_unref(ctl);
}
