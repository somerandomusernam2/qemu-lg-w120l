/* w120l-control.c - LG W120L QEMU Hardware Control Panel.
 * Connects to QEMU's QMP TCP socket (default 127.0.0.1:4444) and provides:
 *   Tab 1 (Buttons):           3 physical side buttons (short & long press) + live status card
 *   Tab 2 (Sensors & Battery): Live-editable Battery/Charger, Motion, Health, Env, & GPS sensors
 *   Tab 3 (Radio & Calls):     Live-editable Cellular, SIM, Carrier, IMEI/IMSI/ICCID/Number,
 *                              Fake Incoming/Outgoing Call controls, and Fake SMS sender.
 *
 * Build (MSYS2 UCRT64):
 *   gcc -O2 -Wall -mwindows -s w120l-control.c -o w120l-control.exe -lws2_32 -lgdi32 -luser32 -lcomctl32
 */
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <commctrl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

#define TIMER_RECONNECT 1
#define TIMER_POLL      2
#define TIMER_MIN_HOLD  3
#define TIMER_TOAST     4

#define NUM_BTNS 3
#define NUM_TABS 4

#define WND_W 440
#define WND_H 648

/* Control IDs */
enum {
    /* Tab 1: Sensors & Battery */
    ID_PRESET_REST = 1001,
    ID_PRESET_WALK,
    ID_PRESET_RUN,
    ID_PRESET_CHARGE,
    ID_BATT_PCT = 1010,
    ID_BATT_TEMP,
    ID_BATT_MV,
    ID_BATT_CHG,
    ID_ACCEL_X = 1020, ID_ACCEL_Y, ID_ACCEL_Z,
    ID_GYRO_X,  ID_GYRO_Y,  ID_GYRO_Z,
    ID_MAG_X,   ID_MAG_Y,   ID_MAG_Z,
    ID_ORI_AZ,  ID_ORI_PI,  ID_ORI_RO,
    ID_HR = 1040, ID_STEPS, ID_PPG_TOUCH, ID_ON_WRIST,
    ID_PRESSURE, ID_LIGHT, ID_PROX,
    ID_TEMP, ID_HUMID,
    ID_GPS_LAT = 1050, ID_GPS_LON, ID_GPS_ALT, ID_GPS_SPD, ID_GPS_FIX,
    ID_SENS_SYNC = 1060,
    ID_SENS_APPLY, ID_WAKE, ID_PPG_RAW,

    ID_MANAGER = 3000,
    /* Tab 2: Radio & Calls */
    ID_RAD_PWR = 2001,
    ID_RAD_DATA,
    ID_RAD_SIM,
    ID_RAD_REG,
    ID_RAD_NET,
    ID_RAD_BARS,
    ID_RAD_RSSI,
    ID_RAD_RSRP,
    ID_RAD_CARRIER,
    ID_RAD_MCC,
    ID_RAD_MNC,
    ID_RAD_IMEI,
    ID_RAD_IMSI,
    ID_RAD_ICCID,
    ID_RAD_OWN_NUM,
    ID_RAD_APPLY,
    ID_CALL_NUM = 2030,
    ID_CALL_NAME,
    ID_CALL_INCOMING,
    ID_CALL_ANSWER,
    ID_CALL_HOLD,
    ID_CALL_HANGUP,
    ID_SMS_SENDER = 2040,
    ID_SMS_TEXT,
    ID_SMS_SEND,
};

typedef struct {
    const char *title;
    const char *subtitle;
    const char *qcode;
    RECT rc;
    int hovered;
    int pressed;
    int sent_down;
    DWORD down_tick;
    int pending_release;
} SideBtn;

static SideBtn g_btns[NUM_BTNS] = {
    { "Top Button",    "Quick Settings / HotKey", "1", {0}, 0, 0, 0, 0, 0 },
    { "Middle Button", "Power / Home / Apps",     "2", {0}, 0, 0, 0, 0, 0 },
    { "Bottom Button", "Back",                    "3", {0}, 0, 0, 0, 0, 0 },
};

static const char *g_tab_names[NUM_TABS] = { "Buttons", "Sensors", "Radio", "Companion" };
static RECT g_rc_tabs[NUM_TABS];
static int  g_cur_tab = 0;
static int  g_hover_tab = -1;

/* QMP connection state */
static char   g_host[128] = "127.0.0.1";
static int    g_port = 4444;
static SOCKET g_sock = INVALID_SOCKET;
static int    g_connected = 0;
static int    g_synced_once = 0;
static int    g_topmost = 1;
static RECT   g_rc_topmost = {0};
static int    g_hover_topmost = 0;
static int    g_active_btn = -1;

/* Live state parsed from /machine/w120l-hw */
static struct {
    int    batt_pct, batt_chg, batt_mv;
    double batt_temp;
    int    hr, steps;
    double pressure;
    char   carrier[64];
    char   net_type[16];
    char   sim[16];
    char   reg[16];
    int    bars;
    char   call_state[16];
    char   call_origin[16];
    char   call_number[32];
} g_live = {
    85, 0, 4050, 28.5, 72, 2540, 1013.25,
    "LG U+", "lte", "ready", "home", 4, "idle", "none", ""
};

static char g_toast[96] = "";

/* Window & GDI handles */
static HWND   g_hwnd = NULL;
static HFONT  g_font_title = NULL;
static HFONT  g_font_btn   = NULL;
static HFONT  g_font_sub   = NULL;
static HFONT  g_font_small = NULL;
static HFONT  g_font_bold  = NULL;
static HBRUSH g_br_bg      = NULL;
static HBRUSH g_br_card    = NULL;
static HBRUSH g_br_edit    = NULL;

/* Tab child control tracking for fast show/hide */
#define MAX_TAB_CTRLS 128
static HWND g_tab_ctrls[NUM_TABS][MAX_TAB_CTRLS];
static int  g_tab_nctrls[NUM_TABS] = {0};

static void register_ctrl(int tab, HWND h)
{
    if (tab >= 0 && tab < NUM_TABS && g_tab_nctrls[tab] < MAX_TAB_CTRLS) {
        g_tab_ctrls[tab][g_tab_nctrls[tab]++] = h;
    }
}

/* ------------------------------------------------------------------ */
/* Minimal JSON helpers (for QMP /machine/w120l-hw state)             */
/* ------------------------------------------------------------------ */

static const char *json_find_key(const char *js, const char *key)
{
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char *p = strstr(js, pat);
    if (!p) return NULL;
    p += strlen(pat);
    while (*p == ' ' || *p == '\t') p++;
    return p;
}

static int json_get_str(const char *js, const char *key, char *out, size_t cap)
{
    const char *p = json_find_key(js, key);
    if (!p || *p != '"') return 0;
    p++;
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < cap) {
        if (*p == '\\' && p[1]) { p++; }
        out[i++] = *p++;
    }
    out[i] = '\0';
    return 1;
}

static int json_get_int(const char *js, const char *key, int *out)
{
    const char *p = json_find_key(js, key);
    if (!p) return 0;
    *out = atoi(p);
    return 1;
}

static int json_get_dbl(const char *js, const char *key, double *out)
{
    const char *p = json_find_key(js, key);
    if (!p) return 0;
    *out = atof(p);
    return 1;
}

static int json_get_arr(const char *js, const char *key, double *vals, int maxn)
{
    const char *p = json_find_key(js, key);
    if (!p || *p != '[') return 0;
    p++;
    int n = 0;
    while (*p && *p != ']' && n < maxn) {
        while (*p == ' ' || *p == ',') p++;
        if (*p == ']' || !*p) break;
        char *end = NULL;
        vals[n++] = strtod(p, &end);
        if (!end || end == p) break;
        p = end;
    }
    return n;
}

/* Unescape JSON string inside {"return": "..."} */
static int qmp_extract_return_str(const char *resp, char *out, size_t cap)
{
    const char *p = strstr(resp, "\"return\"");
    if (!p) return 0;
    p = strchr(p + 8, ':');
    if (!p) return 0;
    p++;
    while (*p == ' ' || *p == '\t') p++;
    if (*p != '"') return 0;
    p++;
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < cap) {
        if (*p == '\\' && p[1]) {
            p++;
            if (*p == 'n') out[i++] = '\n';
            else if (*p == 'r') out[i++] = '\r';
            else if (*p == 't') out[i++] = '\t';
            else out[i++] = *p;
            p++;
        } else {
            out[i++] = *p++;
        }
    }
    out[i] = '\0';
    return 1;
}

static void append_field(char *dst, size_t cap, size_t *pos, const char *s)
{
    while (*s && *pos + 2 < cap) {
        unsigned char c = (unsigned char)*s++;
        if (c >= 0x20 && c != ';') {
            dst[(*pos)++] = (char)c;
        }
    }
    dst[*pos] = '\0';
}

/* ------------------------------------------------------------------ */
/* QMP Client                                                         */
/* ------------------------------------------------------------------ */

static void qmp_close(void)
{
    if (g_sock != INVALID_SOCKET) {
        closesocket(g_sock);
        g_sock = INVALID_SOCKET;
    }
    if (g_connected) {
        g_connected = 0;
        g_synced_once = 0;
        if (g_hwnd) InvalidateRect(g_hwnd, NULL, FALSE);
    }
}

static int qmp_send_all(const char *s)
{
    if (g_sock == INVALID_SOCKET) return -1;
    int len = (int)strlen(s);
    int off = 0;
    while (off < len) {
        int n = send(g_sock, s + off, len - off, 0);
        if (n <= 0) {
            int err = WSAGetLastError();
            if (err == WSAEWOULDBLOCK) {
                Sleep(2);
                continue;
            }
            qmp_close();
            return -1;
        }
        off += n;
    }
    return 0;
}

static void qmp_drain(void)
{
    if (g_sock == INVALID_SOCKET) return;
    char buf[2048];
    for (;;) {
        int n = recv(g_sock, buf, sizeof(buf), 0);
        if (n > 0) continue;
        if (n == 0) { qmp_close(); return; }
        if (WSAGetLastError() == WSAEWOULDBLOCK) return;
        qmp_close();
        return;
    }
}

/* Synchronous QMP command with short timeout; skips async "event" lines */
static int qmp_rpc(const char *req, char *out, size_t out_cap)
{
    if (!g_connected) return -1;
    qmp_drain();
    if (qmp_send_all(req) != 0) return -1;

    char acc[4096];
    size_t alen = 0;
    acc[0] = '\0';
    DWORD deadline = GetTickCount() + 250;

    while (GetTickCount() < deadline) {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(g_sock, &rfds);
        struct timeval tv = { 0, 50000 };
        int r = select(0, &rfds, NULL, NULL, &tv);
        if (r < 0) { qmp_close(); return -1; }
        if (r == 0) continue;
        int n = recv(g_sock, acc + alen, (int)(sizeof(acc) - 1 - alen), 0);
        if (n <= 0) {
            if (n == 0 || WSAGetLastError() != WSAEWOULDBLOCK) { qmp_close(); return -1; }
            continue;
        }
        alen += (size_t)n;
        acc[alen] = '\0';

        /* Process complete lines */
        char *p = acc;
        char *nl;
        while ((nl = strchr(p, '\n')) != NULL) {
            *nl = '\0';
            if (strstr(p, "\"return\"") || strstr(p, "\"error\"")) {
                if (out && out_cap > 0) {
                    snprintf(out, out_cap, "%s", p);
                }
                return 0;
            }
            p = nl + 1;
        }
        if (p != acc) {
            size_t rem = strlen(p);
            memmove(acc, p, rem + 1);
            alen = rem;
        }
        if (alen + 1 >= sizeof(acc)) break;
    }
    return -1;
}

static void show_toast(const char *msg)
{
    strncpy(g_toast, msg, sizeof(g_toast) - 1);
    g_toast[sizeof(g_toast) - 1] = '\0';
    if (g_hwnd) {
        SetTimer(g_hwnd, TIMER_TOAST, 2200, NULL);
        InvalidateRect(g_hwnd, NULL, FALSE);
    }
}

static int qmp_vhw_cmd(const char *kv_cmd)
{
    if (!g_connected) {
        show_toast("Not connected to QEMU");
        return -1;
    }
    char buf[2048];
    size_t pos = 0;
    pos += (size_t)snprintf(buf, sizeof(buf),
        "{\"execute\":\"qom-set\",\"arguments\":{\"path\":\"/machine/w120l-hw\",\"property\":\"cmd\",\"value\":\"");
    /* Allow ';' separator in kv_cmd, escape quotes & backslashes */
    for (const char *s = kv_cmd; *s && pos + 8 < sizeof(buf); s++) {
        if (*s == '"' || *s == '\\') {
            buf[pos++] = '\\';
            buf[pos++] = *s;
        } else if ((unsigned char)*s >= 0x20) {
            buf[pos++] = *s;
        }
    }
    snprintf(buf + pos, sizeof(buf) - pos, "\"}}\n");
    char resp[512];
    if (qmp_rpc(buf, resp, sizeof(resp)) == 0 && strstr(resp, "\"return\"")) {
        return 0;
    }
    return -1;
}

static void set_edit_str(int id, const char *s)
{
    HWND h = GetDlgItem(g_hwnd, id);
    if (h) SetWindowTextA(h, s);
}

static void set_edit_fmt(int id, const char *fmt, ...)
{
    char tmp[64];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    set_edit_str(id, tmp);
}

static void get_edit_str(int id, char *out, size_t cap)
{
    HWND h = GetDlgItem(g_hwnd, id);
    if (h) GetWindowTextA(h, out, (int)cap);
    else if (cap) out[0] = '\0';
}

static void set_chk(int id, int v)
{
    HWND h = GetDlgItem(g_hwnd, id);
    if (h) SendMessageA(h, BM_SETCHECK, v ? BST_CHECKED : BST_UNCHECKED, 0);
}

static int get_chk(int id)
{
    HWND h = GetDlgItem(g_hwnd, id);
    return (h && SendMessageA(h, BM_GETCHECK, 0, 0) == BST_CHECKED) ? 1 : 0;
}

static void set_combo_str(int id, const char *val)
{
    HWND h = GetDlgItem(g_hwnd, id);
    if (!h) return;
    int idx = (int)SendMessageA(h, CB_FINDSTRINGEXACT, (WPARAM)-1, (LPARAM)val);
    if (idx >= 0) SendMessageA(h, CB_SETCURSEL, (WPARAM)idx, 0);
}

static void get_combo_str(int id, char *out, size_t cap)
{
    HWND h = GetDlgItem(g_hwnd, id);
    if (!h) { if (cap) out[0] = '\0'; return; }
    int idx = (int)SendMessageA(h, CB_GETCURSEL, 0, 0);
    if (idx >= 0) {
        char tmp[64];
        SendMessageA(h, CB_GETLBTEXT, (WPARAM)idx, (LPARAM)tmp);
        if (cap) lstrcpynA(out, tmp, (int)cap);
    } else if (cap) {
        out[0] = '\0';
    }
}

/* Poll /machine/w120l-hw state; if fill_forms != 0, populate all edit boxes */
static int qmp_poll_state(int fill_forms)
{
    if (!g_connected) return -1;
    char resp[3072], js[2048];
    if (qmp_rpc("{\"execute\":\"qom-get\",\"arguments\":{\"path\":\"/machine/w120l-hw\",\"property\":\"state\"}}\n",
                resp, sizeof(resp)) != 0) {
        return -1;
    }
    if (!qmp_extract_return_str(resp, js, sizeof(js))) return -1;

    double arr[6];
    if (json_get_arr(js, "battery", arr, 4) >= 4) {
        g_live.batt_pct  = (int)arr[0];
        g_live.batt_chg  = (int)arr[1];
        g_live.batt_temp = arr[2];
        g_live.batt_mv   = (int)arr[3];
    }
    json_get_int(js, "heart_rate", &g_live.hr);
    json_get_int(js, "steps", &g_live.steps);
    json_get_dbl(js, "pressure", &g_live.pressure);
    json_get_str(js, "carrier", g_live.carrier, sizeof(g_live.carrier));
    json_get_str(js, "net_type", g_live.net_type, sizeof(g_live.net_type));
    json_get_str(js, "sim", g_live.sim, sizeof(g_live.sim));
    json_get_str(js, "reg", g_live.reg, sizeof(g_live.reg));
    json_get_int(js, "bars", &g_live.bars);
    json_get_str(js, "call_state", g_live.call_state, sizeof(g_live.call_state));
    json_get_str(js, "call_origin", g_live.call_origin, sizeof(g_live.call_origin));
    json_get_str(js, "call_number", g_live.call_number, sizeof(g_live.call_number));

    if (fill_forms) {
        set_edit_fmt(ID_BATT_PCT,  "%d", g_live.batt_pct);
        set_edit_fmt(ID_BATT_TEMP, "%.1f", g_live.batt_temp);
        set_edit_fmt(ID_BATT_MV,   "%d", g_live.batt_mv);
        set_chk(ID_BATT_CHG, g_live.batt_chg ? 1 : 0);

        if (json_get_arr(js, "accel", arr, 3) == 3) {
            set_edit_fmt(ID_ACCEL_X, "%.2f", arr[0]);
            set_edit_fmt(ID_ACCEL_Y, "%.2f", arr[1]);
            set_edit_fmt(ID_ACCEL_Z, "%.2f", arr[2]);
        }
        if (json_get_arr(js, "gyro", arr, 3) == 3) {
            set_edit_fmt(ID_GYRO_X, "%.2f", arr[0]);
            set_edit_fmt(ID_GYRO_Y, "%.2f", arr[1]);
            set_edit_fmt(ID_GYRO_Z, "%.2f", arr[2]);
        }
        if (json_get_arr(js, "mag", arr, 3) == 3) {
            set_edit_fmt(ID_MAG_X, "%.1f", arr[0]);
            set_edit_fmt(ID_MAG_Y, "%.1f", arr[1]);
            set_edit_fmt(ID_MAG_Z, "%.1f", arr[2]);
        }
        if (json_get_arr(js, "orient", arr, 3) == 3) {
            set_edit_fmt(ID_ORI_AZ, "%.1f", arr[0]);
            set_edit_fmt(ID_ORI_PI, "%.1f", arr[1]);
            set_edit_fmt(ID_ORI_RO, "%.1f", arr[2]);
        }
        set_edit_fmt(ID_HR,       "%d", g_live.hr);
        set_edit_fmt(ID_STEPS,    "%d", g_live.steps);
        set_edit_fmt(ID_PRESSURE, "%.2f", g_live.pressure);
        int iv = 0; double dv = 0;
        if (json_get_int(js, "ppg_raw", &iv)) set_edit_fmt(ID_PPG_RAW, "%d", iv);
        if (json_get_int(js, "ppg_touch", &iv)) set_chk(ID_PPG_TOUCH, iv);
        if (json_get_int(js, "on_wrist",  &iv)) set_chk(ID_ON_WRIST, iv);
        if (json_get_int(js, "light",     &iv)) set_edit_fmt(ID_LIGHT, "%d", iv);
        if (json_get_dbl(js, "prox",      &dv)) set_edit_fmt(ID_PROX,  "%.1f", dv);
        if (json_get_dbl(js, "temp",      &dv)) set_edit_fmt(ID_TEMP,  "%.1f", dv);
        if (json_get_dbl(js, "humidity",  &dv)) set_edit_fmt(ID_HUMID, "%.1f", dv);
        if (json_get_arr(js, "gps", arr, 5) >= 5) {
            set_edit_fmt(ID_GPS_LAT, "%.5f", arr[0]);
            set_edit_fmt(ID_GPS_LON, "%.5f", arr[1]);
            set_edit_fmt(ID_GPS_ALT, "%.1f", arr[2]);
            set_edit_fmt(ID_GPS_SPD, "%.1f", arr[3]);
            set_chk(ID_GPS_FIX, (int)arr[4]);
        }

        if (json_get_int(js, "radio_power", &iv)) set_chk(ID_RAD_PWR, iv);
        if (json_get_int(js, "data", &iv))        set_chk(ID_RAD_DATA, iv);
        set_combo_str(ID_RAD_SIM, g_live.sim);
        set_combo_str(ID_RAD_REG, g_live.reg);
        set_combo_str(ID_RAD_NET, g_live.net_type);
        char bstr[8]; snprintf(bstr, sizeof(bstr), "%d", g_live.bars);
        set_combo_str(ID_RAD_BARS, bstr);
        if (json_get_int(js, "rssi", &iv)) set_edit_fmt(ID_RAD_RSSI, "%d", iv);
        if (json_get_int(js, "rsrp", &iv)) set_edit_fmt(ID_RAD_RSRP, "%d", iv);

        char tmp[64];
        set_edit_str(ID_RAD_CARRIER, g_live.carrier);
        if (json_get_str(js, "mcc", tmp, sizeof(tmp))) set_edit_str(ID_RAD_MCC, tmp);
        if (json_get_str(js, "mnc", tmp, sizeof(tmp))) set_edit_str(ID_RAD_MNC, tmp);
        if (json_get_str(js, "imei", tmp, sizeof(tmp))) set_edit_str(ID_RAD_IMEI, tmp);
        if (json_get_str(js, "imsi", tmp, sizeof(tmp))) set_edit_str(ID_RAD_IMSI, tmp);
        if (json_get_str(js, "iccid", tmp, sizeof(tmp))) set_edit_str(ID_RAD_ICCID, tmp);
        if (json_get_str(js, "own_number", tmp, sizeof(tmp))) set_edit_str(ID_RAD_OWN_NUM, tmp);
    }

    if (g_hwnd) InvalidateRect(g_hwnd, NULL, FALSE);
    return 0;
}

static void qmp_try_connect(void)
{
    if (g_connected) return;
    if (g_sock != INVALID_SOCKET) qmp_close();

    struct addrinfo hints, *res = NULL;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;

    char port_str[16];
    snprintf(port_str, sizeof(port_str), "%d", g_port);
    if (getaddrinfo(g_host, port_str, &hints, &res) != 0 || !res) return;

    SOCKET s = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (s == INVALID_SOCKET) { freeaddrinfo(res); return; }

    u_long nb = 1;
    ioctlsocket(s, FIONBIO, &nb);
    int rc = connect(s, res->ai_addr, (int)res->ai_addrlen);
    freeaddrinfo(res);

    if (rc == SOCKET_ERROR) {
        int err = WSAGetLastError();
        if (err != WSAEWOULDBLOCK && err != WSAEINPROGRESS) { closesocket(s); return; }
        fd_set wfds, efds;
        FD_ZERO(&wfds); FD_ZERO(&efds);
        FD_SET(s, &wfds); FD_SET(s, &efds);
        struct timeval tv = { 0, 150000 };
        if (select(0, NULL, &wfds, &efds, &tv) <= 0 || FD_ISSET(s, &efds)) {
            closesocket(s); return;
        }
        int so_err = 0, slen = sizeof(so_err);
        getsockopt(s, SOL_SOCKET, SO_ERROR, (char *)&so_err, &slen);
        if (so_err != 0) { closesocket(s); return; }
    }

    fd_set rfds;
    FD_ZERO(&rfds); FD_SET(s, &rfds);
    struct timeval tv = { 0, 250000 };
    if (select(0, &rfds, NULL, NULL, &tv) > 0) {
        char tmp[1024];
        if (recv(s, tmp, sizeof(tmp), 0) <= 0) { closesocket(s); return; }
    }

    g_sock = s;
    g_connected = 1;
    char resp[256];
    if (qmp_rpc("{\"execute\":\"qmp_capabilities\"}\n", resp, sizeof(resp)) != 0) {
        qmp_close();
        return;
    }
    if (!g_synced_once) {
        g_synced_once = 1;
        qmp_poll_state(1);
    }
    if (g_hwnd) InvalidateRect(g_hwnd, NULL, FALSE);
}

static void qmp_send_key(const char *qcode, int down)
{
    if (!g_connected) { qmp_try_connect(); if (!g_connected) return; }
    char cmd[256];
    snprintf(cmd, sizeof(cmd),
             "{\"execute\":\"input-send-event\",\"arguments\":{\"events\":["
             "{\"type\":\"key\",\"data\":{\"down\":%s,\"key\":{\"type\":\"qcode\",\"data\":\"%s\"}}}"
             "]}}\n",
             down ? "true" : "false", qcode);
    qmp_send_all(cmd);
    qmp_drain();
}

/* ------------------------------------------------------------------ */
/* Apply Handlers & Presets                                           */
/* ------------------------------------------------------------------ */

static void apply_sensors_and_battery(void)
{
    char bp[16], bt[16], bm[16];
    char ax[16], ay[16], az[16], gx[16], gy[16], gz[16];
    char mx[16], my[16], mz[16], oa[16], op[16], orl[16];
    char raw[16], hr[16], st[16], pr[16], lt[16], px[16], tp[16], hu[16];
    char glat[24], glon[24], galt[16], gspd[16];

    get_edit_str(ID_BATT_PCT, bp, sizeof(bp));
    get_edit_str(ID_BATT_TEMP, bt, sizeof(bt));
    get_edit_str(ID_BATT_MV, bm, sizeof(bm));
    get_edit_str(ID_ACCEL_X, ax, sizeof(ax)); get_edit_str(ID_ACCEL_Y, ay, sizeof(ay)); get_edit_str(ID_ACCEL_Z, az, sizeof(az));
    get_edit_str(ID_GYRO_X, gx, sizeof(gx));  get_edit_str(ID_GYRO_Y, gy, sizeof(gy));  get_edit_str(ID_GYRO_Z, gz, sizeof(gz));
    get_edit_str(ID_MAG_X, mx, sizeof(mx));   get_edit_str(ID_MAG_Y, my, sizeof(my));   get_edit_str(ID_MAG_Z, mz, sizeof(mz));
    get_edit_str(ID_ORI_AZ, oa, sizeof(oa));  get_edit_str(ID_ORI_PI, op, sizeof(op));  get_edit_str(ID_ORI_RO, orl, sizeof(orl));
    get_edit_str(ID_PPG_RAW, raw, sizeof(raw));
    get_edit_str(ID_HR, hr, sizeof(hr));      get_edit_str(ID_STEPS, st, sizeof(st));
    get_edit_str(ID_PRESSURE, pr, sizeof(pr)); get_edit_str(ID_LIGHT, lt, sizeof(lt));  get_edit_str(ID_PROX, px, sizeof(px));
    get_edit_str(ID_TEMP, tp, sizeof(tp));    get_edit_str(ID_HUMID, hu, sizeof(hu));
    get_edit_str(ID_GPS_LAT, glat, sizeof(glat)); get_edit_str(ID_GPS_LON, glon, sizeof(glon));
    get_edit_str(ID_GPS_ALT, galt, sizeof(galt)); get_edit_str(ID_GPS_SPD, gspd, sizeof(gspd));

    char cmd[1024];
    snprintf(cmd, sizeof(cmd),
        "battery=%s,%d,%s,%s;accel=%s,%s,%s;gyro=%s,%s,%s;mag=%s,%s,%s;orient=%s,%s,%s;"
        "heart_rate=%s;steps=%s;ppg_raw=%s;ppg_touch=%d;on_wrist=%d;pressure=%s;light=%s;prox=%s;"
        "temp=%s;humidity=%s;gps=%s,%s,%s,%s,%d",
        bp, get_chk(ID_BATT_CHG), bt, bm,
        ax, ay, az, gx, gy, gz, mx, my, mz, oa, op, orl,
        hr, st, raw, get_chk(ID_PPG_TOUCH), get_chk(ID_ON_WRIST), pr, lt, px,
        tp, hu, glat, glon, galt, gspd, get_chk(ID_GPS_FIX));

    if (qmp_vhw_cmd(cmd) == 0) {
        qmp_poll_state(0);
        show_toast("Applied Sensors & Battery!");
    } else {
        show_toast("Apply failed (QEMU offline?)");
    }
}

static void apply_preset(int which)
{
    if (which == ID_PRESET_REST) {
        set_edit_str(ID_BATT_PCT, "85"); set_chk(ID_BATT_CHG, 0); set_edit_str(ID_BATT_TEMP, "28.5"); set_edit_str(ID_BATT_MV, "4050");
        set_edit_str(ID_ACCEL_X, "0.00"); set_edit_str(ID_ACCEL_Y, "0.00"); set_edit_str(ID_ACCEL_Z, "9.81");
        set_edit_str(ID_GYRO_X, "0.00"); set_edit_str(ID_GYRO_Y, "0.00"); set_edit_str(ID_GYRO_Z, "0.00");
        set_edit_str(ID_HR, "68"); set_chk(ID_PPG_TOUCH, 1); set_chk(ID_ON_WRIST, 1);
        set_edit_str(ID_GPS_SPD, "0.0");
    } else if (which == ID_PRESET_WALK) {
        set_edit_str(ID_ACCEL_X, "1.20"); set_edit_str(ID_ACCEL_Y, "-0.80"); set_edit_str(ID_ACCEL_Z, "10.40");
        set_edit_str(ID_GYRO_X, "0.35"); set_edit_str(ID_GYRO_Y, "-0.20"); set_edit_str(ID_GYRO_Z, "0.15");
        set_edit_str(ID_HR, "98"); set_edit_str(ID_STEPS, "4250"); set_chk(ID_PPG_TOUCH, 1); set_chk(ID_ON_WRIST, 1);
        set_edit_str(ID_GPS_SPD, "1.4");
    } else if (which == ID_PRESET_RUN) {
        set_edit_str(ID_ACCEL_X, "3.40"); set_edit_str(ID_ACCEL_Y, "-2.60"); set_edit_str(ID_ACCEL_Z, "13.20");
        set_edit_str(ID_GYRO_X, "1.40"); set_edit_str(ID_GYRO_Y, "-1.10"); set_edit_str(ID_GYRO_Z, "0.80");
        set_edit_str(ID_HR, "156"); set_edit_str(ID_STEPS, "9820"); set_chk(ID_PPG_TOUCH, 1); set_chk(ID_ON_WRIST, 1);
        set_edit_str(ID_GPS_SPD, "3.6");
    } else if (which == ID_PRESET_CHARGE) {
        set_edit_str(ID_BATT_PCT, "42"); set_chk(ID_BATT_CHG, 1); set_edit_str(ID_BATT_TEMP, "33.5"); set_edit_str(ID_BATT_MV, "4180");
        set_chk(ID_PPG_TOUCH, 0); set_chk(ID_ON_WRIST, 0); set_edit_str(ID_HR, "0");
    }
    apply_sensors_and_battery();
}

static void apply_radio_settings(void)
{
    char sim[16], reg[16], net[16], bars[8], rssi[16], rsrp[16];
    char carrier[64], mcc[16], mnc[16], imei[32], imsi[32], iccid[32], own[32];

    get_combo_str(ID_RAD_SIM, sim, sizeof(sim));
    get_combo_str(ID_RAD_REG, reg, sizeof(reg));
    get_combo_str(ID_RAD_NET, net, sizeof(net));
    get_combo_str(ID_RAD_BARS, bars, sizeof(bars));
    get_edit_str(ID_RAD_RSSI, rssi, sizeof(rssi));
    get_edit_str(ID_RAD_RSRP, rsrp, sizeof(rsrp));
    get_edit_str(ID_RAD_CARRIER, carrier, sizeof(carrier));
    get_edit_str(ID_RAD_MCC, mcc, sizeof(mcc));
    get_edit_str(ID_RAD_MNC, mnc, sizeof(mnc));
    get_edit_str(ID_RAD_IMEI, imei, sizeof(imei));
    get_edit_str(ID_RAD_IMSI, imsi, sizeof(imsi));
    get_edit_str(ID_RAD_ICCID, iccid, sizeof(iccid));
    get_edit_str(ID_RAD_OWN_NUM, own, sizeof(own));

    char cmd[1024];
    size_t pos = 0;
    pos += (size_t)snprintf(cmd, sizeof(cmd),
        "radio_power=%d;data=%d;sim=%s;reg=%s;net_type=%s;bars=%s;rssi=%s;rsrp=%s;carrier=",
        get_chk(ID_RAD_PWR), get_chk(ID_RAD_DATA), sim, reg, net, bars, rssi, rsrp);
    append_field(cmd, sizeof(cmd), &pos, carrier);
    pos += (size_t)snprintf(cmd + pos, sizeof(cmd) - pos, ";mcc=%s;mnc=%s;imei=%s;imsi=%s;iccid=%s;own_number=%s",
                            mcc, mnc, imei, imsi, iccid, own);

    if (qmp_vhw_cmd(cmd) == 0) {
        qmp_poll_state(0);
        show_toast("Applied Radio & SIM settings!");
    } else {
        show_toast("Apply failed (QEMU offline?)");
    }
}

/* ------------------------------------------------------------------ */
/* UI Creation & Tab Switching                                        */
/* ------------------------------------------------------------------ */

static HWND mk_label(int tab, const char *txt, int x, int y, int w, int h)
{
    HWND c = CreateWindowA("STATIC", txt, WS_CHILD | SS_LEFT | SS_CENTERIMAGE | SS_NOPREFIX,
                           x, y, w, h, g_hwnd, NULL, NULL, NULL);
    SendMessageA(c, WM_SETFONT, (WPARAM)g_font_small, TRUE);
    register_ctrl(tab, c);
    return c;
}

static HWND mk_section(int tab, const char *txt, int x, int y, int w)
{
    HWND c = CreateWindowA("STATIC", txt, WS_CHILD | SS_LEFT | SS_NOPREFIX,
                           x, y, w, 18, g_hwnd, NULL, NULL, NULL);
    SendMessageA(c, WM_SETFONT, (WPARAM)g_font_bold, TRUE);
    register_ctrl(tab, c);
    return c;
}

static HWND mk_edit(int tab, int id, const char *def, int x, int y, int w, int h)
{
    HWND c = CreateWindowExA(0, "EDIT", def,
                             WS_CHILD | WS_BORDER | WS_TABSTOP | ES_AUTOHSCROLL,
                             x, y, w, h, g_hwnd, (HMENU)(INT_PTR)id, NULL, NULL);
    SendMessageA(c, WM_SETFONT, (WPARAM)g_font_small, TRUE);
    register_ctrl(tab, c);
    return c;
}

static HWND mk_chk(int tab, int id, const char *txt, int checked, int x, int y, int w, int h)
{
    HWND c = CreateWindowA("BUTTON", txt, WS_CHILD | WS_TABSTOP | BS_AUTOCHECKBOX,
                           x, y, w, h, g_hwnd, (HMENU)(INT_PTR)id, NULL, NULL);
    SendMessageA(c, WM_SETFONT, (WPARAM)g_font_small, TRUE);
    SendMessageA(c, BM_SETCHECK, checked ? BST_CHECKED : BST_UNCHECKED, 0);
    register_ctrl(tab, c);
    return c;
}

static HWND mk_combo(int tab, int id, const char **items, int n, int sel, int x, int y, int w)
{
    HWND c = CreateWindowA("COMBOBOX", "",
                           WS_CHILD | WS_TABSTOP | CBS_DROPDOWNLIST | WS_VSCROLL,
                           x, y, w, 130, g_hwnd, (HMENU)(INT_PTR)id, NULL, NULL);
    SendMessageA(c, WM_SETFONT, (WPARAM)g_font_small, TRUE);
    for (int i = 0; i < n; i++) {
        SendMessageA(c, CB_ADDSTRING, 0, (LPARAM)items[i]);
    }
    SendMessageA(c, CB_SETCURSEL, (WPARAM)sel, 0);
    register_ctrl(tab, c);
    return c;
}

static HWND mk_btn(int tab, int id, const char *txt, int x, int y, int w, int h)
{
    HWND c = CreateWindowA("BUTTON", txt, WS_CHILD | WS_TABSTOP | BS_OWNERDRAW,
                           x, y, w, h, g_hwnd, (HMENU)(INT_PTR)id, NULL, NULL);
    SendMessageA(c, WM_SETFONT, (WPARAM)g_font_bold, TRUE);
    register_ctrl(tab, c);
    return c;
}

/* The companion is a local secondary window, independent of the QMP reader. */
static void open_manager(int page)
{
    WCHAR dir[MAX_PATH], interpreter[MAX_PATH], cmd[3*MAX_PATH];
    HWND existing = FindWindowW(NULL, L"W120L | Offline Watch Manager");
    if (existing) {
        ShowWindow(existing, SW_RESTORE);
        SetForegroundWindow(existing);
        return;
    }
    if (!GetModuleFileNameW(NULL, dir, MAX_PATH) || !wcsrchr(dir, L'\\')) return;
    *wcsrchr(dir,L'\\') = 0;
    if (swprintf(interpreter, MAX_PATH, L"%ls\\runtime\\pythonw.exe", dir) < 0 ||
        GetFileAttributesW(interpreter) == INVALID_FILE_ATTRIBUTES) {
        show_toast("Missing runtime folder. Extract the complete release.");
        return;
    }
    swprintf(cmd,3*MAX_PATH,L"\"%ls\" -B \"%ls\\companion\\manager.pyw\" %d",interpreter,dir,page);
    STARTUPINFOW si = {0};
    PROCESS_INFORMATION pi = {0};
    si.cb=sizeof(si);
    if (!CreateProcessW(interpreter,cmd,NULL,NULL,FALSE,CREATE_NO_WINDOW,NULL,dir,&si,&pi)) {
        show_toast("Unable to start Watch Manager");
        return;
    }
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
}

static void switch_tab(int tab)
{
    if (tab < 0 || tab >= NUM_TABS) return;
    g_cur_tab = tab;
    for (int t = 0; t < NUM_TABS; t++) {
        int show = (t == tab) ? SW_SHOW : SW_HIDE;
        for (int i = 0; i < g_tab_nctrls[t]; i++) {
            ShowWindow(g_tab_ctrls[t][i], show);
        }
    }
    InvalidateRect(g_hwnd, NULL, FALSE);
}

static void build_child_controls(void)
{
    int x = 18;
    int y = 96;

    /* ===================== TAB 1: SENSORS & BATTERY ===================== */
    mk_section(1, "QUICK PRESETS", x, y, 200);
    y += 20;
    mk_btn(1, ID_PRESET_REST,   "Resting",  x,       y, 96, 26);
    mk_btn(1, ID_PRESET_WALK,   "Walking",  x + 102, y, 96, 26);
    mk_btn(1, ID_PRESET_RUN,    "Running",  x + 204, y, 96, 26);
    mk_btn(1, ID_PRESET_CHARGE, "Charging", x + 306, y, 98, 26);

    y += 36;
    mk_section(1, "BATTERY & CHARGER (BQ27421 + PM8226)", x, y, 360);
    y += 20;
    mk_label(1, "Level %", x, y, 48, 22);       mk_edit(1, ID_BATT_PCT,  "85",   x + 50,  y, 44, 22);
    mk_label(1, "Temp C",  x + 102, y, 44, 22); mk_edit(1, ID_BATT_TEMP, "28.5", x + 148, y, 48, 22);
    mk_label(1, "mV",      x + 204, y, 22, 22); mk_edit(1, ID_BATT_MV,   "4050", x + 228, y, 54, 22);
    mk_chk(1, ID_BATT_CHG, "Charging", 0, x + 292, y, 100, 22);

    y += 32;
    mk_section(1, "MOTION SENSORS (ADSP QMI SNS_SMGR)", x, y, 360);
    y += 20;
    mk_label(1, "Accel (m/s2)",  x, y, 108, 22);
    mk_edit(1, ID_ACCEL_X, "0.00", x + 114, y, 90, 22);
    mk_edit(1, ID_ACCEL_Y, "0.00", x + 210, y, 90, 22);
    mk_edit(1, ID_ACCEL_Z, "9.81", x + 306, y, 98, 22);

    y += 27;
    mk_label(1, "Gyro (rad/s)",  x, y, 108, 22);
    mk_edit(1, ID_GYRO_X, "0.00", x + 114, y, 90, 22);
    mk_edit(1, ID_GYRO_Y, "0.00", x + 210, y, 90, 22);
    mk_edit(1, ID_GYRO_Z, "0.00", x + 306, y, 98, 22);

    y += 27;
    mk_label(1, "Mag (uT)",      x, y, 108, 22);
    mk_edit(1, ID_MAG_X, "0.0",  x + 114, y, 90, 22);
    mk_edit(1, ID_MAG_Y, "45.0", x + 210, y, 90, 22);
    mk_edit(1, ID_MAG_Z, "0.0",  x + 306, y, 98, 22);

    y += 27;
    mk_label(1, "Orient (deg)",  x, y, 108, 22);
    mk_edit(1, ID_ORI_AZ, "0.0", x + 114, y, 90, 22);
    mk_edit(1, ID_ORI_PI, "0.0", x + 210, y, 90, 22);
    mk_edit(1, ID_ORI_RO, "0.0", x + 306, y, 98, 22);

    y += 32;
    mk_section(1, "HEALTH & ENVIRONMENT", x, y, 360);
    y += 20;
    mk_label(1, "Heart Rate", x, y, 68, 22);     mk_edit(1, ID_HR, "72", x + 72, y, 52, 22);
    mk_label(1, "Steps",      x + 132, y, 38, 22); mk_edit(1, ID_STEPS, "2540", x + 174, y, 64, 22);
    mk_chk(1, ID_PPG_TOUCH, "PPG", 1, x + 248, y, 64, 22);
    mk_chk(1, ID_ON_WRIST,  "Wrist", 1, x + 318, y, 86, 22);

    y += 27;
    mk_label(1, "Press hPa", x, y, 68, 22);       mk_edit(1, ID_PRESSURE, "1013.25", x + 72, y, 74, 22);
    mk_label(1, "Light lux", x + 154, y, 56, 22); mk_edit(1, ID_LIGHT, "300", x + 212, y, 56, 22);
    mk_label(1, "Prox cm",   x + 276, y, 52, 22); mk_edit(1, ID_PROX, "5.0", x + 332, y, 72, 22);

    y += 27;
    mk_label(1, "Amb Temp C", x, y, 72, 22);      mk_edit(1, ID_TEMP, "24.5", x + 76, y, 70, 22);
    mk_label(1, "Humidity %", x + 164, y, 72, 22); mk_edit(1, ID_HUMID, "45.0", x + 240, y, 70, 22);

    mk_label(1, "Raw", x + 316, y, 30, 22);
    mk_edit(1, ID_PPG_RAW, "24500", x + 348, y, 56, 22);
    y += 32;
    mk_section(1, "GPS LOCATION (QMI LOC)", x, y, 360);
    y += 20;
    mk_label(1, "Lat", x, y, 26, 22);             mk_edit(1, ID_GPS_LAT, "37.56650",  x + 28, y, 96, 22);
    mk_label(1, "Lon", x + 132, y, 26, 22);       mk_edit(1, ID_GPS_LON, "126.97800", x + 160, y, 102, 22);
    mk_chk(1, ID_GPS_FIX, "GPS Fix", 1, x + 274, y, 100, 22);

    y += 27;
    mk_label(1, "Alt (m)", x, y, 48, 22);         mk_edit(1, ID_GPS_ALT, "50.0", x + 52, y, 72, 22);
    mk_label(1, "Speed (m/s)", x + 136, y, 74, 22); mk_edit(1, ID_GPS_SPD, "0.0", x + 214, y, 70, 22);

    mk_btn(1, ID_WAKE, "Wake gesture", x + 292, y, 112, 23);
    y += 36;
    mk_btn(1, ID_SENS_SYNC,  "Sync from Watch",         x,       y, 134, 34);
    mk_btn(1, ID_SENS_APPLY, "Apply Sensors & Battery", x + 144, y, 260, 34);

    /* ===================== TAB 2: RADIO & CALLS ===================== */
    y = 96;
    mk_section(2, "CELLULAR MODEM & SIM (QMI NAS / UIM / DMS)", x, y, 390);
    y += 20;
    mk_chk(2, ID_RAD_PWR,  "Radio Power ON", 1, x, y, 140, 22);
    mk_chk(2, ID_RAD_DATA, "Mobile Data ON", 1, x + 156, y, 140, 22);

    y += 26;
    static const char *sim_opts[]  = { "ready", "absent", "pin", "puk" };
    static const char *reg_opts[]  = { "home", "roaming", "searching", "noservice", "denied" };
    static const char *net_opts[]  = { "lte", "umts", "gsm", "none" };
    static const char *bar_opts[]  = { "0", "1", "2", "3", "4", "5" };

    mk_label(2, "SIM", x, y, 30, 22);         mk_combo(2, ID_RAD_SIM, sim_opts, 4, 0, x + 34, y, 86);
    mk_label(2, "Reg", x + 128, y, 28, 22);   mk_combo(2, ID_RAD_REG, reg_opts, 5, 0, x + 158, y, 102);
    mk_label(2, "Net", x + 268, y, 28, 22);   mk_combo(2, ID_RAD_NET, net_opts, 4, 0, x + 298, y, 106);

    y += 28;
    mk_label(2, "Bars", x, y, 34, 22);        mk_combo(2, ID_RAD_BARS, bar_opts, 6, 4, x + 38, y, 56);
    mk_label(2, "RSSI dBm", x + 104, y, 58, 22); mk_edit(2, ID_RAD_RSSI, "-75", x + 164, y, 52, 22);
    mk_label(2, "RSRP dBm", x + 228, y, 60, 22); mk_edit(2, ID_RAD_RSRP, "-112", x + 290, y, 56, 22);

    y += 28;
    mk_label(2, "Carrier", x, y, 48, 22);     mk_edit(2, ID_RAD_CARRIER, "LG U+", x + 52, y, 148, 22);
    mk_label(2, "MCC", x + 208, y, 32, 22);   mk_edit(2, ID_RAD_MCC, "450", x + 242, y, 52, 22);
    mk_label(2, "MNC", x + 302, y, 32, 22);   mk_edit(2, ID_RAD_MNC, "06",  x + 336, y, 68, 22);

    y += 27;
    mk_label(2, "IMEI", x, y, 48, 22);        mk_edit(2, ID_RAD_IMEI, "358240051111110", x + 52, y, 152, 22);
    mk_label(2, "IMSI", x + 210, y, 34, 22);  mk_edit(2, ID_RAD_IMSI, "450061234567890", x + 246, y, 158, 22);

    y += 27;
    mk_label(2, "ICCID", x, y, 48, 22);       mk_edit(2, ID_RAD_ICCID, "89820612345678901234", x + 52, y, 174, 22);
    mk_label(2, "Phone", x + 232, y, 42, 22); mk_edit(2, ID_RAD_OWN_NUM, "010-1234-5678", x + 276, y, 128, 22);

    y += 30;
    mk_btn(2, ID_RAD_APPLY, "Apply Radio & SIM Settings", x, y, 404, 30);

    y += 42;
    mk_section(2, "FAKE CALL CONTROL (QMI VOICE)", x, y, 360);
    y += 42; /* leave 22px for painted live call status bar right below section title */
    mk_label(2, "Number", x, y, 50, 22);      mk_edit(2, ID_CALL_NUM,  "010-9876-5432", x + 54, y, 146, 22);
    mk_label(2, "Name",   x + 208, y, 40, 22); mk_edit(2, ID_CALL_NAME, "Alice",         x + 250, y, 154, 22);

    y += 29;
    mk_btn(2, ID_CALL_INCOMING, "Incoming Call", x,       y, 108, 30);
    mk_btn(2, ID_CALL_ANSWER,   "Answer Remote", x + 114, y, 104, 30);
    mk_btn(2, ID_CALL_HOLD,     "Hold/Resume",   x + 224, y, 90,  30);
    mk_btn(2, ID_CALL_HANGUP,   "Hang Up",       x + 320, y, 84,  30);

    y += 42;
    mk_section(2, "FAKE INCOMING SMS (QMI WMS)", x, y, 360);
    y += 20;
    mk_label(2, "From", x, y, 42, 22);        mk_edit(2, ID_SMS_SENDER, "010-9876-5432", x + 46, y, 136, 22);
    mk_btn(2, ID_SMS_SEND, "Send Fake SMS", x + 266, y, 138, 24);
    y += 27;
    mk_label(2, "Text", x, y, 42, 22);        mk_edit(2, ID_SMS_TEXT, "Hello from LG W120L emulator!", x + 46, y, 358, 22);

    mk_section(3, "OFFLINE WATCH MANAGER", 18, 108, 395);
    mk_label(3,"Open Find my phone on the watch to start pairing.",18,138,400,22);
    mk_btn(3,ID_MANAGER,"Bluetooth pairing and transfers",18,177,398,38);
    mk_section(3,"OFFLINE TRANSFERS",18,250,395);
    mk_label(3,"Contacts   /   CSV with name, phone and optional email",18,280,400,22);
    mk_label(3,"Calendar   /   ICS or VCS replaces watch events",18,310,400,22);
    mk_label(3,"Apps   /   webOS IPK or developer ZIP",18,340,400,22);
    mk_label(3,"Media   /   local audio, photos and video",18,370,400,22);
    mk_label(3,"Only run-save.bat keeps changes after closing.",18,448,400,22);

    switch_tab(0);
}

/* ------------------------------------------------------------------ */
/* Side Buttons Logic                                                 */
/* ------------------------------------------------------------------ */

static void press_button(int idx)
{
    if (idx < 0 || idx >= NUM_BTNS) return;
    SideBtn *b = &g_btns[idx];
    b->pressed = 1;
    b->pending_release = 0;
    b->down_tick = GetTickCount();
    b->sent_down = 1;
    qmp_send_key(b->qcode, 1);
    InvalidateRect(g_hwnd, NULL, FALSE);
}

static void release_button(int idx)
{
    if (idx < 0 || idx >= NUM_BTNS) return;
    SideBtn *b = &g_btns[idx];
    b->pressed = 0;
    if (b->sent_down) {
        DWORD elapsed = GetTickCount() - b->down_tick;
        if (elapsed < 100) {
            b->pending_release = 1;
            SetTimer(g_hwnd, TIMER_MIN_HOLD, 105 - elapsed, NULL);
        } else {
            b->sent_down = 0;
            qmp_send_key(b->qcode, 0);
        }
    }
    InvalidateRect(g_hwnd, NULL, FALSE);
}

static void layout_controls(int w, int h)
{
    (void)h;
    int pad = 18;

    /* Always-on-top checkbox in top-right header */
    g_rc_topmost.left   = w - 124;
    g_rc_topmost.top    = 14;
    g_rc_topmost.right  = w - pad;
    g_rc_topmost.bottom = 34;

    /* Top tabs */
    int tab_w = (w - pad * 2 - 12) / NUM_TABS;
    for (int i = 0; i < NUM_TABS; i++) {
        g_rc_tabs[i].left   = pad + i * (tab_w + 6);
        g_rc_tabs[i].right  = g_rc_tabs[i].left + tab_w;
        g_rc_tabs[i].top    = 56;
        g_rc_tabs[i].bottom = 84;
    }

    /* Tab 0 side buttons */
    int top = 104, gap = 14, btn_h = 72;
    for (int i = 0; i < NUM_BTNS; i++) {
        g_btns[i].rc.left   = pad;
        g_btns[i].rc.right  = w - pad;
        g_btns[i].rc.top    = top + i * (btn_h + gap);
        g_btns[i].rc.bottom = g_btns[i].rc.top + btn_h;
    }
}

/* ------------------------------------------------------------------ */
/* Painting                                                           */
/* ------------------------------------------------------------------ */

static void fill_round_rect(HDC hdc, RECT r, int rad, COLORREF fill, COLORREF border)
{
    HBRUSH br = CreateSolidBrush(fill);
    HPEN pen = CreatePen(PS_SOLID, 1, border);
    HGDIOBJ ob = SelectObject(hdc, br);
    HGDIOBJ op = SelectObject(hdc, pen);
    RoundRect(hdc, r.left, r.top, r.right, r.bottom, rad, rad);
    SelectObject(hdc, ob);
    SelectObject(hdc, op);
    DeleteObject(br);
    DeleteObject(pen);
}

static void draw_owner_button(DRAWITEMSTRUCT *dis)
{
    HDC hdc = dis->hDC;
    RECT r = dis->rcItem;
    int id = (int)dis->CtlID;
    int pressed = (dis->itemState & ODS_SELECTED) ? 1 : 0;

    COLORREF fill = RGB(44, 51, 62), border = RGB(74, 84, 98), fg = RGB(236, 240, 244);
    if (id == ID_SENS_APPLY || id == ID_RAD_APPLY || id == ID_SMS_SEND) {
        fill   = pressed ? RGB(20, 114, 124) : RGB(28, 146, 158);
        border = RGB(68, 206, 218);
        fg     = RGB(248, 252, 255);
    } else if (id == ID_CALL_INCOMING) {
        fill   = pressed ? RGB(26, 128, 86) : RGB(36, 158, 108);
        border = RGB(74, 212, 154);
        fg     = RGB(248, 255, 250);
    } else if (id == ID_CALL_ANSWER) {
        fill   = pressed ? RGB(22, 108, 124) : RGB(32, 134, 152);
        border = RGB(74, 194, 214);
    } else if (id == ID_CALL_HANGUP) {
        fill   = pressed ? RGB(154, 42, 54) : RGB(194, 56, 70);
        border = RGB(236, 102, 116);
        fg     = RGB(255, 246, 246);
    } else if (pressed) {
        fill   = RGB(56, 66, 80);
        border = RGB(96, 112, 132);
    }

    HBRUSH bg = CreateSolidBrush(RGB(22, 25, 30));
    FillRect(hdc, &r, bg);
    DeleteObject(bg);
    fill_round_rect(hdc, r, 8, fill, border);

    char txt[64];
    GetWindowTextA(dis->hwndItem, txt, sizeof(txt));
    SetBkMode(hdc, TRANSPARENT);
    SetTextColor(hdc, fg);
    HGDIOBJ of = SelectObject(hdc, g_font_bold);
    DrawTextA(hdc, txt, -1, &r, DT_CENTER | DT_VCENTER | DT_SINGLELINE | DT_NOPREFIX);
    SelectObject(hdc, of);
}

static void paint_ui(HWND hwnd, HDC hdc)
{
    RECT cr;
    GetClientRect(hwnd, &cr);

    HDC mem = CreateCompatibleDC(hdc);
    HBITMAP bmp = CreateCompatibleBitmap(hdc, cr.right, cr.bottom);
    HGDIOBJ old_bmp = SelectObject(mem, bmp);

    HBRUSH bg = CreateSolidBrush(RGB(22, 25, 30));
    FillRect(mem, &cr, bg);
    DeleteObject(bg);
    SetBkMode(mem, TRANSPARENT);

    /* Header */
    HGDIOBJ old_f = SelectObject(mem, g_font_title);
    SetTextColor(mem, RGB(236, 240, 244));
    RECT r_hdr = { 18, 10, cr.right - 130, 30 };
    DrawTextA(mem, "LG W120L Hardware Control", -1, &r_hdr, DT_LEFT | DT_SINGLELINE);

    /* Connection dot + text */
    COLORREF dot_c = g_connected ? RGB(46, 204, 150) : RGB(235, 168, 52);
    HBRUSH dot_br = CreateSolidBrush(dot_c);
    HPEN dot_pen = CreatePen(PS_SOLID, 1, dot_c);
    HGDIOBJ ob = SelectObject(mem, dot_br);
    HGDIOBJ op = SelectObject(mem, dot_pen);
    Ellipse(mem, 18, 35, 27, 44);
    SelectObject(mem, ob); SelectObject(mem, op);
    DeleteObject(dot_br); DeleteObject(dot_pen);

    SelectObject(mem, g_font_small);
    SetTextColor(mem, g_connected ? RGB(150, 224, 195) : RGB(224, 185, 110));
    char st[192];
    if (g_connected) snprintf(st, sizeof(st), "Connected to QEMU (%s:%d)", g_host, g_port);
    else snprintf(st, sizeof(st), "Waiting for QEMU (%s:%d)...", g_host, g_port);
    RECT r_st = { 32, 32, cr.right - 18, 48 };
    DrawTextA(mem, st, -1, &r_st, DT_LEFT | DT_SINGLELINE);

    /* Always on top checkbox */
    RECT cb = { g_rc_topmost.left, g_rc_topmost.top + 3, g_rc_topmost.left + 14, g_rc_topmost.top + 17 };
    fill_round_rect(mem, cb, 4,
                    g_topmost ? RGB(36, 162, 174) : RGB(35, 40, 48),
                    g_hover_topmost ? RGB(100, 210, 220) : RGB(84, 96, 112));
    if (g_topmost) {
        HPEN ck = CreatePen(PS_SOLID, 2, RGB(245, 252, 255));
        HGDIOBJ ock = SelectObject(mem, ck);
        MoveToEx(mem, cb.left + 3, cb.top + 7, NULL);
        LineTo(mem, cb.left + 6, cb.top + 10);
        LineTo(mem, cb.left + 11, cb.top + 4);
        SelectObject(mem, ock); DeleteObject(ck);
    }
    SetTextColor(mem, RGB(188, 198, 212));
    RECT r_cb = { cb.right + 6, g_rc_topmost.top + 2, g_rc_topmost.right, g_rc_topmost.bottom };
    DrawTextA(mem, "Always on top", -1, &r_cb, DT_LEFT | DT_SINGLELINE);

    /* Navigation Tabs */
    for (int i = 0; i < NUM_TABS; i++) {
        COLORREF fill, border, fg;
        if (i == g_cur_tab) {
            fill = RGB(28, 134, 146); border = RGB(68, 206, 218); fg = RGB(248, 252, 255);
        } else if (i == g_hover_tab) {
            fill = RGB(44, 51, 62); border = RGB(84, 98, 118); fg = RGB(224, 232, 240);
        } else {
            fill = RGB(32, 37, 45); border = RGB(54, 62, 74); fg = RGB(164, 176, 192);
        }
        fill_round_rect(mem, g_rc_tabs[i], 8, fill, border);
        SelectObject(mem, g_font_bold);
        SetTextColor(mem, fg);
        DrawTextA(mem, g_tab_names[i], -1, &g_rc_tabs[i], DT_CENTER | DT_VCENTER | DT_SINGLELINE | DT_NOPREFIX);
    }

    /* Tab 0 content: 3 Side Buttons + Live Status Card */
    if (g_cur_tab == 0) {
        for (int i = 0; i < NUM_BTNS; i++) {
            SideBtn *b = &g_btns[i];
            COLORREF fill, border, accent;
            if (b->pressed) {
                fill = RGB(22, 124, 134); border = RGB(72, 220, 232); accent = RGB(72, 220, 232);
            } else if (b->hovered) {
                fill = RGB(46, 52, 62); border = RGB(96, 112, 132);
                accent = (i == 1) ? RGB(52, 200, 212) : RGB(130, 148, 170);
            } else {
                fill = RGB(35, 40, 48); border = RGB(62, 70, 82);
                accent = (i == 1) ? RGB(42, 172, 184) : RGB(96, 110, 128);
            }
            fill_round_rect(mem, b->rc, 12, fill, border);
            RECT pill = { b->rc.right - 12, b->rc.top + 16, b->rc.right - 6, b->rc.bottom - 16 };
            fill_round_rect(mem, pill, 4, accent, accent);

            SelectObject(mem, g_font_btn);
            SetTextColor(mem, RGB(242, 246, 250));
            RECT rt = { b->rc.left + 18, b->rc.top + 14, b->rc.right - 24, b->rc.top + 38 };
            DrawTextA(mem, b->title, -1, &rt, DT_LEFT | DT_SINGLELINE);

            SelectObject(mem, g_font_sub);
            SetTextColor(mem, b->pressed ? RGB(215, 248, 252) : RGB(158, 170, 186));
            RECT rs = { b->rc.left + 18, b->rc.top + 40, b->rc.right - 24, b->rc.bottom - 10 };
            DrawTextA(mem, b->subtitle, -1, &rs, DT_LEFT | DT_SINGLELINE);
        }

        /* Live Hardware Summary Card */
        RECT card = { 18, 372, cr.right - 18, 560 };
        fill_round_rect(mem, card, 12, RGB(30, 35, 43), RGB(54, 62, 74));

        SelectObject(mem, g_font_bold);
        SetTextColor(mem, RGB(78, 204, 216));
        RECT chdr = { 34, 386, cr.right - 34, 406 };
        DrawTextA(mem, "LIVE HARDWARE STATE", -1, &chdr, DT_LEFT | DT_SINGLELINE);

        SelectObject(mem, g_font_small);
        SetTextColor(mem, RGB(222, 228, 236));
        char line[192];
        snprintf(line, sizeof(line), "Battery:  %d%% (%s, %.1f C, %d mV)",
                 g_live.batt_pct, g_live.batt_chg ? "Charging" : "Discharging",
                 g_live.batt_temp, g_live.batt_mv);
        RECT l1 = { 34, 414, cr.right - 34, 436 };
        DrawTextA(mem, line, -1, &l1, DT_LEFT | DT_SINGLELINE);

        snprintf(line, sizeof(line), "Radio:    %s  |  %s  |  %d/5 bars  |  SIM: %s",
                 g_live.carrier, g_live.net_type, g_live.bars, g_live.sim);
        RECT l2 = { 34, 440, cr.right - 34, 462 };
        DrawTextA(mem, line, -1, &l2, DT_LEFT | DT_SINGLELINE);

        snprintf(line, sizeof(line), "Sensors:  HR %d bpm  |  %d steps  |  %.1f hPa",
                 g_live.hr, g_live.steps, g_live.pressure);
        RECT l3 = { 34, 466, cr.right - 34, 488 };
        DrawTextA(mem, line, -1, &l3, DT_LEFT | DT_SINGLELINE);

        /* Call status pill inside card */
        int in_call = (strcmp(g_live.call_state, "idle") != 0);
        RECT cpill = { 34, 502, cr.right - 34, 542 };
        fill_round_rect(mem, cpill, 8,
                        in_call ? RGB(34, 96, 82) : RGB(38, 44, 54),
                        in_call ? RGB(74, 214, 158) : RGB(62, 72, 86));
        SelectObject(mem, g_font_bold);
        SetTextColor(mem, in_call ? RGB(220, 255, 238) : RGB(154, 166, 182));
        if (in_call) {
            snprintf(line, sizeof(line), "CALL %s (%s): %s",
                     g_live.call_state, g_live.call_origin, g_live.call_number);
        } else {
            snprintf(line, sizeof(line), "Voice Call: Idle  (use Radio & Calls tab to simulate)");
        }
        DrawTextA(mem, line, -1, &cpill, DT_CENTER | DT_VCENTER | DT_SINGLELINE | DT_NOPREFIX);

        SelectObject(mem, g_font_small);
        SetTextColor(mem, RGB(118, 128, 142));
        RECT r_ft = { 18, 578, cr.right - 18, 598 };
        DrawTextA(mem, "Hold any side button for long-press", -1, &r_ft, DT_CENTER | DT_SINGLELINE);
    }

    /* Tab 2 live call status banner (sits in the 24px slot right under FAKE CALL CONTROL) */
    if (g_cur_tab == 2) {
        int in_call = (strcmp(g_live.call_state, "idle") != 0);
        RECT cpill = { 18, 344, cr.right - 18, 368 };
        fill_round_rect(mem, cpill, 6,
                        in_call ? RGB(32, 94, 80) : RGB(34, 40, 48),
                        in_call ? RGB(74, 214, 158) : RGB(58, 68, 82));
        SelectObject(mem, g_font_bold);
        SetTextColor(mem, in_call ? RGB(220, 255, 238) : RGB(164, 176, 192));
        char line[128];
        if (in_call) {
            snprintf(line, sizeof(line), "Live Call: %s (%s)  %s",
                     g_live.call_state, g_live.call_origin, g_live.call_number);
        } else {
            snprintf(line, sizeof(line), "Live Call: IDLE");
        }
        DrawTextA(mem, line, -1, &cpill, DT_CENTER | DT_VCENTER | DT_SINGLELINE | DT_NOPREFIX);
    }

    /* Footer toast */
    if (g_toast[0]) {
        RECT rt = { 18, cr.bottom - 34, cr.right - 18, cr.bottom - 10 };
        fill_round_rect(mem, rt, 6, RGB(28, 84, 92), RGB(68, 198, 210));
        SelectObject(mem, g_font_bold);
        SetTextColor(mem, RGB(236, 252, 255));
        DrawTextA(mem, g_toast, -1, &rt, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
    }

    SelectObject(mem, old_f);
    BitBlt(hdc, 0, 0, cr.right, cr.bottom, mem, 0, 0, SRCCOPY);
    SelectObject(mem, old_bmp);
    DeleteObject(bmp);
    DeleteDC(mem);
}

/* ------------------------------------------------------------------ */
/* Window Procedure                                                   */
/* ------------------------------------------------------------------ */

static LRESULT CALLBACK wnd_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp)
{
    switch (msg) {
    case WM_CREATE:
        g_hwnd = hwnd;
        g_font_title = CreateFontA(18, 0, 0, 0, FW_SEMIBOLD, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, "Segoe UI");
        g_font_btn   = CreateFontA(17, 0, 0, 0, FW_SEMIBOLD, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, "Segoe UI");
        g_font_sub   = CreateFontA(13, 0, 0, 0, FW_NORMAL,   0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, "Segoe UI");
        g_font_small = CreateFontA(13, 0, 0, 0, FW_NORMAL,   0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, "Segoe UI");
        g_font_bold  = CreateFontA(13, 0, 0, 0, FW_SEMIBOLD, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, "Segoe UI");
        g_br_bg      = CreateSolidBrush(RGB(22, 25, 30));
        g_br_card    = CreateSolidBrush(RGB(32, 37, 45));
        g_br_edit    = CreateSolidBrush(RGB(44, 50, 60));

        build_child_controls();
        SetTimer(hwnd, TIMER_RECONNECT, 1500, NULL);
        SetTimer(hwnd, TIMER_POLL,      1200, NULL);
        qmp_try_connect();
        return 0;

    case WM_SIZE:
        layout_controls(LOWORD(lp), HIWORD(lp));
        InvalidateRect(hwnd, NULL, FALSE);
        return 0;

    case WM_CTLCOLORSTATIC:
    case WM_CTLCOLORBTN: {
        HDC hdc = (HDC)wp;
        HWND ctrl = (HWND)lp;
        SetBkColor(hdc, RGB(22, 25, 30));
        /* Section headers are bold -> teal tint */
        if ((HFONT)SendMessageA(ctrl, WM_GETFONT, 0, 0) == g_font_bold) {
            SetTextColor(hdc, RGB(86, 206, 218));
        } else {
            SetTextColor(hdc, RGB(212, 220, 230));
        }
        return (LRESULT)g_br_bg;
    }

    case WM_CTLCOLOREDIT:
    case WM_CTLCOLORLISTBOX: {
        HDC hdc = (HDC)wp;
        SetBkColor(hdc, RGB(44, 50, 60));
        SetTextColor(hdc, RGB(242, 246, 250));
        return (LRESULT)g_br_edit;
    }

    case WM_DRAWITEM:
        draw_owner_button((DRAWITEMSTRUCT *)lp);
        return TRUE;

    case WM_COMMAND: {
        int id = LOWORD(wp);
        int code = HIWORD(wp);
        if (code == CBN_SELCHANGE && id == ID_RAD_BARS) {
            char bstr[8]; get_combo_str(ID_RAD_BARS, bstr, sizeof(bstr));
            int b = atoi(bstr);
            set_edit_fmt(ID_RAD_RSSI, "%d", -113 + b * 10);
            static const int rsrp[] = { -130, -124, -120, -116, -112, -88 };
            if (b >= 0 && b <= 5) set_edit_fmt(ID_RAD_RSRP, "%d", rsrp[b]);
            return 0;
        }
        if (code != BN_CLICKED) break;
        if (id >= ID_MANAGER && id < ID_MANAGER+8) {
            open_manager(id-ID_MANAGER);
            return 0;
        }
        switch (id) {
        case ID_PRESET_REST:
        case ID_PRESET_WALK:
        case ID_PRESET_RUN:
        case ID_PRESET_CHARGE:
            apply_preset(id);
            break;
        case ID_SENS_SYNC:
            if (qmp_poll_state(1) == 0) show_toast("Synced values from watch!");
            else show_toast("Sync failed (QEMU offline?)");
            break;
        case ID_WAKE:
            if (!qmp_vhw_cmd("wake_gesture=1")) show_toast("Wake gesture sent");
            break;
        case ID_SENS_APPLY:
            apply_sensors_and_battery();
            break;
        case ID_RAD_APPLY:
            apply_radio_settings();
            break;
        case ID_CALL_INCOMING: {
            char num[32], nm[64], cmd[160];
            get_edit_str(ID_CALL_NUM, num, sizeof(num));
            get_edit_str(ID_CALL_NAME, nm, sizeof(nm));
            if (!num[0]) strcpy(num, "010-9876-5432");
            snprintf(cmd, sizeof(cmd), "call_incoming=%s|%s", num, nm);
            if (qmp_vhw_cmd(cmd) == 0) { qmp_poll_state(0); show_toast("Incoming call triggered!"); }
            break;
        }
        case ID_CALL_ANSWER:
            if (qmp_vhw_cmd("call_answer=1") == 0) { qmp_poll_state(0); show_toast("Remote answered call"); }
            break;
        case ID_CALL_HOLD: {
            const char *c = (strcmp(g_live.call_state, "onHold") == 0) ? "call_resume=1" : "call_hold=1";
            if (qmp_vhw_cmd(c) == 0) { qmp_poll_state(0); show_toast("Toggled call hold"); }
            break;
        }
        case ID_CALL_HANGUP:
            if (qmp_vhw_cmd("call_hangup=1") == 0) { qmp_poll_state(0); show_toast("Call ended"); }
            break;
        case ID_SMS_SEND: {
            char snd[32], txt[160], cmd[256];
            get_edit_str(ID_SMS_SENDER, snd, sizeof(snd));
            get_edit_str(ID_SMS_TEXT, txt, sizeof(txt));
            if (!snd[0]) strcpy(snd, "010-9876-5432");
            if (!txt[0]) strcpy(txt, "Test SMS");
            snprintf(cmd, sizeof(cmd), "sms=%s|%s", snd, txt);
            if (qmp_vhw_cmd(cmd) == 0) show_toast("SMS sent to emulator");
            break;
        }
        }
        return 0;
    }

    case WM_TIMER:
        if (wp == TIMER_RECONNECT) {
            if (!g_connected) qmp_try_connect();
        } else if (wp == TIMER_POLL) {
            if (g_connected) qmp_poll_state(0);
        } else if (wp == TIMER_TOAST) {
            KillTimer(hwnd, TIMER_TOAST);
            g_toast[0] = '\0';
            InvalidateRect(hwnd, NULL, FALSE);
        } else if (wp == TIMER_MIN_HOLD) {
            KillTimer(hwnd, TIMER_MIN_HOLD);
            for (int i = 0; i < NUM_BTNS; i++) {
                if (g_btns[i].pending_release && g_btns[i].sent_down) {
                    g_btns[i].pending_release = 0;
                    g_btns[i].sent_down = 0;
                    qmp_send_key(g_btns[i].qcode, 0);
                }
            }
        }
        return 0;

    case WM_MOUSEMOVE: {
        int x = (short)LOWORD(lp), y = (short)HIWORD(lp);
        POINT pt = { x, y };
        int changed = 0;
        int ht_tab = -1;
        for (int i = 0; i < NUM_TABS; i++) {
            if (PtInRect(&g_rc_tabs[i], pt)) ht_tab = i;
        }
        if (ht_tab != g_hover_tab) { g_hover_tab = ht_tab; changed = 1; }
        if (g_cur_tab == 0) {
            for (int i = 0; i < NUM_BTNS; i++) {
                int h = PtInRect(&g_btns[i].rc, pt) ? 1 : 0;
                if (h != g_btns[i].hovered) { g_btns[i].hovered = h; changed = 1; }
            }
        }
        int ht = PtInRect(&g_rc_topmost, pt) ? 1 : 0;
        if (ht != g_hover_topmost) { g_hover_topmost = ht; changed = 1; }
        if (changed) InvalidateRect(hwnd, NULL, FALSE);
        TRACKMOUSEEVENT tme = { sizeof(tme), TME_LEAVE, hwnd, 0 };
        TrackMouseEvent(&tme);
        return 0;
    }

    case WM_MOUSELEAVE:
        g_hover_tab = -1;
        for (int i = 0; i < NUM_BTNS; i++) g_btns[i].hovered = 0;
        g_hover_topmost = 0;
        InvalidateRect(hwnd, NULL, FALSE);
        return 0;

    case WM_LBUTTONDOWN: {
        int x = (short)LOWORD(lp), y = (short)HIWORD(lp);
        POINT pt = { x, y };
        for (int i = 0; i < NUM_TABS; i++) {
            if (PtInRect(&g_rc_tabs[i], pt)) {
                switch_tab(i);
                return 0;
            }
        }
        if (PtInRect(&g_rc_topmost, pt)) {
            g_topmost = !g_topmost;
            SetWindowPos(hwnd, g_topmost ? HWND_TOPMOST : HWND_NOTOPMOST,
                         0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE);
            InvalidateRect(hwnd, NULL, FALSE);
            return 0;
        }
        if (g_cur_tab == 0) {
            for (int i = 0; i < NUM_BTNS; i++) {
                if (PtInRect(&g_btns[i].rc, pt)) {
                    g_active_btn = i;
                    SetCapture(hwnd);
                    press_button(i);
                    return 0;
                }
            }
        }
        return 0;
    }

    case WM_LBUTTONUP:
    case WM_CAPTURECHANGED:
        if (g_active_btn >= 0) {
            int idx = g_active_btn;
            g_active_btn = -1;
            if (GetCapture() == hwnd) ReleaseCapture();
            release_button(idx);
        }
        return 0;

    case WM_ERASEBKGND:
        return 1;

    case WM_PAINT: {
        PAINTSTRUCT ps;
        HDC hdc = BeginPaint(hwnd, &ps);
        paint_ui(hwnd, hdc);
        EndPaint(hwnd, &ps);
        return 0;
    }

    case WM_DESTROY:
        for (int i = 0; i < NUM_BTNS; i++) {
            if (g_btns[i].sent_down) {
                qmp_send_key(g_btns[i].qcode, 0);
                g_btns[i].sent_down = 0;
            }
        }
        qmp_close();
        if (g_font_title) DeleteObject(g_font_title);
        if (g_font_btn)   DeleteObject(g_font_btn);
        if (g_font_sub)   DeleteObject(g_font_sub);
        if (g_font_small) DeleteObject(g_font_small);
        if (g_font_bold)  DeleteObject(g_font_bold);
        if (g_br_bg)      DeleteObject(g_br_bg);
        if (g_br_card)    DeleteObject(g_br_card);
        if (g_br_edit)    DeleteObject(g_br_edit);
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcA(hwnd, msg, wp, lp);
}

int WINAPI WinMain(HINSTANCE hInst, HINSTANCE hPrev, LPSTR lpCmd, int nShow)
{
    (void)hPrev;
    int start_tab = 0;
    if (lpCmd && *lpCmd) {
        char host[128] = "";
        int port = 0, tab = 0;
        int n = sscanf(lpCmd, "%127s %d %d", host, &port, &tab);
        if (n >= 1 && strcmp(host, "-") != 0) {
            strncpy(g_host, host, sizeof(g_host) - 1);
            g_host[sizeof(g_host) - 1] = '\0';
        }
        if (n >= 2 && port > 0 && port <= 65535) g_port = port;
        if (n >= 3 && tab >= 0 && tab < NUM_TABS) start_tab = tab;
    }

    INITCOMMONCONTROLSEX icc = { sizeof(icc), ICC_STANDARD_CLASSES };
    InitCommonControlsEx(&icc);

    WSADATA wsa;
    WSAStartup(MAKEWORD(2, 2), &wsa);

    WNDCLASSEXA wc;
    memset(&wc, 0, sizeof(wc));
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = wnd_proc;
    wc.hInstance = hInst;
    wc.hCursor = LoadCursor(NULL, IDC_ARROW);
    wc.lpszClassName = "W120LHardwareCtrlWnd";
    RegisterClassExA(&wc);

    DWORD style = WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX | WS_CLIPCHILDREN;
    DWORD exstyle = WS_EX_TOPMOST;
    RECT wr = { 0, 0, WND_W, WND_H };
    AdjustWindowRectEx(&wr, style, FALSE, exstyle);

    HWND hwnd = CreateWindowExA(
        exstyle, wc.lpszClassName, "LG W120L Hardware Control", style,
        CW_USEDEFAULT, CW_USEDEFAULT, wr.right - wr.left, wr.bottom - wr.top,
        NULL, NULL, hInst, NULL);
    if (start_tab != 0) switch_tab(start_tab);
    ShowWindow(hwnd, nShow);
    UpdateWindow(hwnd);

    MSG msg;
    while (GetMessageA(&msg, NULL, 0, 0) > 0) {
        if (!IsDialogMessageA(hwnd, &msg)) {
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }
    }
    WSACleanup();
    return 0;
}
