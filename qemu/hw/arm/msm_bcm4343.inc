/* BCM4343A0 H4 transport on BLSP UART4. The stock BSA server drives
 * ttyHS99 via the Linux SPS driver. All traffic stays inside this VM. */
typedef enum {
    BT_IDLE, BT_WAIT_KEY, BT_WAIT_IO, BT_WAIT_CONFIRM, BT_AUTHENTICATED
} WatchAuthState;

typedef struct {
    MsmBamState bam;
    MemoryRegion uart_region, bam_region;
    qemu_irq irq;
    uint32_t reg[1024], isr;
    uint8_t tx[4096], rx[4096], name[248], addr[6], scan;
    unsigned ntx, nrx, writes, patches;
    bool trace, connected;
    WatchAuthState auth;
    bool bonded;
    uint8_t key[16];
    uint16_t sdp_channel;
#if defined(_WIN32) || defined(__linux__)
    volatile uint32_t *air;
    uint8_t *session; /* parent-owned, lives only until the watch window closes */
    QEMUTimer *air_timer;
#endif
} WatchBluetooth;

static const uint8_t offline_phone[6] = {1, 0, 0, 0, 0x12, 2};

static void bt_uart_irq(WatchBluetooth *s)
{
    qemu_set_irq(s->irq, !!(s->reg[UARTDM_IMR/4] & (s->isr | ISR_TXLEV)));
}

static void bt_event(WatchBluetooth *s, uint8_t event, const uint8_t *bytes, unsigned len)
{
    if (len > 255 || s->nrx + 3 + len > sizeof(s->rx)) {
        return;
    }
    s->rx[s->nrx++] = 4;
    s->rx[s->nrx++] = event;
    s->rx[s->nrx++] = len;
    memcpy(s->rx + s->nrx, bytes, len);
    s->nrx += len;
}

static void bt_command_status(WatchBluetooth *s, uint16_t opcode, uint8_t status)
{
    uint8_t event[] = { status, 1, opcode, opcode >> 8 };
    bt_event(s, 0x0f, event, sizeof(event));
}

static void bt_auth_complete(WatchBluetooth *s, uint8_t status)
{
    s->auth = status ? BT_IDLE : BT_AUTHENTICATED;
    bt_event(s, 0x06, (uint8_t[]){status, 1, 0}, 3);
#if defined(_WIN32) || defined(__linux__)
    /* The phone initiates encryption before opening any non-SDP PSM.
     * BSA requires this event on an SSP link even for stored keys. */
    if (!status && s->air) {
        bt_event(s, 0x08, (uint8_t[]){0,1,0,1}, 4);
    }
#endif
}

/* Model controller events for a single local Classic Bluetooth peer.
 * No key material or identities are imported from the host. */
static void bt_pair_reply(WatchBluetooth *s, uint16_t opcode, const uint8_t *arg,
                          unsigned size, WatchAuthState expected)
{
    uint8_t done[10] = {1, opcode, opcode >> 8, 0};
    unsigned required = opcode == 0x040b ? 22 : opcode == 0x042b ? 9 :
                        opcode == 0x0434 ? 7 : 6;
    if (size != required) {
        done[3] = 0x12;
    } else if (!s->connected || memcmp(arg, offline_phone, 6)) {
        done[3] = 2;
    } else if (s->auth != expected) {
        done[3] = 0x0c;
    }
    memcpy(done + 4, offline_phone, 6);
    bt_event(s, 0x0e, done, sizeof(done));
    if (done[3]) {
        return;
    }
    if (opcode == 0x040b) {
        bt_auth_complete(s, s->bonded && !memcmp(arg + 6, s->key, 16) ? 0 : 6);
    } else if (opcode == 0x040c) {
        s->auth = BT_WAIT_IO;
        bt_event(s, 0x31, offline_phone, 6);
    } else if (opcode == 0x042b) {
        uint8_t capabilities[9] = {0};
        uint8_t confirm[10] = {0};
        memcpy(capabilities, offline_phone, 6);
        capabilities[6] = 1; /* DisplayYesNo */
        capabilities[8] = 5; /* General bonding, numeric comparison */
        bt_event(s, 0x32, capabilities, sizeof(capabilities));
        memcpy(confirm, offline_phone, 6);
        stl_le_p(confirm + 6, g_random_int() % 1000000);
#if defined(_WIN32) || defined(__linux__)
        if (s->air) {
            s->air[12] = ldl_le_p(confirm + 6);
        }
#endif
        s->auth = BT_WAIT_CONFIRM;
        bt_event(s, 0x33, confirm, sizeof(confirm));
    } else {
        uint8_t paired[7] = {opcode == 0x042c ? 0 : 5};
        memcpy(paired + 1, offline_phone, 6);
        bt_event(s, 0x36, paired, sizeof(paired));
        if (!paired[0]) {
            uint8_t key_event[23];
            for (unsigned i = 0; i < sizeof(s->key); i += 4) {
                stl_le_p(s->key + i, g_random_int());
            }
            s->bonded = true;
            memcpy(key_event, offline_phone, 6);
            memcpy(key_event + 6, s->key, 16);
            key_event[22] = 5;
            bt_event(s, 0x18, key_event, sizeof(key_event));
        }
        bt_auth_complete(s, paired[0]);
    }
}

static void bt_l2cap_send(WatchBluetooth *s, uint16_t cid, const uint8_t *data,
                          unsigned len)
{
    if (s->nrx + 9 + len > sizeof(s->rx)) {
        return;
    }
    uint8_t *packet = s->rx + s->nrx;
    packet[0] = 2;
    stw_le_p(packet + 1, 0x2001);
    stw_le_p(packet + 3, len + 4);
    stw_le_p(packet + 5, len);
    stw_le_p(packet + 7, cid);
    memcpy(packet + 9, data, len);
    s->nrx += len + 9;
}

/* The phone has an empty service directory. Preserve the transaction ID. */
static void bt_sdp(WatchBluetooth *s, const uint8_t *query, unsigned len)
{
    if (len < 5 || !s->sdp_channel) {
        return;
    }
    uint8_t response[10] = {1, query[1], query[2], 0, 2, 0, 2};
    if (query[0] == 2 || query[0] == 6) {
        response[0] = query[0] + 1;
        response[4] = 5;
        response[6] = query[0] == 6 ? 2 : 0;
        response[7] = query[0] == 6 ? 0x35 : 0;
    }
    bt_l2cap_send(s, s->sdp_channel, response, 5 + response[4]);
}

#if defined(_WIN32) || defined(__linux__)
static void air_out(WatchBluetooth *,const uint8_t *,unsigned);
#endif

static void bt_acl(WatchBluetooth *s, const uint8_t *data, unsigned len)
{
    uint8_t sig[64] = {0};
    unsigned bytes;
    bool configure = false;

    bt_event(s, 0x13, (uint8_t[]){1,1,0,1,0}, 5);
    if (!s->connected || len < 4 || lduw_le_p(data) != len - 4) {
        return;
    }
#if defined(_WIN32) || defined(__linux__)
    if (s->air) {
        air_out(s,data,len);
        return;
    }
#endif
    if (lduw_le_p(data + 2) == 0x40) {
        bt_sdp(s, data + 4, len - 4);
        return;
    }
    if (len < 8 || lduw_le_p(data + 2) != 1 ||
        lduw_le_p(data + 6) > len - 8) {
        return;
    }
    sig[1] = data[5];
    switch (data[4]) {
    case 2: /* Connection request */
        if (len < 12) {
            return;
        }
        sig[0] = 3;
        memcpy(sig + 6, data + 10, 2);
        if (lduw_le_p(data + 8) == 1 && lduw_le_p(data + 10) >= 0x40) {
            s->sdp_channel = lduw_le_p(data + 10);
            sig[4] = 0x40;
            configure = true;
        } else {
            sig[8] = 2;
        }
        bytes = 8;
        break;
    case 4: /* Configuration request */
    case 6: /* Disconnection request */
        if (len < 12 || !s->sdp_channel || lduw_le_p(data + 8) != 0x40) {
            return;
        }
        sig[0] = data[4] + 1;
        if (data[4] == 4) {
            stw_le_p(sig + 4, s->sdp_channel);
            bytes = 6;
        } else {
            memcpy(sig + 4, data + 8, 4);
            s->sdp_channel = 0;
            bytes = 4;
        }
        break;
    case 8: /* Echo request */
        sig[0] = 9;
        bytes = MIN(lduw_le_p(data + 6), sizeof(sig) - 4);
        memcpy(sig + 4, data + 8, bytes);
        break;
    case 10: /* Information request */
        if (len < 10) {
            return;
        }
        sig[0] = 11;
        memcpy(sig + 4, data + 8, 2);
        if (lduw_le_p(data + 8) == 2) {
            bytes = 8; /* No extended features */
        } else {
            sig[6] = 1;
            bytes = 4;
        }
        break;
    default:
        return;
    }
    stw_le_p(sig + 2, bytes);
    bt_l2cap_send(s, 1, sig, bytes + 4);
    if (configure) {
        uint8_t request[8] = {4, 1, 4, 0};
        stw_le_p(request + 4, s->sdp_channel);
        bt_l2cap_send(s, 1, request, sizeof(request));
    }
}

static void bcm_command(WatchBluetooth *s, uint16_t opcode, const uint8_t *arg, unsigned size)
{
    uint8_t reply[255] = {1, opcode, opcode >> 8, 0};
    uint8_t *result = reply + 4;
    unsigned len = 0;
    static const uint8_t features[] = {0xff,0xfe,0x8f,0xfe,0xdb,0xff,0x7b,0x87};
    const uint8_t *phone = offline_phone;
    if (s->trace && opcode != 0xfc4c) {
        fprintf(stderr, "[bcm4343] HCI %04x len=%u patches=%u\n", opcode, size, s->patches);
    }
    switch (opcode) {
    case 0x0c03:
        s->scan = 0;
        s->connected = false;
        s->sdp_channel = 0;
        s->auth = BT_IDLE;
        break;
    case 0x1001: /* HCI and LMP 4.1, Broadcom */
        memcpy(result, (uint8_t[]){7,0x22,0,7,15,0,0x22,0x21}, 8);
        len = 8;
        break;
    case 0x1002:
        memset(result, 0xff, 31);
        len = 64;
        break;
    case 0x1003:
        memcpy(result, features, 8);
        len = 8;
        break;
    case 0x1004:
        result[0] = size ? arg[0] : 0;
        result[1] = 1;
        if (!result[0]) {
            memcpy(result + 2, features, 8);
        } else if (result[0] == 1) {
            result[2] = 7;
        } else {
            reply[3] = 0x12;
        }
        len = 10;
        break;
    case 0x1005:
        memcpy(result, (uint8_t[]){0xfd,3,64,8,0,4,0}, 7);
        len = 7;
        break;
    case 0x1009:
        memcpy(result, s->addr, 6);
        len = 6;
        break;
    case 0x100a:
        result[0] = 1;
        result[1] = 1;
        len = 2;
        break;
    case 0x0c13:
        memset(s->name, 0, sizeof(s->name));
        memcpy(s->name, arg, MIN(size, sizeof(s->name)));
        break;
    case 0x0c14:
        memcpy(result, s->name, sizeof(s->name));
        len = sizeof(s->name);
        break;
    case 0x0c19:
        result[0] = s->scan;
        len = 1;
        break;
    case 0x0c1a:
        if (size) {
            s->scan = arg[0] & 3;
        }
        break;
    case 0x0c0d: len = 4; break;
    case 0x0c12:
        if (size == 7 && (arg[6] || !memcmp(arg, phone, 6))) {
            result[0] = s->bonded;
            s->bonded = false;
            memset(s->key, 0, sizeof(s->key));
        }
        len = 2;
        break;
    case 0x0c23: len = 3; break;
    case 0x0c38: result[0] = 1; len = 1; break;
    case 0x0c39: result[0] = 1; stl_le_p(result+1, 0x9e8b33); len = 4; break;
    case 0x2002: result[0] = 27; result[2] = 8; len = 3; break;
    case 0x2003: result[0] = 1; len = 8; break;
    case 0x2007: len = 1; break;
    case 0x200f: result[0] = 8; len = 1; break;
    case 0x2018: /* LE Rand */
        stq_le_p(result, ((uint64_t)g_random_int() << 32) | g_random_int());
        len = 8;
        break;
    case 0x201c: result[0] = 0xff; len = 8; break;
    case 0xfc01:
        if (size == 6) {
            memcpy(s->addr, arg, 6);
        }
        break;
    case 0xfc4c: /* Accept RAM patch blocks as opaque controller data. */
        s->patches++;
        break;
    case 0x0401: { /* One offline phone on the virtual piconet. */
        uint8_t inquiry[15] = {1};
        memcpy(inquiry + 1, phone, 6);
        inquiry[7] = 1;
        inquiry[10] = 0x0c;
        inquiry[11] = 0x02;
        inquiry[12] = 0x5a;
        bt_event(s, 0x0f, (uint8_t[]){0,1,1,4}, 4);
        bt_event(s, 0x02, inquiry, sizeof(inquiry));
        bt_event(s, 1, (uint8_t[]){0}, 1);
        return;
    }
    case 0x0402: break;
    case 0x0419: { /* Remote Name Request */
        uint8_t remote[255] = {0};
        if (size < 6) {
            bt_event(s, 0x0f, (uint8_t[]){0x12,1,0x19,4}, 4);
            return;
        }
        bt_event(s, 0x0f, (uint8_t[]){0,1,0x19,4}, 4);
        memcpy(remote + 1, arg, 6);
        if (memcmp(arg, phone, 6) == 0) {
            memcpy(remote + 7, "Offline Phone", 13);
        } else {
            remote[0] = 4;
        }
        bt_event(s, 0x07, remote, sizeof(remote));
        return;
    }
    case 0x040a:
        bt_command_status(s, opcode, 0);
        return;
    case 0x0409:
    case 0x0405: {
        uint8_t event[11] = {0,1,0};
        if (size != (opcode == 0x0405 ? 13 : 7) || memcmp(arg, phone, 6) || s->connected) {
            bt_command_status(s, opcode, s->connected ? 0x0b : 4);
            return;
        }
        s->connected = true;
#if defined(_WIN32) || defined(__linux__)
        if (s->air) {
            s->air[2]++;
        }
#endif
        memcpy(event + 3, phone, 6);
        event[9] = 1;
        bt_command_status(s, opcode, 0);
        if (opcode == 0x0409 && !arg[6]) {
            bt_event(s,0x12,(uint8_t[]){0,1,0,0,0,0x12,2,0},8);
        }
        bt_event(s, 3, event, sizeof(event));
        return;
    }
    case 0x040b:
    case 0x040c:
        bt_pair_reply(s, opcode, arg, size, BT_WAIT_KEY);
        return;
    case 0x042b:
    case 0x0434:
        bt_pair_reply(s, opcode, arg, size, BT_WAIT_IO);
        return;
    case 0x042c:
    case 0x042d:
        bt_pair_reply(s, opcode, arg, size, BT_WAIT_CONFIRM);
        return;
    case 0x0406:
    case 0x0411:
    case 0x0413:
    case 0x041b:
    case 0x041c:
    case 0x041d:
    case 0x041f:
        if (!s->connected || size < 2 || lduw_le_p(arg) != 1) {
            bt_command_status(s, opcode, 2);
            return;
        }
        bt_command_status(s, opcode, 0);
        if (opcode == 0x0406) {
            s->connected = false;
            s->sdp_channel = 0;
            s->auth = BT_IDLE;
            bt_event(s, 5, (uint8_t[]){0,1,0,0x16}, 4);
        } else if (opcode == 0x0411) {
            s->auth = BT_WAIT_KEY;
            bt_event(s, 0x17, phone, 6);
        } else if (opcode == 0x0413) {
            bool enable = size == 3 && arg[2];
            uint8_t status = enable && s->auth != BT_AUTHENTICATED ? 5 : 0;
            bt_event(s, 8, (uint8_t[]){status,1,0,enable && !status}, 4);
        } else if (opcode == 0x041b) {
            bt_event(s, 0x0b, (uint8_t[]){0,1,0,7,0,0,0,0,0,8,0x80}, 11);
        } else if (opcode == 0x041c) {
            uint8_t page = size == 3 ? arg[2] : 0;
            uint8_t ext[13] = {0,1,0,page,1};
            if (page == 1) {
                ext[5] = 1;
            } else if (!page) {
                memcpy(ext + 5, (uint8_t[]){7,0,0,0,0,0,8,0x80}, 8);
            } else {
                ext[0] = 0x12;
            }
            bt_event(s, 0x23, ext, sizeof(ext));
        } else if (opcode == 0x041d) {
            bt_event(s, 0x0c, (uint8_t[]){0,1,0,7,15,0,0x22,0}, 8);
        } else {
            bt_event(s, 0x1c, (uint8_t[]){0,1,0,0,0}, 5);
        }
        return;
    case 0x040f:
        bt_command_status(s,opcode,size==4?0:0x12);
        if(size==4)bt_event(s,0x1d,(uint8_t[]){0,1,0,arg[2],arg[3]},5);
        return;
    case 0x0809:
        result[0]=1;
        len=3;
        break;
    case 0x080b:
        bt_command_status(s,opcode,size==7?0:0x12);
        if(size==7)bt_event(s,0x12,(uint8_t[]){0,1,0,0,0,0x12,2,arg[6]},8);
        return;
    case 0x1408: /* Read encryption key size */
        result[0] = 1;
        result[2] = 16;
        len = 3;
        if (!s->connected || s->auth != BT_AUTHENTICATED) {
            reply[3] = 2;
        }
        break;
    case 0x0c35: return;
    default:
        if ((opcode >> 10) != 3 && (opcode >> 10) != 0x3f &&
            (opcode >> 10) != 8 && (opcode >> 10) != 2) {
            reply[3] = 1;
        }
        break;
    }
    bt_event(s, 0x0e, reply, len + 4);
}

static void bt_h4_input(WatchBluetooth *s, uint8_t byte)
{
    if (!s->ntx && byte != 1 && byte != 2 && byte != 3) {
        if (byte == 0xfd && s->nrx < sizeof(s->rx)) {
            s->rx[s->nrx++] = 0xfc;
        }
        return;
    }
    s->tx[s->ntx++] = byte;
    unsigned header = s->tx[0] == 2 ? 5 : 4;
    if (s->ntx < header) {
        return;
    }
    unsigned len = header == 5 ? lduw_le_p(s->tx + 3) : s->tx[3];
    if (s->ntx == header + len && s->tx[0] == 1) {
        bcm_command(s, lduw_le_p(s->tx + 1), s->tx + 4, len);
    } else if (s->ntx == header + len && s->tx[0] == 2) {
        bt_acl(s, s->tx + 5, len);
    }
    if (s->ntx >= header + len || s->ntx == sizeof(s->tx)) {
        s->ntx = 0;
    }
}

static void bt_dma(WatchBluetooth *s, unsigned pipe)
{
    MsmBamPipe *p = &s->bam.pipes[pipe];
    /* The stock driver programs 0xfffc bytes. Only whole 8-byte
     * descriptors occupy the ring. */
    unsigned capacity = p->fifo_sizes & 0xfff8;
    bool rx = pipe == 7;
    if (!p->desc_fifo_addr || capacity < 8 ||
        p->evnt_reg >= capacity || p->evnt_reg % 8 ||
        p->sw_ofsts >= capacity || p->desc_fifo_addr > MSM_RAM_SIZE - capacity) {
        return;
    }
    while (p->sw_ofsts != p->evnt_reg && (!rx || s->nrx)) {
        uint8_t *desc = g_ddr_ptr + p->desc_fifo_addr + p->sw_ofsts;
        uint32_t addr = ldl_le_p(desc);
        unsigned len = lduw_le_p(desc + 4);
        if (!len || addr > MSM_RAM_SIZE - len) {
            break;
        }
        if (s->trace && s->writes < 180) {
            fprintf(stderr, "[bcm4343] pipe %u len=%u flags=%x\n", pipe, len,
                    lduw_le_p(desc + 6));
        }
        if (rx) {
            len = MIN(len, s->nrx);
            memcpy(g_ddr_ptr + addr, s->rx, len);
            s->nrx -= len;
            memmove(s->rx, s->rx + len, s->nrx);
            stw_le_p(desc + 4, len);
            stw_le_p(desc + 6, 0xc000);
            s->reg[UARTDM_RXSNAP/4] = len;
        } else {
            for (unsigned i = 0; i < len; i++) {
                bt_h4_input(s, g_ddr_ptr[addr + i]);
            }
            s->isr |= 0x80; /* TX_READY */
            bt_uart_irq(s);
        }
        p->sw_ofsts = (p->sw_ofsts + 8) % capacity;
        p->irq_stts |= 0x21;
        bam_update_irq(&s->bam, true);
    }
}

/* Host-only transport. No physical address or guest-accessible mailbox.
 * Slot contains one length-prefixed L2CAP packet including its header. */
#if defined(_WIN32) || defined(__linux__)
#define AIR_SLOTS 64
#define AIR_SLOT 2048
static void air_out(WatchBluetooth *s, const uint8_t *bytes, unsigned n)
{
    volatile uint32_t *a = s->air;
    uint32_t head = a[4];
    if (head - a[5] >= AIR_SLOTS || n > AIR_SLOT - 4) {
        a[10]++;
        return;
    }
    uint8_t *slot = (uint8_t *)a + 4096 + (head % AIR_SLOTS) * AIR_SLOT;
    stl_le_p(slot,n);
    memcpy(slot+4,bytes,n);
    smp_wmb();
    a[4] = head+1;
}

#include "sysemu/runstate.h"
static void air_tick(void *opaque)
{
    WatchBluetooth *s=opaque;
    volatile uint32_t *a=s->air;
    uint32_t cmd=a[3];
    if (s->session && s->session[20]) {
        a[15] = 1;
        qemu_system_shutdown_request(SHUTDOWN_CAUSE_GUEST_SHUTDOWN);
        return;
    }
    if(cmd && s->nrx < sizeof(s->rx)-100) {
        if(cmd==1 && !s->connected && (s->scan & 2)) {
            uint8_t req[10]={1,0,0,0,0x12,2,0x0c,2,0x5a,1};
            bt_event(s,4,req,10);
        } else if(cmd==2 && s->connected) {
            bt_event(s,5,(uint8_t[]){0,1,0,0x13},4);
            s->connected=false;
            s->auth=BT_IDLE;
            s->sdp_channel=0;
        } else if(cmd==3 && s->connected && s->auth==BT_IDLE) {
            s->auth=BT_WAIT_KEY;
            bt_event(s,0x17,offline_phone,6);
        }
        a[3]=0;
    }
    uint32_t tail=a[7];
    if (tail!=a[6] && s->nrx < sizeof(s->rx)-AIR_SLOT-10) {
        uint8_t *slot=(uint8_t*)a+4096+(AIR_SLOTS+tail%AIR_SLOTS)*AIR_SLOT;
        smp_rmb();
        unsigned len=ldl_le_p(slot);
        if (s->connected && len>=4 && len<=1021 && lduw_le_p(slot+4)==len-4) {
            bt_l2cap_send(s,lduw_le_p(slot+6),slot+8,len-4);
        }
        a[7]=tail+1;
    }
    if(s->nrx)bt_dma(s,7);
    memcpy((uint8_t*)a+32,s->addr,6);
    a[1]=s->scan | (s->connected?4:0) | (s->bonded?8:0) |
         (s->auth==BT_AUTHENTICATED?16:0);
    if (s->auth != BT_WAIT_CONFIRM) a[12]=0;
    if (s->session) {
        memcpy(s->session + 4, s->key, sizeof(s->key));
        s->session[0] = s->bonded;
        s->session[1] = s->bonded && a[14];
        if (!s->bonded) a[14] = 0;
    }
    a[11]++;
    timer_mod(s->air_timer,qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL)+10);
}

#ifdef __linux__
/* The launcher owns both mappings. Never open a system Bluetooth device. */
static void *linux_radio_map(const char *var, size_t size)
{
    const char *path = getenv(var);
    struct stat st;
    int fd = path ? open(path, O_RDWR | O_NOFOLLOW | O_CLOEXEC) : -1;
    void *mem = MAP_FAILED;

    if (fd >= 0) {
        if (!fstat(fd, &st) && S_ISREG(st.st_mode) && st.st_size == size &&
            st.st_uid == geteuid() && !(st.st_mode & 077)) {
            mem = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        }
        close(fd);
    }
    if (mem == MAP_FAILED) {
        error_report("Missing or invalid local Bluetooth mapping %s", var);
        exit(1);
    }
    return mem;
}
#endif

static void air_init(WatchBluetooth *s)
{
    const unsigned bytes=4096+2*AIR_SLOTS*AIR_SLOT;
#ifdef _WIN32
    HANDLE h=CreateFileMappingW(INVALID_HANDLE_VALUE,NULL,PAGE_READWRITE,
                                0,bytes,L"Local\\W120L-HCI-Phone-v1");
    if(!h || GetLastError()==ERROR_ALREADY_EXISTS ||
       !(s->air=MapViewOfFile(h,FILE_MAP_ALL_ACCESS,0,0,bytes))) {
        error_report("Cannot create the W120L local Bluetooth radio");
        exit(1);
    }
    /* Keep the simulated phone's bond across guest initiated restarts.
     * Nothing is persisted in the emulator directory or written to guest RAM. */
    const char *name = getenv("W120L_RADIO_SESSION");
    if (name && g_str_has_prefix(name, "Local\\W120L-Restart-")) {
        HANDLE session = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, name);
        if (session) {
            s->session = MapViewOfFile(session, FILE_MAP_ALL_ACCESS, 0, 0, 32);
            CloseHandle(session);
        }
        if (!s->session) {
            error_report("Cannot reopen the W120L Bluetooth session");
            exit(1);
        }
#else
    s->air = linux_radio_map("W120L_RADIO_FILE", bytes);
    s->session = linux_radio_map("W120L_RADIO_SESSION", 32);
    {
#endif
        if (s->session[0]) {
            memcpy(s->key, s->session + 4, sizeof(s->key));
            s->bonded = true;
            s->air[14] = s->session[1];
        }
    }
    s->air[0]=0x42543101;
    s->air_timer=timer_new_ms(QEMU_CLOCK_VIRTUAL,air_tick,s);
    air_tick(s);
}
#endif

static void bt_bam_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    WatchBluetooth *s = opaque;
    msm_bam_write(&s->bam, offset, value, size);
    if (s->trace && s->writes++ < 180) {
        fprintf(stderr, "[bcm4343] BAM %04x=%08x\n", (unsigned)offset, (unsigned)value);
    }
    if (offset == 0x7818 || offset == 0x8818) {
        bt_dma(s, 6);
        bt_dma(s, 7);
    }
}

static uint64_t bt_uart_read(void *opaque, hwaddr offset, unsigned size)
{
    WatchBluetooth *s = opaque;
    switch (offset) {
    case UARTDM_SR: return SR_TXRDY | SR_TXEMT;
    case UARTDM_ISR: return s->isr | ISR_TXLEV;
    case UARTDM_MISR: return (s->isr | ISR_TXLEV) & s->reg[UARTDM_IMR/4];
    default: return s->reg[offset/4];
    }
}

static void bt_uart_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    WatchBluetooth *s = opaque;
    s->reg[offset/4] = value;
    if (offset == UARTDM_CR && value == 0x300) {
        s->isr &= ~0x80;
    }
    if (offset == UARTDM_CR || offset == UARTDM_IMR) {
        bt_uart_irq(s);
    }
}

static const MemoryRegionOps bt_uart_ops = {
    .read = bt_uart_read, .write = bt_uart_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};
static uint64_t bt_bam_read(void *opaque, hwaddr offset, unsigned size)
{
    WatchBluetooth *s = opaque;
    /* BLSP is shared with the boot firmware. Linux checks for an
     * already enabled BAM and ownership of UART4 pipes before attaching. */
    if (offset >= 0x800 && offset < 0xa00 && (offset & 0x7f) == 0x0c) {
        return 0x800000c0;
    }
    return msm_bam_read(&s->bam, offset, size);
}

static const MemoryRegionOps bt_bam_ops = {
    .read = bt_bam_read, .write = bt_bam_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void bcm4343_init(MemoryRegion *mem, DeviceState *gic)
{
    WatchBluetooth *s = g_new0(WatchBluetooth, 1);
#if defined(_WIN32) || defined(__linux__)
    if (getenv("W120L_AIR")) {
        air_init(s);
    }
#endif
    s->trace = getenv("W120L_BT_TRACE") != NULL;
    memcpy(s->name, "BCM4343A0", 9);
    memcpy(s->addr, (uint8_t[]){2,0,0,0,0x12,2}, 6);
    s->bam.name = "blsp-bam";
    s->bam.ctrl = 2;
    s->bam.num_pipes = 16;
    s->bam.irq = qdev_get_gpio_in(gic, 238);
    s->irq = qdev_get_gpio_in(gic, 110);
    memory_region_init_io(&s->bam_region, NULL, &bt_bam_ops, s, "blsp-bam", 0x19000);
    memory_region_init_io(&s->uart_region, NULL, &bt_uart_ops, s, "bluetooth-uart", 4096);
    memory_region_add_subregion_overlap(mem, 0xf9904000, &s->bam_region, 30);
    memory_region_add_subregion_overlap(mem, 0xf9920000, &s->uart_region, 30);
}

