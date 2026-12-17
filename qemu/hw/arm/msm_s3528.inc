/* LG W120L rev B -- Synaptics S3528, I2C5 address 0x20.
 * RMI4 page description table, PLG310 queries and F12 object reports.
 * Only the first object is driven by single-pointer host input.
 */
enum {
    RMI_STATUS = 0x30, RMI_IRQ = 0x31, RMI_OBJECTS = 0x80,
    RMI_ABS_IRQ = 4, RMI_ATTN_GPIO = 17,
};

static struct {
    uint8_t page;
    uint8_t regs[5][256];
    bool trace;
    QEMUTimer *timer;
    struct {
        uint16_t x, y;
        bool down;
    } events[64];
    unsigned head, count;
    bool reporting;
} s3528;

static void s3528_report(void *opaque)
{
    unsigned i = s3528.head;
    uint8_t *r = s3528.regs[0];
    uint8_t *o = r + RMI_OBJECTS;
    if (!s3528.count || s3528.reporting) {
        return;
    }
    memset(o, 0, 80);
    if (s3528.events[i].down) {
        o[0] = 1;
        stw_le_p(o + 1, s3528.events[i].x);
        stw_le_p(o + 3, s3528.events[i].y);
        o[5] = 80;
        o[6] = 5;
        o[7] = 4;
    }
    s3528.head = (i + 1) % ARRAY_SIZE(s3528.events);
    s3528.count--;
    s3528.reporting = true;
    r[RMI_IRQ] |= RMI_ABS_IRQ;
    msm_tlmm_drive_pin(RMI_ATTN_GPIO, 0);
}

static void s3528_event(bool down, uint16_t x, uint16_t y)
{
    unsigned i = (s3528.head + s3528.count) % ARRAY_SIZE(s3528.events);
    if (s3528.trace) {
        fprintf(stderr, "[s3528] down=%d x=%u y=%u cfg=%x\n", down, x, y,
                g_tlmm.intr_cfg[RMI_ATTN_GPIO]);
    }
    if (!(s3528.regs[0][0x22] & RMI_ABS_IRQ)) {
        return;
    }
    if (s3528.count == ARRAY_SIZE(s3528.events)) {
        i = (i + ARRAY_SIZE(s3528.events) - 1) % ARRAY_SIZE(s3528.events);
    } else {
        s3528.count++;
    }
    s3528.events[i].x = x;
    s3528.events[i].y = y;
    s3528.events[i].down = down;
    if (!timer_pending(s3528.timer)) {
        s3528_report(NULL);
    }
}

static void s3528_reset(void)
{
    /* Each descriptor contains query, command, control, data, IRQ count,
     * function number. F34 and F01 precede the F12 attention bit. */
    static const uint8_t page0[][6] = {
        {0x32, 0x38, 0x39, 0x3d, 1, 0x34},
        {0x00, 0x20, 0x21, 0x30, 1, 0x01},
        {0x40, 0x50, 0x51, RMI_OBJECTS, 1, 0x12},
    };
    static const uint8_t f54[] = {0x00,0x20,0x21,0x90,1,0x54};
    static const uint8_t f55[] = {0x00,0x20,0x21,0x90,0,0x55};
    uint8_t *r = s3528.regs[0];
    memset(s3528.regs, 0, sizeof(s3528.regs));
    for (int i = 0; i < ARRAY_SIZE(page0); i++) {
        memcpy(r + 0xe9 - 6*i, page0[i], 6);
    }
    memcpy(s3528.regs[1] + 0xe9, f54, 6);
    memcpy(s3528.regs[2] + 0xe9, f55, 6);
    r[0] = 1;
    memcpy(r + 11, "PLG310", 6);
    memcpy(r + 0x39, "T139", 4);
    r[0x45] = 4;
    memset(r + 0x46, 0xff, 4);
    r[0x51 + 23] = 1;
    r[0x51 + 24] = 5;
    s3528.page = 0;
    s3528.head = s3528.count = 0;
    s3528.reporting = false;
    timer_del(s3528.timer);
    g_tlmm.in_out[RMI_ATTN_GPIO] |= 1;
    g_tlmm.intr_status[RMI_ATTN_GPIO] = 0;
    msm_tlmm_update_irq();
}

static void s3528_write(uint8_t addr, uint8_t data)
{
    if (s3528.trace) {
        fprintf(stderr, "[s3528] W %02x:%02x %02x\n", s3528.page, addr, data);
    }
    if (addr == 0xff) {
        s3528.page = data;
    } else if (s3528.page == 0 && addr == 0x20 && (data & 1)) {
        s3528_reset();
    } else if (s3528.page < ARRAY_SIZE(s3528.regs)) {
        s3528.regs[s3528.page][addr] = data;
    }
}

static uint8_t s3528_read(uint8_t addr, unsigned index, unsigned len)
{
    uint8_t page = s3528.page;
    uint8_t data = page < ARRAY_SIZE(s3528.regs) ? s3528.regs[page][addr] : 0;
    /* F01 query 17 is a separate packet inside the product ID range. */
    if (!page && addr == 17 + index && index < 4) {
        data = 1886611u >> (index * 8);
    }
    if (s3528.trace && !index) {
        fprintf(stderr, "[s3528] R %02x:%02x %u -> %02x\n", page, addr, len, data);
    }
    if (!page && addr == RMI_IRQ) {
        s3528.regs[0][addr] = 0;
        /* ATTN deassertion is not a falling edge. */
        g_tlmm.in_out[RMI_ATTN_GPIO] |= 1;
    }
    if (!page && addr == RMI_OBJECTS + index && index + 1 == len &&
        s3528.reporting) {
        s3528.reporting = false;
        timer_mod(s3528.timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 10000000);
    }
    return addr == 0xff ? page : data;
}

static void s3528_init(void)
{
    s3528.trace = getenv("MSM_TOUCHTRACE") != NULL;
    s3528.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, s3528_report, NULL);
    s3528_reset();
}
