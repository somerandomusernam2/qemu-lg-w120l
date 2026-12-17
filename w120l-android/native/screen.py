from pathlib import Path
s=Path('../qemu/hw/arm/msm8226.c').read_text()
s=s.replace('    dpy_gfx_update(s->con, 0, 0, FB_W, FB_H);','''    dpy_gfx_update(s->con, 0, 0, FB_W, FB_H);
    static uint32_t *frames;
    if (!frames) {
        size_t len = 4096 + 2 * FB_W * FB_H * 4;
        int fd = open("display", O_RDWR | O_CREAT | O_CLOEXEC, 0600);
        if (fd >= 0) {
            if (ftruncate(fd, len) == 0) {
                void *ptr = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
                if (ptr != MAP_FAILED) { frames = ptr; }
            }
            close(fd);
        }
    }
    if (frames) {
        uint32_t n = frames[0] + 1;
        uint32_t *pixels = frames + 1024 + (n & 1) * FB_W * FB_H;
        for (y = 0; y < FB_H; y++) {
            uint8_t *row = dst + y * stride;
            for (x = 0; x < FB_W; x++, row += 4) {
                *pixels++ = 0xff000000u | row[0] << 16 | row[1] << 8 | row[2];
            }
        }
        qatomic_store_release(&frames[0], n);
    }''')
s=s.replace('static void msm_fbcon_invalidate', '''static QEMUTimer *android_refresh;
static void android_frame(void *opaque)
{
    msm_fbcon_update(opaque);
    timer_mod(android_refresh, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 33);
}

static void msm_fbcon_invalidate''')
s=s.replace('qemu_console_resize(fb->con, FB_W, FB_H);','''qemu_console_resize(fb->con, FB_W, FB_H);
        android_refresh = timer_new_ms(QEMU_CLOCK_VIRTUAL, android_frame, fb);
        timer_mod(android_refresh, 33);''')
Path('msm8226.c').write_text(s)
