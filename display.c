/*
 * realview_wide — the display half: crop the Real View plane inside dji_media_server.
 *
 * Real View is drawn by dji::DisplaySink (libOmxLiveDispSink.so,
 * OMX.dji.iv_renderer.yuv.liveview), which hands every frame to
 * duss_hal_display_push_frame(handle, plane, frame). The display layer can crop
 * a plane in hardware - duss_hal_display_plane_crop_set(handle, plane,
 * &{u8 en; u32 x, y, w, h}) - and shows the crop pixel for pixel, centred
 * (it cannot scale: the kernel answers "scale is not supported").
 *
 * The wide sensor modes deliver a frame whose right part is padding the ISP
 * fills from its own line memory, which flickers. Cropping the plane to the
 * real image hides the padding and centres the picture. This file GOT-hooks
 * push_frame in the sink, learns (handle, plane) of each eye from the frames
 * and applies the crop from a file the program writes:
 *
 *   crop = x,y,w,h      source rectangle in the frame (both eyes)
 *   crop = off          crop disabled
 *   log = <path>
 *
 * Reopening Real View resets the plane's crop, so it is applied again whenever a
 * plane's frames resume after a pause, and whenever the file changes.
 *
 * Nothing here runs by itself: only rvw_display_arm() starts it, called by the
 * injector in dji_media_server.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <elf.h>
#include <errno.h>
#include <fcntl.h>
#include <link.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define SINK_LIB "libOmxLiveDispSink.so"
#define PUSH_SYM "duss_hal_display_push_frame"

struct crop_arg {
    uint8_t en, pad[3];
    uint32_t x, y, w, h;
};

typedef int (*push_fn)(void *h, uint8_t plane, void *frame);
typedef int (*crop_fn)(void *h, uint8_t plane, struct crop_arg *c);

static push_fn real_push;
static crop_fn real_crop;
static char g_conf[256], g_log[256];
static struct crop_arg g_want;          /* what the file asks for */
static int g_gen;                       /* bumped when it changes */
static struct { void *h; uint8_t plane; int gen; long long last_ms; } g_planes[4];
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;
static int g_armed, g_hooked;
static int hook_cb(struct dl_phdr_info *info, size_t size, void *data);

static void logf_(const char *fmt, ...) {
    if (!g_log[0]) return;
    char line[400];
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    int n = snprintf(line, sizeof line, "[%ld.%03ld] display: ", (long)t.tv_sec, t.tv_nsec / 1000000L);
    va_list ap;
    va_start(ap, fmt);
    n += vsnprintf(line + n, sizeof line - (size_t)n - 1, fmt, ap);
    va_end(ap);
    if (n > (int)sizeof line - 2) n = (int)sizeof line - 2;
    line[n++] = '\n';
    int fd = open(g_log, O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) return;
    (void)!write(fd, line, (size_t)n);
    close(fd);
}

static long long now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (long long)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static void read_conf(void) {
    char buf[1024];
    int fd = open(g_conf, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return;
    ssize_t n = read(fd, buf, sizeof buf - 1);
    close(fd);
    if (n <= 0) return;
    buf[n] = 0;
    struct crop_arg c = g_want;
    for (char *line = buf; line && *line;) {
        char *nl = strchr(line, '\n');
        if (nl) *nl = 0;
        char *eq = strchr(line, '=');
        if (eq) {
            char *v = eq + 1;
            while (*v == ' ' || *v == '\t') v++;
            *eq = 0;
            for (char *e = eq; e > line && (e[-1] == ' ' || e[-1] == '\t'); e--) e[-1] = 0;
            unsigned x, y, w, h;
            if (!strcmp(line, "crop")) {
                if (!strncmp(v, "off", 3)) memset(&c, 0, sizeof c);
                else if (sscanf(v, "%u,%u,%u,%u", &x, &y, &w, &h) == 4 && w && h) {
                    memset(&c, 0, sizeof c);
                    c.en = 1; c.x = x; c.y = y; c.w = w; c.h = h;
                }
            } else if (!strcmp(line, "log")) {
                snprintf(g_log, sizeof g_log, "%.*s", (int)strcspn(v, " \t\r"), v);
            }
        }
        line = nl ? nl + 1 : NULL;
    }
    if (memcmp(&c, &g_want, sizeof c)) {
        pthread_mutex_lock(&g_mu);
        g_want = c;
        g_gen++;
        pthread_mutex_unlock(&g_mu);
        if (c.en) logf_("crop %u,%u %ux%u", c.x, c.y, c.w, c.h);
        else logf_("crop off");
    }
}

/* The file is a few bytes: reading it once a second is cheaper than being clever. The
 * sink is normally loaded from the start; if not, it is hooked once it appears. */
static void *conf_watch(void *arg) {
    (void)arg;
    for (;;) {
        read_conf();
        if (!g_hooked) dl_iterate_phdr(hook_cb, &g_hooked);
        sleep(1);
    }
    return NULL;
}

static int hook_push(void *h, uint8_t plane, void *frame) {
    long long t = now_ms();
    pthread_mutex_lock(&g_mu);
    int i, gen = g_gen;
    struct crop_arg c = g_want;
    for (i = 0; i < 4; i++)
        if (g_planes[i].h == h && g_planes[i].plane == plane) break;
    if (i == 4)
        for (i = 0; i < 4 && g_planes[i].h; i++) {}
    int apply = 0, resumed = 0;
    if (i < 4) {
        if (!g_planes[i].h) {
            g_planes[i].h = h;
            g_planes[i].plane = plane;
            g_planes[i].gen = -1;
        }
        resumed = g_planes[i].last_ms && t - g_planes[i].last_ms > 150;
        apply = g_planes[i].gen != gen || resumed;
        g_planes[i].gen = gen;
        g_planes[i].last_ms = t;
    }
    pthread_mutex_unlock(&g_mu);
    /* Nothing to undo on a plane we never cropped. */
    if (apply && real_crop && (c.en || gen > 1 || resumed)) {
        int r = real_crop(h, plane, &c);
        logf_("plane %u%s: crop_set en %u %u,%u %ux%u -> %d", plane, resumed ? " (resumed)" : "", c.en, c.x, c.y,
              c.w, c.h, r);
    }
    return real_push(h, plane, frame);
}

/* Point the sink's GOT slot for push_frame at hook_push. */
static int hook_cb(struct dl_phdr_info *info, size_t size, void *data) {
    (void)size;
    int *done = data;
    const char *name = info->dlpi_name;
    size_t n = name ? strlen(name) : 0, want = strlen(SINK_LIB);
    if (n < want || strcmp(name + n - want, SINK_LIB)) return 0;
    const ElfW(Dyn) *dyn = NULL;
    for (unsigned i = 0; i < info->dlpi_phnum; i++)
        if (info->dlpi_phdr[i].p_type == PT_DYNAMIC)
            dyn = (const ElfW(Dyn) *)(info->dlpi_addr + info->dlpi_phdr[i].p_vaddr);
    if (!dyn) return 1;
    const ElfW(Sym) *symtab = NULL;
    const char *strtab = NULL;
    const ElfW(Rela) *jmprel = NULL;
    size_t pltrelsz = 0;
    for (const ElfW(Dyn) *d = dyn; d->d_tag != DT_NULL; d++) {
        uintptr_t v = (uintptr_t)d->d_un.d_ptr;
        if (v && v < info->dlpi_addr) v += (uintptr_t)info->dlpi_addr;
        if (d->d_tag == DT_SYMTAB) symtab = (const ElfW(Sym) *)v;
        else if (d->d_tag == DT_STRTAB) strtab = (const char *)v;
        else if (d->d_tag == DT_JMPREL) jmprel = (const ElfW(Rela) *)v;
        else if (d->d_tag == DT_PLTRELSZ) pltrelsz = d->d_un.d_val;
    }
    if (!symtab || !strtab || !jmprel) return 1;
    for (size_t o = 0; o < pltrelsz / sizeof *jmprel; o++) {
        const ElfW(Rela) *r = &jmprel[o];
        if (strcmp(strtab + symtab[ELF64_R_SYM(r->r_info)].st_name, PUSH_SYM)) continue;
        void **slot = (void **)(info->dlpi_addr + r->r_offset);
        if (*slot == (void *)hook_push) { *done = 1; return 1; }
        long pg = sysconf(_SC_PAGESIZE);
        uintptr_t page = (uintptr_t)slot & ~(uintptr_t)(pg - 1);
        if (mprotect((void *)page, (size_t)pg, PROT_READ | PROT_WRITE)) {
            logf_("mprotect: %s", strerror(errno));
            return 1;
        }
        /* the HAL itself, not the slot: an earlier copy of this hook may sit there */
        void *hal = dlopen("libduml_hal.so", RTLD_NOW | RTLD_NOLOAD);
        void *orig = hal ? dlsym(hal, PUSH_SYM) : NULL;
        real_push = (push_fn)(orig ? orig : *slot);
        __atomic_store_n(slot, (void *)hook_push, __ATOMIC_SEQ_CST);
        mprotect((void *)page, (size_t)pg, PROT_READ);   /* RELRO: read-only again */
        logf_("%s: push_frame hooked", name);
        *done = 1;
        return 1;
    }
    logf_("%s does not import %s", name, PUSH_SYM);
    *done = -1;                                      /* do not look again */
    return 1;
}

/* Called once by the injector; a second call (a new mode) only re-reads the file. */
__attribute__((visibility("default"))) int rvw_display_arm(const char *conf);
__attribute__((visibility("default"))) int rvw_display_arm(const char *conf) {
    if (!conf || !*conf) return -2;
    if (g_armed) {
        read_conf();
        return 0;
    }
    snprintf(g_conf, sizeof g_conf, "%s", conf);
    read_conf();
    void *hal = dlopen("libduml_hal.so", RTLD_NOW | RTLD_NOLOAD);
    real_crop = hal ? (crop_fn)dlsym(hal, "duss_hal_display_plane_crop_set") : NULL;
    if (!real_crop) {
        logf_("no duss_hal_display_plane_crop_set here: not arming");
        return -3;
    }
    dl_iterate_phdr(hook_cb, &g_hooked);
    if (!g_hooked) logf_("%s is not loaded yet: hooking it when it is", SINK_LIB);
    g_armed = 1;
    pthread_t t;
    if (pthread_create(&t, NULL, conf_watch, NULL) == 0) pthread_detach(t);
    logf_("armed (pid %d, %s)", (int)getpid(), g_conf);
    return 0;
}
