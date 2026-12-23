/*
 * realview_wide — the display half, inside dji_media_server: the camera picture's crop,
 * place and size.
 *
 * DJI's Real View has two forms. In "PiP" (virtual liveview) the front cameras are the
 * display's video plane, 1920 x 1080 (scaled from 1280 x 720 by the GDC), and the drone's
 * picture with the OSD is drawn small into the transparent UI plane above it. In "3D" each
 * eye gets its own camera, 1280 x 720. Either way a dji::DisplaySink (libOmxLiveDispSink.so)
 * hands the camera frames to the display HAL.
 *
 * Crop. The wide sensor mode delivers a frame whose right part is padding the ISP fills from
 * its own line memory, which flickers. The display can crop a plane (it shows the crop pixel
 * for pixel, it cannot scale), and the sink centres by the full frame size, so the position
 * is moved along with the crop.
 *
 * Swap (PiP only). The drone's picture fills the view and the cameras are the small one:
 *   - VirtualBackVST::setScalerOutput, called when the view opens: a smaller GDC output;
 *   - the camera plane goes to the corner, above the UI plane;
 *   - DspProjector::projectViewFrame, which draws the drone's picture small into an RGB frame,
 *     is replaced by a plain copy (2D engine). The copy stays NV12: DJI's RGB is video range
 *     shown as full range, which looks faded, and the display only converts YUV planes right.
 * The setting is read when the view opens and stays until it closes.
 *
 * The same sink class and plane also show the drone's normal picture, other mods use the
 * plane too, and the HAL keeps a plane's crop when it changes hands. So only the Real View
 * sink is touched, from the moment it takes its plane until it gives it back, and crop and
 * position are put back before it does.
 *
 * It also keeps DJI's code going when Real View's form changes at a bad time: during a camera
 * restart (hook_channel) and while the view is open (hook_type).
 *
 * The program writes the config, renamed into place; a change applies with the next frame:
 *
 *   crop = x,y,w,h      source rectangle, in a frame of the size `of` gives
 *   crop = off
 *   of = WxH
 *   swap = 0|1
 *   log = <path>
 *
 * Nothing here runs by itself: only rvw_display_arm() starts it, called by the injector in
 * dji_media_server.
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
#include <poll.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/inotify.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define SINK_LIB "libOmxLiveDispSink.so"

/* dji::DisplaySink */
#define SINK_HANDLE_AT 0x250
#define SINK_PLANE_AT 0x259
/* the drone's normal picture goes through a render smoother; Real View's sink has none */
#define SINK_SMOOTHER_AT 0x5c0
#define PLANE_TYPE_VIDEO 1

/* The small camera picture of the swapped view: the frame's size and its top left corner. */
#define INSET_W 640u
#define INSET_H 360u
#define INSET_X 0
#define INSET_Y 0
/* DJI's camera plane is 0, its UI plane with the drone's picture 1 */
#define ORDER_ABOVE_UI 2

/* duss_frame_buffer */
#define PIXFMT_NV12 2
struct frame {
    uint8_t pad0[0x28];
    int32_t format;
    uint8_t pad1[0xc];
    uint32_t w, h;
    int32_t planes[28];
    int32_t n_planes;
};
#define OMX_FRAME_AT 0x28               /* OMX_BUFFERHEADERTYPE.pPlatformPrivate */
#define OMX_ERROR_HARDWARE 0x80001009u

/* duss_hal_2d_draw's argument: one source onto a window of the target */
struct draw_arg {
    uint8_t pad0[5], blocking, pad1[0x32];
    struct frame *src;
    uint8_t pad2[0x3c];
    uint32_t x, y, w, h;
    int32_t format;
    uint8_t pad3[0x28], n_src, pad4[7];
    struct frame *dst;
    uint8_t pad5[0x10];
};
_Static_assert(offsetof(struct frame, n_planes) == 0xb0, "duss_frame_buffer");
_Static_assert(offsetof(struct draw_arg, w) == 0x84 && offsetof(struct draw_arg, n_src) == 0xb8 &&
               sizeof(struct draw_arg) == 0xd8, "2d draw");
#define HAL_ALREADY_OPEN (-0x3ec)       /* the device handle is valid all the same */

/* the HAL's blending struct */
struct blend_arg {
    uint8_t en, en_alpha, pad0[2];
    uint32_t alpha;
    uint8_t alg, order, pad1[6];
    int32_t x, y;
    uint8_t tail[8];
};

struct crop_arg {
    uint8_t en, pad[3];
    uint32_t x, y, w, h;
};

typedef int (*acquire_fn)(void *h, int type, uint8_t *plane);
typedef int (*release_fn)(void *h, uint8_t plane);
typedef int (*push_fn)(void *h, uint8_t plane, struct frame *frame);
typedef int (*crop_fn)(void *h, uint8_t plane, struct crop_arg *c);
typedef int (*blend_fn)(void *h, uint8_t plane, struct blend_arg *b);
typedef int (*scaler_fn)(void *self, unsigned w, unsigned h);
typedef unsigned (*project_fn)(void *self, void *in, void *out);
typedef int (*form_fn)(void *self, int type);
typedef int (*draw_fn)(void *instance, struct draw_arg *a);

static acquire_fn real_acquire;
static release_fn real_release;
static push_fn real_push;
static crop_fn real_crop;
static blend_fn real_blend;
static scaler_fn real_scaler;
static project_fn real_project;
static form_fn real_channel, real_type;
static draw_fn draw_2d;
static void *g_2d;                      /* our instance of the 2D engine */

static char g_conf[256], g_log[256];
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;
static struct crop_arg g_want;          /* what the file asks for */
static uint32_t g_of_w, g_of_h;         /* the frame size g_want is for */
static bool g_want_swap;
static bool g_swapped;                  /* the open view is swapped */
#define N_PLANES 6
/* The planes DJI's sinks hold: the cameras' (one, or one per eye) and the UI plane. */
static struct view_plane {
    const uint8_t *sink;                /* NULL: free */
    void *h;
    uint8_t plane;
    bool ui;
    bool have_blend;
    bool shown;                         /* it got frames of the view */
    int last_rc;
    struct crop_arg crop;               /* as set by us */
    struct blend_arg base, blend;       /* the sink's own, and as set by us */
} g_planes[N_PLANES];
static int g_armed;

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

static void read_conf(void) {
    char buf[1024];
    int fd = open(g_conf, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return;
    ssize_t n = read(fd, buf, sizeof buf - 1);
    close(fd);
    if (n <= 0) return;
    buf[n] = 0;
    struct crop_arg c = {0};
    uint32_t of_w = 0, of_h = 0;
    bool swap = false;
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
                if (sscanf(v, "%u,%u,%u,%u", &x, &y, &w, &h) == 4 && w && h)
                    c = (struct crop_arg){.en = 1, .x = x, .y = y, .w = w, .h = h};
            } else if (!strcmp(line, "of")) {
                if (sscanf(v, "%ux%u", &w, &h) != 2) w = h = 0;
                of_w = w;
                of_h = h;
            } else if (!strcmp(line, "swap")) {
                swap = *v == '1';
            } else if (!strcmp(line, "log")) {
                snprintf(g_log, sizeof g_log, "%.*s", (int)strcspn(v, " \t\r"), v);
            }
        }
        line = nl ? nl + 1 : NULL;
    }
    pthread_mutex_lock(&g_mu);
    bool changed = memcmp(&c, &g_want, sizeof c) || of_w != g_of_w || of_h != g_of_h || swap != g_want_swap;
    g_want = c;
    g_of_w = of_w;
    g_of_h = of_h;
    g_want_swap = swap;
    pthread_mutex_unlock(&g_mu);
    if (changed) logf_("crop %u,%u %ux%u of %ux%u, swap %d", c.x, c.y, c.w, c.h, of_w, of_h, swap);
}

/* Whether the next events of `in` (waited for up to `ms`, -1: no limit) name the file `base`;
 * -1 when the watch is gone. */
static int conf_event(int in, const char *base, int ms) {
    struct pollfd p = {in, POLLIN, 0};
    if (poll(&p, 1, ms) <= 0) return 0;
    char buf[4096] __attribute__((aligned(__alignof__(struct inotify_event))));
    ssize_t n = read(in, buf, sizeof buf);
    if (n <= 0) return n < 0 && errno == EINTR ? 0 : -1;
    int hit = 0;
    for (char *q = buf; q < buf + n;) {
        const struct inotify_event *e = (const struct inotify_event *)q;
        if (e->mask & IN_IGNORED) return -1;            /* the folder is gone */
        if ((e->mask & IN_Q_OVERFLOW) || (e->len && !strcmp(e->name, base))) hit = 1;
        q += sizeof *e + e->len;
    }
    return hit;
}

/* ---- the hooks ---------------------------------------------------------------------------- */

/* The slot of (h, plane), NULL if it is not a Real View sink's. Call with g_mu held. */
static struct view_plane *plane_of(void *h, uint8_t plane) {
    for (int i = 0; i < N_PLANES; i++) {
        struct view_plane *p = &g_planes[i];
        if (p->sink && p->h == h && p->plane == plane)
            return *(void *const *)(p->sink + SINK_SMOOTHER_AT) ? NULL : p;
    }
    return NULL;
}

/* The sink passes a pointer to its own plane field: that names the object. */
static int hook_acquire(void *h, int type, uint8_t *plane) {
    int r = real_acquire(h, type, plane);
    if (r != 0) return r;
    const uint8_t *sink = plane - SINK_PLANE_AT;
    if (*(void *const *)(sink + SINK_HANDLE_AT) != h) return r;
    pthread_mutex_lock(&g_mu);
    for (int i = 0; i < N_PLANES; i++)
        if (!g_planes[i].sink) {
            g_planes[i] = (struct view_plane){.sink = sink, .h = h, .plane = *plane, .ui = type != PLANE_TYPE_VIDEO};
            break;
        }
    pthread_mutex_unlock(&g_mu);
    return r;
}

/* The wanted crop in a w x h frame, on even pixels (4:2:0). Call with g_mu held. */
static struct crop_arg crop_in(uint32_t w, uint32_t h) {
    struct crop_arg c = g_want;
    if (!c.en || !g_of_w || !g_of_h) return (struct crop_arg){0};
    c.x = c.x * w / g_of_w & ~1u;
    c.w = c.w * w / g_of_w & ~1u;
    c.y = c.y * h / g_of_h & ~1u;
    c.h = c.h * h / g_of_h & ~1u;
    return c;
}

static int hook_blend(void *h, uint8_t plane, struct blend_arg *arg) {
    pthread_mutex_lock(&g_mu);
    struct view_plane *p = arg ? plane_of(h, plane) : NULL;
    if (p) {
        p->base = p->blend = *arg;              /* hook_push moves it again */
        p->have_blend = true;
    }
    pthread_mutex_unlock(&g_mu);
    return real_blend(h, plane, arg);
}

/* Call with g_mu held. */
static void place(struct view_plane *p, const struct crop_arg *c, const struct blend_arg *b) {
    int rc = 0;
    if (memcmp(c, &p->crop, sizeof *c)) {
        struct crop_arg arg = *c;
        rc = real_crop(p->h, p->plane, &arg);
        if (rc == 0) p->crop = *c;
    }
    if (rc == 0 && memcmp(b, &p->blend, sizeof *b)) {
        struct blend_arg arg = *b;
        rc = real_blend(p->h, p->plane, &arg);
        if (rc == 0) p->blend = *b;
    }
    if (rc != p->last_rc) logf_("plane %u: crop or position refused: %d", p->plane, rc);
    p->last_rc = rc;
}

static int hook_push(void *h, uint8_t plane, struct frame *frame) {
    pthread_mutex_lock(&g_mu);
    struct view_plane *p = frame ? plane_of(h, plane) : NULL;
    if (p && p->have_blend) {
        uint32_t fw = frame->w, fh = frame->h;
        struct crop_arg c = p->ui ? (struct crop_arg){0} : crop_in(fw, fh);
        struct blend_arg b = p->base;
        if (p->ui) {
            if (frame->format == PIXFMT_NV12) {     /* hook_project's: no alpha in the pixels */
                b.en_alpha = 1;
                b.alpha = 255;
            }
        } else if (g_swapped) {
            b.x = INSET_X;
            b.y = INSET_Y;
            b.order = ORDER_ABOVE_UI;
        } else if (c.en) {
            b.x += (int32_t)(fw - c.w) / 2;
            b.y += (int32_t)(fh - c.h) / 2;
        }
        place(p, &c, &b);
        p->shown = true;
    }
    pthread_mutex_unlock(&g_mu);
    return real_push(h, plane, frame);
}

static int hook_release(void *h, uint8_t plane) {
    pthread_mutex_lock(&g_mu);
    struct view_plane *p = plane_of(h, plane);
    if (p && p->shown) {
        static const struct crop_arg off;
        place(p, &off, &p->base);
        if (!p->ui) g_swapped = false;
    }
    for (int i = 0; i < N_PLANES; i++)
        if (g_planes[i].h == h && g_planes[i].plane == plane) g_planes[i] = (struct view_plane){0};
    pthread_mutex_unlock(&g_mu);
    return real_release(h, plane);
}

static bool open_2d(void) {
    if (g_2d) return true;
    void *hal = dlopen("libduml_hal.so", RTLD_NOW | RTLD_NOLOAD);
    if (!hal) return false;
    int (*open_dev)(const char *, const uint64_t *, void **) =
        (int (*)(const char *, const uint64_t *, void **))dlsym(hal, "duss_hal_device_open");
    int (*create)(void *, const uint8_t *, void **) =
        (int (*)(void *, const uint8_t *, void **))dlsym(hal, "duss_hal_2d_create_instance");
    draw_2d = (draw_fn)dlsym(hal, "duss_hal_2d_draw");
    if (!open_dev || !create || !draw_2d) return false;
    void *dev = NULL;
    int r = open_dev("/dev/dji_c2d0", (const uint64_t[2]){0}, &dev);
    if (dev && (r == 0 || r == HAL_ALREADY_OPEN)) r = create(dev, (const uint8_t[3]){0, 1, 0}, &g_2d);
    if (!g_2d) logf_("no 2D engine (%d): the pictures stay as they are", r);
    return g_2d != NULL;
}

static int hook_scaler(void *self, unsigned w, unsigned h) {
    pthread_mutex_lock(&g_mu);
    bool swap = g_swapped = g_want_swap && open_2d();
    pthread_mutex_unlock(&g_mu);
    return swap ? real_scaler(self, INSET_W, INSET_H) : real_scaler(self, w, h);
}

static unsigned hook_project(void *self, void *in, void *out) {
    struct frame *src = *(struct frame **)((uint8_t *)in + OMX_FRAME_AT);
    struct frame *dst = *(struct frame **)((uint8_t *)out + OMX_FRAME_AT);
    pthread_mutex_lock(&g_mu);
    /* a frame once made NV12 stays so: the camera plane, and the swap with it, ends first */
    bool swap = src->format == PIXFMT_NV12 && (g_swapped || dst->format == PIXFMT_NV12);
    pthread_mutex_unlock(&g_mu);
    if (!swap) return real_project(self, in, out);
    dst->format = src->format;
    dst->w = src->w;
    dst->h = src->h;
    dst->n_planes = src->n_planes;
    memcpy(dst->planes, src->planes, sizeof dst->planes);
    struct draw_arg a = {.blocking = 1, .src = src, .w = dst->w, .h = dst->h,
                         .format = dst->format, .n_src = 1, .dst = dst};
    return draw_2d(g_2d, &a) == 0 ? 0 : OMX_ERROR_HARDWARE;
}

/* Switching between PiP and 3D tells the camera which of the two to run. DJI aborts the media
 * server when the camera is not up, which it is not for seconds after this mod restarts it. A
 * camera that starts runs both, and either form works with that. */
static int hook_channel(void *self, int type) {
    int r = real_channel(self, type);
    if (r != 0) logf_("the camera is away, it keeps both on (%d)", r);
    return 0;
}

/* An open view cannot change its form, and DJI drops the whole request for it, closing the view
 * included. A UI that restarts under a view in PiP that is on only for this mod (view_type.c)
 * closes it as the 3D one the user chose, so it would stay open for good. */
static int hook_type(void *self, int type) {
    int r = real_type(self, type);
    if (r != 0) logf_("the open view keeps its form (%d)", r);
    return 0;
}

/* The calls to `sym` in `lib`; the function itself lives in `home`. */
static struct hook {
    const char *lib, *sym, *home;
    void *fn, **real;
    bool done;
} HOOKS[] = {
#define HAL(name, what) {SINK_LIB, "duss_hal_display_" name, "libduml_hal.so", (void *)hook_##what, (void **)&real_##what, false}
    HAL("plane_blending_set", blend),
    HAL("push_frame", push),
    HAL("release_plane", release),
    HAL("aquire_plane", acquire),
#undef HAL
    {"libWorkModeLiveview.so", "_ZN3dji14VirtualBackVST15setScalerOutputEjj", "libWorkModeLiveview.so",
     (void *)hook_scaler, (void **)&real_scaler, false},
    {"libWorkModeLiveview.so", "_ZN3dji13CameraManager13camChannalSetENS0_16CAM_CHANNAL_TYPEE",
     "libWorkModeLiveview.so", (void *)hook_channel, (void **)&real_channel, false},
    {"libWorkModeLiveview.so", "_ZN3dji16LiveviewWorkMode29dealWithLiveviewVstTypeChangeE19LIVEVIEW_VST_TYPE_t",
     "libWorkModeLiveview.so", (void *)hook_type, (void **)&real_type, false},
    {"libOmxDspProjector.so", "_ZN3dji12DspProjector16projectViewFrameEP20OMX_BUFFERHEADERTYPES2_",
     "libOmxDspProjector.so", (void *)hook_project, (void **)&real_project, false},
};
#define N_HOOKS (sizeof HOOKS / sizeof HOOKS[0])

static bool all_hooked(void) {
    for (size_t i = 0; i < N_HOOKS; i++)
        if (!HOOKS[i].done) return false;
    return true;
}

static bool ends_with(const char *s, const char *end) {
    size_t n = s ? strlen(s) : 0, m = strlen(end);
    return n >= m && !strcmp(s + n - m, end);
}

static void set_slot(void **slot, struct hook *k) {
    /* the function itself, not what the slot holds: an earlier copy of this hook may sit there */
    void *home = dlopen(k->home, RTLD_NOW | RTLD_NOLOAD);
    void *orig = home ? dlsym(home, k->sym) : NULL;
    uintptr_t pg = (uintptr_t)sysconf(_SC_PAGESIZE), page = (uintptr_t)slot & ~(pg - 1);
    if (!orig || mprotect((void *)page, pg, PROT_READ | PROT_WRITE)) {
        logf_("%s: cannot hook %s", k->lib, k->sym);
        return;
    }
    *k->real = orig;
    __atomic_store_n(slot, k->fn, __ATOMIC_SEQ_CST);
    mprotect((void *)page, pg, PROT_READ);           /* RELRO: read-only again */
}

/* Point the libraries' GOT slots at the hooks. */
static int hook_cb(struct dl_phdr_info *info, size_t size, void *data) {
    (void)size;
    (void)data;
    bool ours = false;
    for (size_t i = 0; i < N_HOOKS; i++) ours |= !HOOKS[i].done && ends_with(info->dlpi_name, HOOKS[i].lib);
    if (!ours) return 0;
    const ElfW(Dyn) *dyn = NULL;
    for (unsigned i = 0; i < info->dlpi_phnum; i++)
        if (info->dlpi_phdr[i].p_type == PT_DYNAMIC)
            dyn = (const ElfW(Dyn) *)(info->dlpi_addr + info->dlpi_phdr[i].p_vaddr);
    const ElfW(Sym) *symtab = NULL;
    const char *strtab = NULL;
    const ElfW(Rela) *jmprel = NULL;
    size_t pltrelsz = 0;
    for (const ElfW(Dyn) *d = dyn; d && d->d_tag != DT_NULL; d++) {
        uintptr_t v = (uintptr_t)d->d_un.d_ptr;
        if (v && v < info->dlpi_addr) v += (uintptr_t)info->dlpi_addr;
        if (d->d_tag == DT_SYMTAB) symtab = (const ElfW(Sym) *)v;
        else if (d->d_tag == DT_STRTAB) strtab = (const char *)v;
        else if (d->d_tag == DT_JMPREL) jmprel = (const ElfW(Rela) *)v;
        else if (d->d_tag == DT_PLTRELSZ) pltrelsz = d->d_un.d_val;
    }
    if (!symtab || !strtab || !jmprel) return 0;
    for (size_t i = 0; i < N_HOOKS; i++) {
        struct hook *k = &HOOKS[i];
        if (k->done || !ends_with(info->dlpi_name, k->lib)) continue;
        for (size_t o = 0; o < pltrelsz / sizeof *jmprel; o++)
            if (!strcmp(strtab + symtab[ELF64_R_SYM(jmprel[o].r_info)].st_name, k->sym))
                set_slot((void **)(info->dlpi_addr + jmprel[o].r_offset), k);
        k->done = true;                              /* either way: do not look again */
        if (!*k->real) logf_("%s does not call %s", k->lib, k->sym);
    }
    return 0;
}

/* The file is re-read when it is replaced (inotify on its folder): no wakeups while nothing
 * changes. DJI's libraries are normally loaded from the start; if not, they are looked for once
 * a second. Without inotify (refused by policy), the file is read once a second. */
static void *conf_watch(void *arg) {
    (void)arg;
    char dir[256];
    snprintf(dir, sizeof dir, "%s", g_conf);
    char *slash = strrchr(dir, '/');
    const char *base = slash ? slash + 1 : g_conf;
    if (slash) *slash = 0;
    int in = inotify_init1(IN_CLOEXEC);
    if (in >= 0 && inotify_add_watch(in, slash ? dir : ".", IN_MOVED_TO) < 0) {
        close(in);
        in = -1;
    }
    if (in < 0) logf_("no inotify (%s): reading %s once a second", strerror(errno), base);
    for (int changed = 1;;) {
        if (changed) read_conf();
        if (!all_hooked()) dl_iterate_phdr(hook_cb, NULL);
        if (in < 0) {
            sleep(1);
            continue;
        }
        changed = conf_event(in, base, all_hooked() ? -1 : 1000);
        if (changed < 0) {
            logf_("the watch on %s ended: reading %s once a second", dir, base);
            close(in);
            in = -1;
        }
    }
    return NULL;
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
    dl_iterate_phdr(hook_cb, NULL);
    /* without the watcher no later setting would reach the hook: not armed, try again */
    pthread_t t;
    int rc = pthread_create(&t, NULL, conf_watch, NULL);
    if (rc != 0) {
        logf_("cannot start the config watcher: %s", strerror(rc));
        return -4;
    }
    pthread_detach(t);
    g_armed = 1;
    logf_("armed (pid %d, %s%s)", (int)getpid(), g_conf, all_hooked() ? "" : ", waiting for DJI's libraries");
    return 0;
}
