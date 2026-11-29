/*
 * camfov — wider front-camera view, the preloaded half.
 *
 * The camera service fixes the MIPI receiver geometry once, inside
 * sensor_hi556_probe, about a second after it starts; nothing in the running
 * process can change it afterwards (no stream start calls it again). The only
 * place early enough is code the service loads before its init thread runs:
 * this library, preloaded by the mod's program (supervisor.c) with LD_PRELOAD.
 *
 * Three layers have to agree, and this library fixes two of them:
 *
 *   1. libsensor_hi556.so, patched right after the service dlopen()s it:
 *      - hi556_plat_config_mipi_rx builds the combo_rx descriptor from the
 *        runtime mode struct: `ldrh w8,[x19,#0x6c]` (width) and
 *        `ldrh w9,[x19,#0x6e]` (height) become `mov w8,#W` / `mov w9,#H`, so the
 *        receiver accepts the wide frame whatever the mode struct says;
 *      - the sensor mode table (.data.rel.ro) is set to the wide window, so the
 *        sensor really sends W x H and not the stock 1920 x 814.
 *   2. the stream-group configs the service reads from /system/etc: the RAW
 *      streams' `res = 1920, 814` lines, served from a memfd with the wide
 *      geometry. The ISP buffer has to match the sensor, or FrameMonitor tears
 *      the stream down a moment after the first frame.
 *
 * Every patch is gated on the exact bytes it replaces. A different firmware (or
 * a different sensor library) leaves the camera untouched and stock.
 *
 * Every hook is a pass-through in any process that is not dji_camera3: this
 * library is also preloaded into dji_glasses, as every mod's preload library is.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <link.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

#include "tg.h"

TG_MOD("camfov");

/* The mod's program does the work; as a preload in dji_glasses there is nothing to do. */
__attribute__((visibility("default"))) int tg_mod_init(const tg_host *host) {
    (void)host;
    return 0;
}

/* ---- the firmware's own numbers ---------------------------------------- */

/* libsensor_hi556.so as built into fw 10.00.67.17. Addresses are vaddrs of the
 * unrelocated image: the first LOAD segment starts at 0x7000 (so a file offset f
 * is vaddr f + 0x7000) and the RW one at vaddr = file offset + 0x20000. */
#define SENSOR_LIB      "libsensor_hi556.so"
#define RX_WIDTH_AT     0x15c08u          /* ldrh w8, [x19, #0x6c] */
#define RX_HEIGHT_AT    0x15c0cu          /* ldrh w9, [x19, #0x6e] */
#define RX_WIDTH_OP     0x7940da68u
#define RX_HEIGHT_OP    0x7940de69u
/* _hi556_update_frame_timing, inlined into _hi556_set_mode: it writes the sensor's
 * line length and frame length from its own mode struct (+0x4c/+0x4e), overriding the
 * mode table. With a 1444-line readout the struct says 1134 frame lines (pixel clock /
 * (line length x 60 fps)), a frame shorter than the readout: the sensor then streams
 * lines across the frame boundary and the receiver reports REDUNDANT_LINE_ERR. */
#define LLP_AT          0xe150u           /* ldrh w8, [x21, #0x4c] -> register 8 */
#define FLL_AT          0xe288u           /* ldrh w8, [x21, #0x4e] -> register 6 */
#define LLP_OP          0x79409aa8u
#define FLL_OP          0x79409ea8u
/* hi556_plat_config_mipi_rx reads the frame rate from the same struct (+0x54, in
 * milli-fps) and configures the receiver for it. The sensor now runs at half the
 * frame rate, so the receiver gets the matching number instead of 59.94. */
#define RX_FPS_AT       0x15b8cu          /* ldr w8, [x19, #0x54] */
#define RX_FPS_OP       0xb9405668u
#define RX_FPS_MILLI    29970u

/* One {u16 reg, u16 value} pair of the sensor's single mode table. */
struct mode_word {
    uint16_t reg;
    uint32_t vaddr;
    uint16_t stock;
    uint16_t wide;
};

/* The stock values, and what the wide window needs: the public mainline HI556
 * register set (crop off, full-width window) with the PLL untouched, so the
 * sensor keeps its pixel rate and the taller frame halves the frame rate to
 * about 30 fps - which is what a 1080p live view needs anyway. */
static const struct mode_word MODE_16X9[] = {
    {0x004c, 0x3a628, 0x0100, 0x0000},   /* crop_fhd_enable    */
    {0x0008, 0x3a688, 0x0a04, 0x0b00},   /* line_length_pck    */
    {0x0012, 0x3a6e8, 0x00dc, 0x000e},   /* x_addr_start       */
    {0x0018, 0x3a718, 0x0963, 0x0a33},   /* x_addr_end         */
    {0x0024, 0x3a7a8, 0x025d, 0x0122},   /* y offset above the window (start - 8) */
    {0x0026, 0x3a808, 0x0264, 0x012a},   /* y_addr_start       */
    {0x002a, 0x3a7d8, 0x0262, 0x0127},   /* y offset above the window (start - 3) */
    {0x002c, 0x3a838, 0x0592, 0x06cf},   /* y_addr_end         */
    {0x0006, 0x3a8f8, 0x0474, 0x0814},   /* frame_length_lines */
    {0x0a12, 0x3a958, 0x0780, 0x0a20},   /* x_output_size      */
    {0x0a14, 0x3a988, 0x032e, 0x05a4},   /* y_output_size      */
};
/* The same vertical expansion on the stock 1920-wide line: the diagnostic
 * geometry, it tells the receiver's width check apart from its height check. */
static const struct mode_word MODE_1920X1444[] = {
    {0x004c, 0x3a628, 0x0100, 0x0000},
    {0x0008, 0x3a688, 0x0a04, 0x0a04},
    {0x0012, 0x3a6e8, 0x00dc, 0x00dc},
    {0x0018, 0x3a718, 0x0963, 0x0963},
    {0x0024, 0x3a7a8, 0x025d, 0x0122},
    {0x0026, 0x3a808, 0x0264, 0x012a},
    {0x002a, 0x3a7d8, 0x0262, 0x0127},
    {0x002c, 0x3a838, 0x0592, 0x06cf},
    {0x0006, 0x3a8f8, 0x0474, 0x0814},
    {0x0a12, 0x3a958, 0x0780, 0x0780},
    {0x0a14, 0x3a988, 0x032e, 0x05a4},
};

/* The stock mode, unchanged: only the stream configs are touched (see g_lvh). */
static const struct mode_word MODE_STOCK[] = {
    {0x004c, 0x3a628, 0x0100, 0x0100},
    {0x0008, 0x3a688, 0x0a04, 0x0a04},
    {0x0012, 0x3a6e8, 0x00dc, 0x00dc},
    {0x0018, 0x3a718, 0x0963, 0x0963},
    {0x0024, 0x3a7a8, 0x025d, 0x025d},
    {0x0026, 0x3a808, 0x0264, 0x0264},
    {0x002a, 0x3a7d8, 0x0262, 0x0262},
    {0x002c, 0x3a838, 0x0592, 0x0592},
    {0x0006, 0x3a8f8, 0x0474, 0x0474},
    {0x0a12, 0x3a958, 0x0780, 0x0780},
    {0x0a14, 0x3a988, 0x032e, 0x032e},
};

/* Stock everything except crop_fhd_enable. The stock table runs the sensor in its
 * FHD crop mode; clearing that bit is the cheapest way to find out whether the
 * sensor has a wider field to give at all, with the frame, the receiver and the
 * ISP exactly as they are in the stock pipeline (so the only variable is the bit). */
static const struct mode_word MODE_1920X814_CROP_OFF[] = {
    {0x004c, 0x3a628, 0x0100, 0x0000},   /* crop_fhd_enable off */
    {0x0008, 0x3a688, 0x0a04, 0x0a04},
    {0x0012, 0x3a6e8, 0x00dc, 0x00dc},
    {0x0018, 0x3a718, 0x0963, 0x0963},
    {0x0024, 0x3a7a8, 0x025d, 0x025d},
    {0x0026, 0x3a808, 0x0264, 0x0264},
    {0x002a, 0x3a7d8, 0x0262, 0x0262},
    {0x002c, 0x3a838, 0x0592, 0x0592},
    {0x0006, 0x3a8f8, 0x0474, 0x0474},
    {0x0a12, 0x3a958, 0x0780, 0x0780},
    {0x0a14, 0x3a988, 0x032e, 0x032e},
};

/* Stock width and 1080 lines: the ISP's 16:9 output window is the full 1920 columns,
 * so the view widens from ~39 to ~50 degrees without changing the frame rate - 1080
 * lines fit inside the driver's own 1134-line frame, but only if the window starts
 * near the top of the array (the readout has to end before the frame does, or the
 * sensor streams across the frame boundary and the frame is a mix of two). */
static const struct mode_word MODE_1920X1080[] = {
    {0x004c, 0x3a628, 0x0100, 0x0100},   /* crop_fhd_enable as stock */
    {0x0008, 0x3a688, 0x0a04, 0x0a04},   /* line_length_pck unchanged */
    {0x0012, 0x3a6e8, 0x00dc, 0x00dc},   /* x window unchanged */
    {0x0018, 0x3a718, 0x0963, 0x0963},
    {0x0024, 0x3a7a8, 0x025d, 0x002e},   /* y offset above the window (start - 8) */
    {0x0026, 0x3a808, 0x0264, 0x0036},   /* y_addr_start 54 */
    {0x002a, 0x3a7d8, 0x0262, 0x0033},   /* y offset above the window (start - 3) */
    {0x002c, 0x3a838, 0x0592, 0x046d},   /* y_addr_end 1133 */
    {0x0006, 0x3a8f8, 0x0474, 0x0474},   /* frame_length_lines unchanged */
    {0x0a12, 0x3a958, 0x0780, 0x0780},   /* x_output_size unchanged */
    {0x0a14, 0x3a988, 0x032e, 0x0438},   /* y_output_size 1080 */
};

/* The same frame with crop_fhd_enable cleared, in case that bit is what makes the
 * sensor hand out a converted (wider) window instead of a crop of the array. */
static const struct mode_word MODE_1920X1080_NOCROP[] = {
    {0x004c, 0x3a628, 0x0100, 0x0000},   /* crop_fhd_enable off */
    {0x0008, 0x3a688, 0x0a04, 0x0a04},
    {0x0012, 0x3a6e8, 0x00dc, 0x00dc},
    {0x0018, 0x3a718, 0x0963, 0x0963},
    {0x0024, 0x3a7a8, 0x025d, 0x002e},
    {0x0026, 0x3a808, 0x0264, 0x0036},
    {0x002a, 0x3a7d8, 0x0262, 0x0033},
    {0x002c, 0x3a838, 0x0592, 0x046d},
    {0x0006, 0x3a8f8, 0x0474, 0x0474},
    {0x0a12, 0x3a958, 0x0780, 0x0780},
    {0x0a14, 0x3a988, 0x032e, 0x0438},
};

struct geometry {
    const char *name;
    unsigned w, h;
    const struct mode_word *words;
    unsigned n;
    uint16_t llp;          /* line length in pixels; 0 = keep the driver's */
    uint16_t fll;          /* frame length in lines */
};

/* llp 2816 (the public register set's value for a 2592-wide readout) and fll 2068 give
 * 174 MHz / (2816 x 2068) = 29.9 fps, and a frame longer than the 1444-line readout. */
static const struct geometry GEOMETRIES[] = {
    {"stock", 1920, 814, MODE_STOCK, sizeof MODE_STOCK / sizeof MODE_STOCK[0], 0, 0},
    {"2592x1444", 2592, 1444, MODE_16X9, sizeof MODE_16X9 / sizeof MODE_16X9[0], 2816, 2068},
    {"1920x814", 1920, 814, MODE_1920X814_CROP_OFF, sizeof MODE_1920X814_CROP_OFF / sizeof MODE_1920X814_CROP_OFF[0], 0, 0},
    {"1920x1080", 1920, 1080, MODE_1920X1080, sizeof MODE_1920X1080 / sizeof MODE_1920X1080[0], 0, 0},
    {"1920x1080-nocrop", 1920, 1080, MODE_1920X1080_NOCROP, sizeof MODE_1920X1080_NOCROP / sizeof MODE_1920X1080_NOCROP[0], 0, 0},
    {"1920x1444", 1920, 1444, MODE_1920X1444, sizeof MODE_1920X1444 / sizeof MODE_1920X1444[0], 0, 2068},
};

/* ---- state ------------------------------------------------------------- */

static int g_on;                       /* we run inside dji_camera3 and were asked to patch */
static const struct geometry *g_geom;
static char g_log_path[256];
static int g_patched;                  /* the sensor library is already taken care of */
static int g_res = 1;                  /* serve the stream-group configs at the wide geometry */
static int g_timing = 1;               /* override the driver's llp/fll (30 fps) */
static int g_ports;                    /* patch the cam-info port table (off: see README) */
static int g_lvh;                      /* liveview output height; 0 = leave the configs alone */
static int g_fov = -1;                 /* "fov_ctrl" in the camera's default property tree; -1 = leave it */

/* The camera's default property tree carries the still/video user settings, `fov_ctrl`
 * among them ("00" stock). It is the only place that knob is reachable from a file, and
 * a wider field would have to come from it: the ISP crops the frame to the aspect of its
 * output, and the output size itself is validated (see the README). */
#define CAMERA_CONF "dji_default_camera_dual_hi556_us.json"
static const char FOV_KEY[] = "\"fov_ctrl\":\"";

static int is_camera_conf(const char *path) {
    size_t n = strlen(path), want = sizeof CAMERA_CONF - 1;
    return n >= want && !strcmp(path + n - want, CAMERA_CONF);
}

static char *fov_text(const char *in, size_t len, size_t *out_len);

static char *fov_text_of(const char *path, size_t *out_len) {
    int fd = (int)syscall(__NR_openat, AT_FDCWD, path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return NULL;
    struct stat st;
    if (fstat(fd, &st) < 0 || st.st_size <= 0 || st.st_size > (1 << 20)) { close(fd); return NULL; }
    char *in = malloc((size_t)st.st_size + 1);
    if (!in) { close(fd); return NULL; }
    size_t got = 0;
    while (got < (size_t)st.st_size) {
        ssize_t r = read(fd, in + got, (size_t)st.st_size - got);
        if (r <= 0) break;
        got += (size_t)r;
    }
    close(fd);
    in[got] = 0;
    char *out = fov_text(in, got, out_len);
    free(in);
    return out;
}

/* Copies `in` with every fov_ctrl value replaced; NULL when nothing was rewritten. */
static char *fov_text(const char *in, size_t len, size_t *out_len) {
    if (g_fov < 0) return NULL;
    char *out = malloc(len + 1);
    if (!out) return NULL;
    memcpy(out, in, len);
    out[len] = 0;
    char val[3];
    snprintf(val, sizeof val, "%02x", g_fov & 0xff);
    int hits = 0;
    for (size_t i = 0; i + sizeof FOV_KEY - 1 + 2 <= len; i++)
        if (!memcmp(out + i, FOV_KEY, sizeof FOV_KEY - 1)) {
            memcpy(out + i + sizeof FOV_KEY - 1, val, 2);
            hits++;
        }
    if (!hits) { free(out); return NULL; }
    *out_len = len;
    return out;
}

/* The ISP crops the 1920 x 814 sensor frame to the aspect of its YUV output before it
 * scales it down, so the visible field is set by the *output* aspect and not by the
 * sensor: at 1280 x 720 it keeps a 1420 x 799 centre crop (measured, see the README).
 * Asking for 1280 x 542 instead - the sensor frame's own 2.36:1 - should make that crop
 * the full width, which is the whole point of this mod. */

static void logf_(const char *fmt, ...) {
    if (!g_log_path[0]) return;
    char line[300];
    int pre = snprintf(line, sizeof line, "[%d] ", (int)getpid());
    if (pre < 0) return;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line + pre, sizeof line - (size_t)pre - 2, fmt, ap);
    va_end(ap);
    n += pre;
    if (n < 0) return;
    if (n > (int)sizeof line - 2) n = (int)sizeof line - 2;
    line[n++] = '\n';
    int fd = (int)syscall(__NR_openat, AT_FDCWD, g_log_path, O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) return;
    ssize_t w = write(fd, line, (size_t)n);
    (void)w;
    close(fd);
}

/* /proc/self/exe ends in /dji_camera3 only in the camera service. */
static int is_camera_process(void) {
    char exe[128];
    ssize_t n = readlink("/proc/self/exe", exe, sizeof exe - 1);
    if (n <= 0) return 0;
    exe[n] = 0;
    const char *b = strrchr(exe, '/');
    return b && !strcmp(b + 1, "dji_camera3");
}

/* Setup cannot live in the constructor alone: bionic runs the constructors of the
 * dependencies first, so a library that dlopen()s the sensor driver from its own
 * constructor does it before ours runs, and an armed flag set here would be too late
 * for that very load. Every hook therefore starts with ensure_init(), and if the
 * sensor library is already mapped it is patched right there. */
static int g_ready;
static int patch_sensor_lib(void);
static void patch_if_loaded(void);

static void ensure_init(void) {
    if (g_ready) return;
    g_ready = 1;
    /* The supervisor passes the geometry; without that env we were preloaded into
     * dji_glasses by the loader, where this library has no business at all. */
    const char *w = getenv("CAMFOV_W"), *h = getenv("CAMFOV_H");
    if (!w || !h || !is_camera_process()) return;
    unsigned gw = (unsigned)strtoul(w, NULL, 10), gh = (unsigned)strtoul(h, NULL, 10);
    const char *name = getenv("CAMFOV_GEOM");
    for (unsigned i = 0; i < sizeof GEOMETRIES / sizeof GEOMETRIES[0]; i++)
        if (name && !strcmp(GEOMETRIES[i].name, name)) g_geom = &GEOMETRIES[i];
    if (!g_geom)
        for (unsigned i = 0; i < sizeof GEOMETRIES / sizeof GEOMETRIES[0]; i++)
            if (GEOMETRIES[i].w == gw && GEOMETRIES[i].h == gh) g_geom = &GEOMETRIES[i];
    if (!g_geom) return;
    const char *res = getenv("CAMFOV_RES");
    if (res && !strcmp(res, "0")) g_res = 0;
    const char *timing = getenv("CAMFOV_TIMING");
    if (timing && !strcmp(timing, "0")) g_timing = 0;
    const char *ports = getenv("CAMFOV_PORTS");
    if (ports && !strcmp(ports, "1")) g_ports = 1;
    const char *fov = getenv("CAMFOV_FOV");
    if (fov) g_fov = atoi(fov);
    const char *lvh = getenv("CAMFOV_LVH");
    if (lvh) g_lvh = atoi(lvh);
    const char *log = getenv("CAMFOV_LOG");
    if (log) snprintf(g_log_path, sizeof g_log_path, "%s", log);
    g_on = 1;
    logf_("camfov: %ux%u armed (pid %d, %s%s)", g_geom->w, g_geom->h, (int)getpid(),
          g_res ? "" : "no configs, ", g_timing ? "30 fps" : "driver timing");
    patch_if_loaded();
}

__attribute__((constructor)) static void camfov_start(void) {
    ensure_init();
}

/* ---- memory patches ---------------------------------------------------- */

static long page_size(void) {
    static long s;
    if (!s) s = sysconf(_SC_PAGESIZE);
    return s > 0 ? s : 4096;
}

/* The /proc/self/maps line that contains `addr`; only used to explain a failure. */
static void log_maps_line(uintptr_t addr) {
    int fd = (int)syscall(__NR_openat, AT_FDCWD, "/proc/self/maps", O_RDONLY | O_CLOEXEC);
    if (fd < 0) { logf_("camfov: no maps: %s", strerror(errno)); return; }
    char buf[8192];
    size_t got = 0;
    while (got < sizeof buf - 1) {
        ssize_t r = read(fd, buf + got, sizeof buf - 1 - got);
        if (r <= 0) break;
        got += (size_t)r;
    }
    close(fd);
    buf[got] = 0;
    for (char *line = buf; line && *line;) {
        char *nl = strchr(line, '\n');
        if (nl) *nl = 0;
        unsigned long lo = 0, hi = 0;
        if (sscanf(line, "%lx-%lx", &lo, &hi) == 2 && addr >= lo && addr < hi) {
            logf_("camfov: maps: %s", line);
            return;
        }
        line = nl ? nl + 1 : NULL;
    }
    logf_("camfov: address %#lx is not in any mapping", (unsigned long)addr);
}

/* Write through /proc/self/mem: the kernel breaks the private page through
 * FOLL_FORCE, so the mapping keeps its own protection throughout and no
 * "executable file mapping" check is involved. That matters for the text: a
 * temporary PROT_WRITE there can be granted, but turning the same page back into
 * PROT_EXEC afterwards is then refused (EACCES), which would leave the library
 * unexecutable. */
static int poke_mem(uintptr_t addr, const void *src, size_t n) {
    int fd = (int)syscall(__NR_openat, AT_FDCWD, "/proc/self/mem", O_RDWR | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t w = pwrite(fd, src, n, (off_t)addr);
    int err = errno;
    close(fd);
    if (w != (ssize_t)n) { errno = err; return -1; }
    __builtin___clear_cache((char *)addr, (char *)(addr + n));
    return 0;
}

/* Replace `n` bytes at `addr`, which lives in a mapping protected `prot`. Every
 * library mapping is private, so a temporary writable window needs no exec
 * permission and no relabel: FILE__READ on the library is enough. */
static int poke(uintptr_t addr, const void *src, size_t n, int prot) {
    if (poke_mem(addr, src, n) == 0) return 0;
    logf_("camfov: /proc/self/mem write at %#lx: %s, trying mprotect", (unsigned long)addr, strerror(errno));
    long pg = page_size();
    uintptr_t start = addr & ~(uintptr_t)(pg - 1);
    uintptr_t end = (addr + n + (uintptr_t)pg - 1) & ~(uintptr_t)(pg - 1);
    if (mprotect((void *)start, (size_t)(end - start), PROT_READ | PROT_WRITE) < 0) {
        logf_("camfov: mprotect(rw) %#lx+%zu (page %ld): %s", (unsigned long)start,
              (size_t)(end - start), pg, strerror(errno));
        log_maps_line(addr);
        return -1;
    }
    memcpy((void *)addr, src, n);
    __builtin___clear_cache((char *)addr, (char *)(addr + n));
    if (mprotect((void *)start, (size_t)(end - start), prot) < 0) {
        logf_("camfov: mprotect(%d) %#lx+%zu: %s", prot, (unsigned long)start,
              (size_t)(end - start), strerror(errno));
        return -1;
    }
    return 0;
}

struct find_ctx { uintptr_t base; };

static int find_lib(struct dl_phdr_info *info, size_t size, void *data) {
    (void)size;
    struct find_ctx *c = data;
    const char *name = info->dlpi_name;
    if (!name || !*name) return 0;
    size_t n = strlen(name), want = strlen(SENSOR_LIB);
    if (n < want || strcmp(name + n - want, SENSOR_LIB)) return 0;
    c->base = (uintptr_t)info->dlpi_addr;
    return 1;
}

/* movz w<rd>, #imm */
static uint32_t movz(unsigned rd, uint16_t imm) {
    return 0x52800000u | ((uint32_t)imm << 5) | rd;
}

static int patch_sensor_lib(void) {
    struct find_ctx c = {0};
    dl_iterate_phdr(find_lib, &c);
    if (!c.base) { logf_("camfov: %s is loaded but not in the module list", SENSOR_LIB); return -1; }

    const uint32_t *rw = (const uint32_t *)(c.base + RX_WIDTH_AT);
    const uint32_t *rh = (const uint32_t *)(c.base + RX_HEIGHT_AT);
    if (*rw != RX_WIDTH_OP || *rh != RX_HEIGHT_OP) {
        logf_("camfov: receiver code at %#x/%#x is %#010x/%#010x, expected %#010x/%#010x: not patching",
              RX_WIDTH_AT, RX_HEIGHT_AT, *rw, *rh, RX_WIDTH_OP, RX_HEIGHT_OP);
        return -1;
    }
    /* Every table word is checked before anything is written: a mode table that is
     * not the one these offsets came from means the whole set is suspect. */
    for (unsigned i = 0; i < g_geom->n; i++) {
        const struct mode_word *m = &g_geom->words[i];
        const uint16_t *at = (const uint16_t *)(c.base + m->vaddr);
        if (at[0] != m->reg || at[1] != m->stock) {
            logf_("camfov: mode table %#06x at %#x reads %#06x/%#06x, expected %#06x/%#06x: not patching",
                  m->reg, m->vaddr, at[0], at[1], m->reg, m->stock);
            return -1;
        }
    }

    uint32_t wop = movz(8, (uint16_t)g_geom->w), hop = movz(9, (uint16_t)g_geom->h);
    if (poke(c.base + RX_WIDTH_AT, &wop, sizeof wop, PROT_READ | PROT_EXEC) < 0 ||
        poke(c.base + RX_HEIGHT_AT, &hop, sizeof hop, PROT_READ | PROT_EXEC) < 0) {
        logf_("camfov: cannot write the receiver instructions: %s", strerror(errno));
        return -1;
    }
    /* Frame timing: llp (only when the readout needs a longer line than the driver's)
     * and fll, so that the frame is longer than the readout. */
    struct { uint32_t at, op, want; uint16_t value; } timing[] = {
        {LLP_AT, LLP_OP, movz(8, g_geom->llp), g_geom->llp},
        {FLL_AT, FLL_OP, movz(8, g_geom->fll), g_geom->fll},
        {RX_FPS_AT, RX_FPS_OP, 0x52800008u | (RX_FPS_MILLI << 5), g_geom->llp ? RX_FPS_MILLI : 0},
    };
    for (unsigned i = 0; g_timing && i < sizeof timing / sizeof timing[0]; i++) {
        if (!timing[i].value) continue;
        const uint32_t *at = (const uint32_t *)(c.base + timing[i].at);
        if (*at != timing[i].op) {
            logf_("camfov: timing code at %#x is %#010x, expected %#010x: not patching it",
                  timing[i].at, *at, timing[i].op);
            continue;
        }
        if (poke(c.base + timing[i].at, &timing[i].want, sizeof timing[i].want, PROT_READ | PROT_EXEC) < 0) {
            logf_("camfov: cannot write the timing code at %#x: %s", timing[i].at, strerror(errno));
            return -1;
        }
    }
    for (unsigned i = 0; i < g_geom->n; i++) {
        const struct mode_word *m = &g_geom->words[i];
        if (poke(c.base + m->vaddr + 2, (const void *)&m->wide, sizeof m->wide, PROT_READ) < 0) {
            logf_("camfov: cannot write mode table %#06x: %s", m->reg, strerror(errno));
            return -1;
        }
    }
    logf_("camfov: %s patched: receiver and mode table %s (%ux%u), llp %u, fll %u", SENSOR_LIB,
          g_geom->name, g_geom->w, g_geom->h, g_geom->llp, g_geom->fll);
    return 0;
}

/* The sensor library may already be mapped when ensure_init() first runs (a
 * dependency's constructor can dlopen it before ours runs); patch it then. */
static void patch_if_loaded(void) {
    if (!g_on || g_patched) return;
    struct find_ctx c = {0};
    dl_iterate_phdr(find_lib, &c);
    if (!c.base) return;
    g_patched = 1;
    if (patch_sensor_lib() < 0) g_patched = 0;
}

/* ---- the stream-group configs ------------------------------------------ */

/* The RAW stream line the ISP takes its buffer geometry from, and the frame-rate
 * tokens. The sensor keeps DJI's pixel clock, so a 1444-line window can only run at
 * ~30 fps: a frame-rate request of 59.94 makes the driver write a VTS smaller than the
 * frame (1134 lines for 1444 active), and a sensor whose frame length is shorter than
 * its readout streams lines without a frame boundary - which the receiver reports as
 * REDUNDANT_LINE_ERR ("the height of image is larger than expected"). 29.97 gives a
 * VTS of ~2270, and the whole pipeline then paces itself at the sensor's frame rate. */
static const char RES_STOCK[] = "res = 1920, 814";
static const char RES_LV[]     = "res = 1280, 720";

static void rewrite_line(char *out, size_t *o, const char *line, size_t len, size_t lead, size_t body, int lv) {
    const char *p = line + lead;
    char buf[48];
    int n = -1;
    if (body == sizeof RES_STOCK - 1 && !memcmp(p, RES_STOCK, sizeof RES_STOCK - 1))
        n = snprintf(buf, sizeof buf, "res = %u, %u", g_geom->w, g_geom->h);
    else if (lv && g_lvh && body == sizeof RES_LV - 1 && !memcmp(p, RES_LV, sizeof RES_LV - 1))
        n = snprintf(buf, sizeof buf, "res = 1280, %d", g_lvh);
    memcpy(out + *o, line, lead);
    *o += lead;
    if (n > 0) {
        memcpy(out + *o, buf, (size_t)n);
        *o += (size_t)n;
    } else {
        memcpy(out + *o, p, body);
        *o += body;
    }
    if (body + lead < len) out[(*o)++] = line[len - 1];   /* the \r, if any */
}
static const char FPS_STOCK[] = "DCAM_FPS_5994";
static const char FPS_WIDE[]  = "DCAM_FPS_2997";

static int is_stream_group(const char *path) {
    static const char dir[] = "/stream_group/", tail[] = "_hi556.conf";
    size_t len = strlen(path);
    if (len < sizeof dir - 1 + sizeof tail - 1) return 0;
    if (strcmp(path + len - (sizeof tail - 1), tail)) return 0;
    return strstr(path, dir) != NULL;
}

/* `path` with every RAW `res` line at the wide geometry. Returns a NUL-terminated
 * buffer (malloc'ed) and its length, or NULL when the file cannot be read. */
static char *wide_text(const char *path, size_t *out_len) {
    int fd = (int)syscall(__NR_openat, AT_FDCWD, path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return NULL;
    struct stat st;
    if (fstat(fd, &st) < 0 || st.st_size <= 0 || st.st_size > (1 << 20)) { close(fd); return NULL; }
    char *in = malloc((size_t)st.st_size + 1);
    if (!in) { close(fd); return NULL; }
    size_t got = 0;
    while (got < (size_t)st.st_size) {
        ssize_t r = read(fd, in + got, (size_t)st.st_size - got);
        if (r <= 0) break;
        got += (size_t)r;
    }
    close(fd);
    in[got] = 0;

    /* A rewritten line grows by a few bytes at most; a quarter of the file is plenty. */
    char *out = malloc(got + got / 4 + 64);
    if (!out) { free(in); return NULL; }
    size_t o = 0;
    int lv_section = 0;                    /* inside a liveview/reprocess YUV section */
    for (size_t i = 0; i < got;) {
        size_t end = i;
        while (end < got && in[end] != '\n') end++;
        size_t len = end - i, lead = 0;
        while (lead < len && (in[i + lead] == ' ' || in[i + lead] == '\t')) lead++;
        size_t body = len - lead;
        if (body > 2 && in[i + lead] == '[') {
            lv_section = strstr(in + i + lead, "reprocess_lv") ? 1 : 0;
        }
        rewrite_line(out, &o, in + i, len, lead, body, lv_section);
        if (end < got) out[o++] = '\n';
        i = end + 1;
    }
    free(in);
    out[o] = 0;
    /* Same length, so this can be done in the finished buffer. Only when the sensor really
     * runs at half rate, otherwise the pipeline would pace a 59.94 fps stream at 29.97. */
    if (g_geom->llp) {
        for (char *p = out; (size_t)(p - out) + sizeof FPS_STOCK - 1 <= o; p++) {
            if (!memcmp(p, FPS_STOCK, sizeof FPS_STOCK - 1)) memcpy(p, FPS_WIDE, sizeof FPS_WIDE - 1);
        }
    }
    *out_len = o;
    return out;
}

/* An anonymous file holding the rewritten config; the caller owns the fd. */
static int memfd_of(const char *data, size_t len) {
    int fd = (int)syscall(__NR_memfd_create, "camfov", 0x0001 /* MFD_CLOEXEC */);
    if (fd < 0) return -1;
    size_t put = 0;
    while (put < len) {
        ssize_t w = write(fd, data + put, len - put);
        if (w <= 0) { close(fd); return -1; }
        put += (size_t)w;
    }
    /* Rewind: the reader gets the fd as it is, and an fd at EOF reads as an empty
     * config (which the stream-group parser asserts on). */
    if (lseek(fd, 0, SEEK_SET) != 0) { close(fd); return -1; }
    return fd;
}

/* Shared by the three file hooks: the rewritten config's fd for `path`, or -1. */
static int serve_config(const char *path) {
    if (!g_on || !path) return -1;
    size_t len = 0;
    char *text = NULL;
    if (g_res && is_stream_group(path)) text = wide_text(path, &len);
    if (!text && is_camera_conf(path)) text = fov_text_of(path, &len);
    if (!text) return -1;
    int fd = memfd_of(text, len);
    free(text);
    if (fd >= 0) {
        if (is_camera_conf(path)) logf_("camfov: served %s with fov_ctrl %02x", path, g_fov);
        else logf_("camfov: served %s at %ux%u", path, g_geom->w, g_geom->h);
    }
    return fd;
}

/* ---- interposed libc functions ----------------------------------------- */

__attribute__((visibility("default"))) FILE *fopen(const char *path, const char *mode);
__attribute__((visibility("default"))) FILE *fopen(const char *path, const char *mode) {
    ensure_init();
    static FILE *(*real)(const char *, const char *);
    int fd = serve_config(path);
    if (fd >= 0) {
        FILE *f = fdopen(fd, mode);
        if (f) return f;
        close(fd);
    }
    if (!real) real = dlsym(RTLD_NEXT, "fopen");
    return real ? real(path, mode) : NULL;
}

__attribute__((visibility("default"))) int openat(int dirfd, const char *path, int flags, ...);
__attribute__((visibility("default"))) int openat(int dirfd, const char *path, int flags, ...) {
    ensure_init();
    static int (*real)(int, const char *, int, ...);
    mode_t mode = 0;
    if (flags & O_CREAT) {
        va_list ap;
        va_start(ap, flags);
        mode = (mode_t)va_arg(ap, int);
        va_end(ap);
    }
    if (dirfd == AT_FDCWD && (flags & O_ACCMODE) == O_RDONLY) {
        int fd = serve_config(path);
        if (fd >= 0) return fd;
    }
    if (!real) real = dlsym(RTLD_NEXT, "openat");
    return real ? real(dirfd, path, flags, mode) : -1;
}

__attribute__((visibility("default"))) int open(const char *path, int flags, ...);
__attribute__((visibility("default"))) int open(const char *path, int flags, ...) {
    mode_t mode = 0;
    if (flags & O_CREAT) {
        va_list ap;
        va_start(ap, flags);
        mode = (mode_t)va_arg(ap, int);
        va_end(ap);
    }
    return openat(AT_FDCWD, path, flags, (int)mode);
}

/* bionic's fortify entry point: the camera libraries import this one. */
__attribute__((visibility("default"))) int __open_2(const char *path, int flags);
__attribute__((visibility("default"))) int __open_2(const char *path, int flags) {
    ensure_init();
    static int (*real)(const char *, int);
    int fd = serve_config(path);
    if (fd >= 0) return fd;
    if (!real) real = dlsym(RTLD_NEXT, "__open_2");
    return real ? real(path, flags) : -1;
}

/* ---- the camera-info plugin's port tables ------------------------------ */

/* The VI's per-stream format comes from these tables, not (only) from the stream
 * group's `res`: with the sensor and the receiver on 2592 x 1444 the VI still takes
 * one frame and then nothing (vdev<bout0> poll timeouts), which is what a 1920-wide
 * port table against a 2592-wide frame looks like. Offsets are for this build; the
 * pre-patch value is checked, so another build is left alone. */
#define CAMINFO_LIB "libdcam_cam_info_e3t_zv902.so"
#define PORT_W 0xe2u
#define PORT_H 0xe4u
static const struct { const char *name; uint32_t vaddr; } HI556_PORTS[] = {
    {"left_still_16x9_liveview", 0x20e98u},
    {"left_single_still_16x9_liveview", 0x21528u},
    {"right_still_16x9_liveview", 0x21bb8u},
    {"left_still_1920x1080", 0x20178u},
    {"right_still_1920x1080", 0x20808u},
    {"left_recording_1080p_p60", 0x22248u},
    {"right_recording_1080p_p60", 0x228d8u},
};

struct base_ctx { const char *suffix; uintptr_t base; };

static int find_suffix(struct dl_phdr_info *info, size_t size, void *data) {
    (void)size;
    struct base_ctx *c = data;
    const char *name = info->dlpi_name;
    if (!name || !*name) return 0;
    size_t n = strlen(name), want = strlen(c->suffix);
    if (n < want || strcmp(name + n - want, c->suffix)) return 0;
    c->base = (uintptr_t)info->dlpi_addr;
    return 1;
}

static void patch_port_info(void) {
    struct base_ctx c = {CAMINFO_LIB, 0};
    dl_iterate_phdr(find_suffix, &c);
    if (!c.base) return;                                   /* not loaded (yet) */
    unsigned done = 0, skipped = 0;
    for (unsigned i = 0; i < sizeof HI556_PORTS / sizeof HI556_PORTS[0]; i++) {
        uint16_t *at = (uint16_t *)(c.base + HI556_PORTS[i].vaddr);
        if (at[PORT_W / 2] != 1920 || at[PORT_H / 2] != 814) { skipped++; continue; }
        uint16_t w = (uint16_t)g_geom->w, h = (uint16_t)g_geom->h;
        if (poke_mem((uintptr_t)&at[PORT_W / 2], &w, sizeof w) < 0 ||
            poke_mem((uintptr_t)&at[PORT_H / 2], &h, sizeof h) < 0) {
            logf_("camfov: cannot write port table %s: %s", HI556_PORTS[i].name, strerror(errno));
            skipped++;
            continue;
        }
        done++;
    }
    logf_("camfov: %s: %u port table(s) at %ux%u, %u left as they were", CAMINFO_LIB, done,
          g_geom->w, g_geom->h, skipped);
}

static void after_load(const char *name) {
    if (!g_on) return;
    if (!name) { logf_("camfov: dlopen(NULL)"); return; }
    if (strstr(name, "sensor") || strstr(name, "cam_info")) logf_("camfov: load %s", name);
    size_t n = strlen(name);
    if (!g_patched) {
        size_t want = strlen(SENSOR_LIB);
        if (n >= want && !strcmp(name + n - want, SENSOR_LIB)) {
            g_patched = 1;
            if (patch_sensor_lib() < 0) g_patched = 0;   /* let a later dlopen try again */
            return;
        }
    }
    if (!g_ports) return;
    size_t want = strlen(CAMINFO_LIB);
    if (n >= want && !strcmp(name + n - want, CAMINFO_LIB)) patch_port_info();
}

__attribute__((visibility("default"))) void *dlopen(const char *name, int flags);
__attribute__((visibility("default"))) void *dlopen(const char *name, int flags) {
    ensure_init();
    static void *(*real)(const char *, int);
    if (!real) real = dlsym(RTLD_NEXT, "dlopen");
    void *h = real ? real(name, flags) : NULL;
    if (h) after_load(name);
    return h;
}

/* Same for the bionic-specific entry point (the caller may use either). */
__attribute__((visibility("default"))) void *android_dlopen_ext(const char *name, int flags, const void *info);
__attribute__((visibility("default"))) void *android_dlopen_ext(const char *name, int flags, const void *info) {
    ensure_init();
    static void *(*real)(const char *, int, const void *);
    if (!real) real = dlsym(RTLD_NEXT, "android_dlopen_ext");
    void *h = real ? real(name, flags, info) : NULL;
    if (h) after_load(name);
    return h;
}
