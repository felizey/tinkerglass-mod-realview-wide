/*
 * camfov — wider front-camera view: the mod's program (More → Wide front view).
 *
 * The camera service fixes the MIPI receiver geometry about a second after it
 * starts and cannot be reprogrammed afterwards, so the wide view needs the
 * service to start with camfov.so already in it. This program therefore takes
 * the camera over instead of patching a running one:
 *
 *   1. stop the stock service (`ctl.stop dji_camera3`, what DJI's own scripts do
 *      when they need the camera out of the way) and wait for it to exit;
 *   2. exec /system/bin/dji_camera3 itself, with the stock command line and
 *      camfov.so first in LD_PRELOAD, so the patch is in place before the sensor
 *      probe and before the first stream;
 *   3. restart it (bounded) if it dies, and stop/start it with
 *      dji.camera_service, exactly as init does for the stock service;
 *   4. on SIGTERM (or when the stock UI that started us is gone) put the stock
 *      service back, so nothing of ours outlives the mod.
 *
 * Nothing is written anywhere: the patches live in the camera process's memory.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/system_properties.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define CAMERA_BIN      "/system/bin/dji_camera3"
#define CAMERA_SERVICE  "dji_camera3"
#define STOCK_UI        "dji_glasses"
/* The patch addresses in camfov.c belong to this build; anything else stays stock. */
#define BUILD_TESTED    "10.00.67.17"
/* The stock start script's arguments (start_dji_camera.sh on /system). */
#define ARGS_P           "buf_size=10240,exec_obj_count=128,dump_dir=/blackbox/camera/log/perf_trace"

struct geometry { const char *name; int w, h; };
static const struct geometry GEOMETRIES[] = {
    {"stock", 1920, 814},        /* sensor untouched: only the stream configs change */
    {"1920x814", 1920, 814},     /* the same window with crop_fhd_enable cleared */     /* stock window, crop_fhd_enable cleared: the one-change A/B */
    {"1920x1080", 1920, 1080},   /* stock width and stock 59.94 fps timing; the 16:9 crop is the full width */
    {"1920x1080-nocrop", 1920, 1080}, /* the same frame with crop_fhd_enable cleared */
    {"2592x1444", 2592, 1444},   /* full sensor width, 16:9 at the stock pixel rate (~30 fps) */
    {"1920x1444", 1920, 1444},   /* diagnostic: stock width, taller window */
};

static char g_run_dir[256], g_log[300], g_lib[300], g_cfg[256];
static volatile sig_atomic_t g_stop;
static pid_t g_child;

static const char *cfg_str(const char *key, const char *dflt);

static void logf_(const char *fmt, ...) {
    char line[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof line - 2, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof line - 2) n = (int)sizeof line - 2;
    line[n++] = '\n';
    int fd = open(g_log, O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) return;
    ssize_t w = write(fd, line, (size_t)n);
    (void)w;
    close(fd);
}

static void on_signal(int sig) {
    (void)sig;
    g_stop = 1;
}

static void sleep_ms(long ms) {
    struct timespec ts = {ms / 1000, (ms % 1000) * 1000000L};
    nanosleep(&ts, NULL);
}

static long now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000L + ts.tv_nsec / 1000000L;
}

static void prop_set(const char *key, const char *value) {
    if (__system_property_set(key, value) != 0)
        logf_("setprop %s %s failed: %s", key, value, strerror(errno));
}

/* "0"/"1" of a property; -1 when unset. */
static int prop_flag(const char *key) {
    char v[PROP_VALUE_MAX] = {0};
    if (__system_property_get(key, v) <= 0) return -1;
    return atoi(v) ? 1 : 0;
}

/* pid of a process whose argv[0] basename is exactly `name`, 0 if none (or not
 * readable: our own domain's processes are). */
static pid_t find_process(const char *name) {
    DIR *d = opendir("/proc");
    if (!d) return 0;
    struct dirent *e;
    pid_t found = 0;
    while ((e = readdir(d))) {
        if (e->d_name[0] < '0' || e->d_name[0] > '9') continue;
        char p[64], buf[256];
        snprintf(p, sizeof p, "/proc/%s/cmdline", e->d_name);
        int fd = open(p, O_RDONLY | O_CLOEXEC);
        if (fd < 0) continue;
        ssize_t n = read(fd, buf, sizeof buf - 1);
        close(fd);
        if (n <= 0) continue;
        buf[n] = 0;
        const char *b = strrchr(buf, '/');
        b = b ? b + 1 : buf;
        if (!strcmp(b, name)) { found = (pid_t)atoi(e->d_name); break; }
    }
    closedir(d);
    return found;
}

static int wait_gone(const char *name, long ms) {
    long end = now_ms() + ms;
    while (now_ms() < end) {
        if (!find_process(name)) return 0;
        sleep_ms(50);
    }
    return find_process(name) ? -1 : 0;
}

/* The camera, with our library in it. Never returns in the child. */
static pid_t start_camera(const char *name, int w, int h) {
    pid_t pid = fork();
    if (pid != 0) return pid;
    char preload[420], log[320], sw[16], sh[16];
    snprintf(preload, sizeof preload, "%s:libdcam_hook.so", g_lib);   /* same hook lib as the stock script */
    snprintf(log, sizeof log, "%s/patched.log", g_run_dir);
    snprintf(sw, sizeof sw, "%d", w);
    snprintf(sh, sizeof sh, "%d", h);
    setenv("LD_PRELOAD", preload, 1);
    setenv("CAMFOV_GEOM", name, 1);
    setenv("CAMFOV_W", sw, 1);
    setenv("CAMFOV_H", sh, 1);
    setenv("CAMFOV_LOG", log, 1);
    setenv("CAMFOV_RES", cfg_str("serve_configs", "1"), 1);
    setenv("CAMFOV_TIMING", cfg_str("patch_timing", "1"), 1);
    setenv("CAMFOV_PORTS", cfg_str("patch_port_info", "0"), 1);
    setenv("CAMFOV_LVH", cfg_str("liveview_height", "0"), 1);
    setenv("CAMFOV_FOV", cfg_str("fov_ctrl", "-1"), 1);
    if (access("/data/enable_malloc_debug.txt", F_OK) == 0) {
        char *argv[] = { CAMERA_BIN, "-d", "cs", "-m", "coroutine", "-g", "-s", "3", NULL };
        execv(CAMERA_BIN, argv);
    } else {
        char *argv[] = { CAMERA_BIN, "-d", "cs", "-m", "coroutine", "-g", "-p", ARGS_P, NULL };
        execv(CAMERA_BIN, argv);
    }
    fprintf(stderr, "exec %s: %s\n", CAMERA_BIN, strerror(errno));
    _exit(127);
}

/* Stop the stock service and wait for it to let go of the sensor. DJI's own
 * scripts do the same (setprop dji.camera_service 0) when they want the camera
 * out of the way; `ctl.stop` is the same operation without the property. */
static void take_over_camera(void) {
    prop_set("ctl.stop", CAMERA_SERVICE);
    if (wait_gone("dji_camera3", 2000) < 0) logf_("camfov: the stock camera did not exit in 2 s");
}

/* Stop the child the way init would, and reap it. */
static void stop_camera(void) {
    if (g_child <= 0) return;
    kill(g_child, SIGTERM);
    for (int i = 0; i < 40; i++) {
        if (waitpid(g_child, NULL, WNOHANG) == g_child) { g_child = 0; return; }
        sleep_ms(50);
    }
    kill(g_child, SIGKILL);
    waitpid(g_child, NULL, 0);
    g_child = 0;
}

static void restore_stock(void) {
    stop_camera();
    if (prop_flag("dji.camera_service") != 0) prop_set("ctl.start", CAMERA_SERVICE);
}

/* $TG_CONFIG_FILE: key=value, written by the settings app. */
static char cfg_word[64];
static const char *cfg_str(const char *key, const char *dflt) {
    char buf[4096];
    int fd = open(g_cfg, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return dflt;
    ssize_t n = read(fd, buf, sizeof buf - 1);
    close(fd);
    if (n <= 0) return dflt;
    buf[n] = 0;
    size_t klen = strlen(key);
    for (char *line = buf; line && *line;) {
        char *nl = strchr(line, '\n');
        if (nl) *nl = 0;
        if (!strncmp(line, key, klen) && line[klen] == '=') {
            snprintf(cfg_word, sizeof cfg_word, "%s", line + klen + 1);   /* no tabs, see manifest.ts */
            return cfg_word;
        }
        line = nl ? nl + 1 : NULL;
    }
    return dflt;
}

/* One supervisor at a time, the newest wins: the lock is what a second start (a
 * menu tap while another instance runs) blocks on, its pid file what it signals. */
static int take_lock(void) {
    char path[300];
    snprintf(path, sizeof path, "%s/camfov.lock", g_run_dir);
    int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC, 0666);
    if (fd < 0) return -1;
    if (flock(fd, LOCK_EX | LOCK_NB) < 0) {
        char b[16] = {0};
        (void)!pread(fd, b, sizeof(b) - 1, 0);
        pid_t old = (pid_t)atoi(b);
        logf_("another camfov (pid %d) is running: asking it to exit", (int)old);
        if (old > 1) kill(old, SIGTERM);
        for (int i = 0; i < 60; i++) {
            if (flock(fd, LOCK_EX | LOCK_NB) == 0) break;
            sleep_ms(100);
        }
        if (flock(fd, LOCK_EX | LOCK_NB) < 0) { close(fd); return -1; }
    }
    char b[16];
    int n = snprintf(b, sizeof b, "%d\n", (int)getpid());
    if (ftruncate(fd, 0) == 0) (void)!pwrite(fd, b, (size_t)n, 0);
    return fd;
}

static void usage(const char *a0) {
    fprintf(stderr,
            "usage: %s [-g <WxH>] [-n]\n"
            "  -g WxH   geometry (default: the mod setting, else 1920x1080)\n"
            "  -n       print what would be done, change nothing\n", a0);
}

int main(int argc, char **argv) {
    const char *run = getenv("TG_RUN_DIR"), *cfg = getenv("TG_CONFIG_FILE");
    if (!run || !*run) { fprintf(stderr, "camfov: TG_RUN_DIR is not set\n"); return 2; }
    snprintf(g_run_dir, sizeof g_run_dir, "%s", run);
    snprintf(g_cfg, sizeof g_cfg, "%s", cfg ? cfg : "");
    snprintf(g_log, sizeof g_log, "%s/camfov.log", g_run_dir);

    int dry = 0;
    char geom_arg[32] = {0};
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-n")) dry = 1;
        else if (!strcmp(argv[i], "-g") && i + 1 < argc) snprintf(geom_arg, sizeof geom_arg, "%s", argv[++i]);
        else if (!strcmp(argv[i], "-h") || !strcmp(argv[i], "--help")) { usage(argv[0]); return 0; }
        else { usage(argv[0]); return 2; }
    }

    /* Where this binary is: <mods>/camfov/bin/camfov, the library <mods>/camfov/camfov.so.
     * Deriving it from /proc/self/exe keeps RAM tries and versions apart for free. */
    char exe[256];
    ssize_t n = readlink("/proc/self/exe", exe, sizeof exe - 1);
    if (n <= 0) { fprintf(stderr, "camfov: cannot read /proc/self/exe: %s\n", strerror(errno)); return 2; }
    exe[n] = 0;
    char *slash = strrchr(exe, '/');
    if (!slash) return 2;
    *slash = 0;                                   /* .../camfov/bin */
    slash = strrchr(exe, '/');
    if (!slash) return 2;
    *slash = 0;                                   /* .../camfov */
    snprintf(g_lib, sizeof g_lib, "%s/camfov.so", exe);
    if (access(g_lib, R_OK) != 0) { logf_("camfov: %s: %s", g_lib, strerror(errno)); return 1; }

    const char *name = geom_arg[0] ? geom_arg : cfg_str("geometry", "1920x1080");
    const struct geometry *g = NULL;
    for (unsigned i = 0; i < sizeof GEOMETRIES / sizeof GEOMETRIES[0]; i++)
        if (!strcmp(GEOMETRIES[i].name, name)) { g = &GEOMETRIES[i]; break; }
    if (!g) { logf_("camfov: unknown geometry %s", name); return 2; }

    char build[PROP_VALUE_MAX] = {0};
    __system_property_get("ro.dji.build.version", build);
    if (strcmp(build, BUILD_TESTED)) {
        logf_("camfov: ro.dji.build.version is %s, the patches are for %s: refusing", build[0] ? build : "(none)", BUILD_TESTED);
        return 1;
    }

    if (dry) {
        printf("geometry %s, camera %s, preload %s\n", g->name, CAMERA_BIN, g_lib);
        return 0;
    }

    int lock = take_lock();
    if (lock < 0) { logf_("camfov: another instance holds the lock, giving up"); return 1; }
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);

    logf_("camfov: %s, taking the camera service over", g->name);

    int failures = 0;
    while (!g_stop) {
        if (prop_flag("dji.camera_service") == 0) { stop_camera(); sleep_ms(500); continue; }
        /* Also here, not just once: init starts the stock service again every time
         * dji.camera_service goes 0 -> 1 (DJI's power scripts toggle it), and we have
         * to win that race before the stock camera programmes the receiver. */
        if (!g_child) take_over_camera();
        if (g_stop) break;
        long t0 = now_ms();
        g_child = start_camera(g->name, g->w, g->h);
        if (g_child < 0) { logf_("camfov: fork failed: %s", strerror(errno)); break; }
        logf_("camfov: camera pid %d", (int)g_child);
        int suspended = 0, ticks = 0;
        while (!g_stop) {
            int st = 0;
            pid_t r = waitpid(g_child, &st, WNOHANG);
            if (r == g_child) {
                g_child = 0;
                logf_("camfov: camera exited (%s %d) after %ld ms", WIFSIGNALED(st) ? "signal" : "code",
                      WIFSIGNALED(st) ? WTERMSIG(st) : WEXITSTATUS(st), now_ms() - t0);
                break;
            }
            if (r < 0 && errno != EINTR) { g_child = 0; break; }
            /* The stock service stops and starts with this property (DJI's power scripts
             * set it to 0); follow it instead of running a camera nobody asked for. */
            if (prop_flag("dji.camera_service") == 0) { stop_camera(); suspended = 1; break; }
            /* We were started from the stock UI's menu: when it is gone (tg stop, a
             * restart of the mods) the session is over, not just the camera. */
            if (++ticks % 10 == 0 && !find_process(STOCK_UI)) {
                logf_("camfov: the stock UI is gone, ending the session");
                g_stop = 1;
                break;
            }
            sleep_ms(100);
        }
        if (g_stop) break;
        if (suspended) continue;
        /* A camera that cannot work must not be restarted forever: three deaths
         * within a minute of starting are a broken patch, not a hiccup. */
        if (now_ms() - t0 < 60000) {
            if (++failures >= 3) { logf_("camfov: the camera keeps dying, putting the stock service back"); break; }
        } else {
            failures = 0;
        }
        sleep_ms(500);
    }

    restore_stock();
    logf_("camfov: stopped, the stock camera service is back");
    close(lock);
    return 0;
}
