/*
 * realview_wide — the preload half in dji_glasses: start the mod's program.
 *
 * The program (main.c) applies the settings and keeps them applied. It is started here when
 * the UI starts with anything but stock set, and whenever a setting changes (they are "live":
 * no UI reload; under an open Real View the change waits), with the settings as read here and
 * when they were read (CLOCK_BOOTTIME ms). Starting it again is always safe: the newest request
 * takes over from the running one, an older one that arrives late is ignored.
 *
 * This library also carries camera.c and display.c, for the injection into the
 * camera and the media server; nothing of them runs in the UI.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "tg.h"
#include "tg_contract.h"
#include "tg_realview_wide_contract.h"

TG_MOD("realview_wide");

static const tg_host *H;

/* ---- the program ---------------------------------------------------------------------------- */

/* 0 once the program runs, -1 if it could not be started. */
static int start_program(const char *mode, const char *stamp, const char *pip) {
    char files[256], run[256], data[256], cfg[256], exe[300];
    if (H->path(TG_PATH_KIND_FILES, NULL, files, sizeof files) < 0 || H->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) < 0 ||
        H->path(TG_PATH_KIND_DATA, NULL, data, sizeof data) < 0 || H->path(TG_PATH_KIND_CONFIG, NULL, cfg, sizeof cfg) < 0) {
        TG_LOG(H, TG_ERROR, "no paths for the program");
        return -1;
    }
    snprintf(exe, sizeof exe, "%s/bin/realview_wide", files);

    /* our environment minus LD_PRELOAD and TG_*, plus the program's TG_* (as core.menu does) */
    extern char **environ;
    int n = 0;
    while (environ[n]) n++;
    char **envp = calloc((size_t)n + 6, sizeof *envp);
    if (!envp) return -1;
    int k = 0;
    for (int i = 0; i < n; i++)
        if (strncmp(environ[i], "LD_PRELOAD=", 11) && strncmp(environ[i], "TG_", 3)) envp[k++] = environ[i];
    char e_mod[64], e_run[300], e_data[300], e_cfg[300], e_root[300];
    snprintf(e_mod, sizeof e_mod, "TG_MOD_ID=%s", H->mod_id);
    snprintf(e_run, sizeof e_run, "TG_RUN_DIR=%s", run);
    snprintf(e_data, sizeof e_data, "TG_DATA_DIR=%s", data);
    snprintf(e_cfg, sizeof e_cfg, "TG_CONFIG_FILE=%s", cfg);
    snprintf(e_root, sizeof e_root, "TG_RUN_ROOT=%s", TG_PATH_RUN);
    envp[k++] = e_mod;
    envp[k++] = e_run;
    envp[k++] = e_data;
    envp[k++] = e_cfg;
    envp[k++] = e_root;
    char *argv[] = {exe, (char *)mode, (char *)stamp, (char *)pip, NULL};

    /* The children report a failed fork or exec through the pipe; a successful exec closes it
     * (close-on-exec), so an empty read means the program runs. */
    int sp[2];
    if (pipe2(sp, O_CLOEXEC) < 0) {
        TG_LOG(H, TG_ERROR, "pipe: %s", strerror(errno));
        free(envp);
        return -1;
    }
    int fds = (int)sysconf(_SC_OPEN_MAX);
    pid_t pid = fork();
    if (pid == 0) {
        /* double fork: not our child, own session; only exec-safe calls */
        close(sp[0]);
        pid_t g = fork();
        int e;
        if (g > 0) _exit(0);
        if (g == 0) {
            setsid();
            int nul = open("/dev/null", O_RDWR);
            if (nul >= 0) { dup2(nul, 0); dup2(nul, 1); dup2(nul, 2); }
            /* the UI's input devices, GPIOs and I2C buses are not ours to keep open */
            for (int fd = 3; fd < fds; fd++)
                if (fd != sp[1]) close(fd);
            execve(exe, argv, envp);
        }
        e = errno;
        (void)!write(sp[1], &e, sizeof e);
        _exit(127);
    }
    close(sp[1]);
    int rc = -1;
    if (pid > 0) {
        waitpid(pid, NULL, 0);
        int e = 0;
        ssize_t r;
        while ((r = read(sp[0], &e, sizeof e)) < 0 && errno == EINTR) {}
        if (r == (ssize_t)sizeof e) TG_LOG(H, TG_ERROR, "cannot start %s: %s", exe, strerror(e));
        else rc = 0;
    } else {
        TG_LOG(H, TG_ERROR, "fork: %s", strerror(errno));
    }
    close(sp[0]);
    free(envp);
    return rc;
}

/* -1 only when the program was needed and could not be started. */
static int apply(int changed) {
    char mode[16] = "stock", pip[16] = "cameras", stamp[24];
    H->cfg_get(NULL, "mode", mode, sizeof mode);
    H->cfg_get(NULL, "pip", pip, sizeof pip);
    struct timespec t;
    clock_gettime(CLOCK_BOOTTIME, &t);
    snprintf(stamp, sizeof stamp, "%lld", (long long)t.tv_sec * 1000 + t.tv_nsec / 1000000);
    if (!strcmp(mode, "stock") && strcmp(pip, "drone") && !changed) return 0;   /* stock at start: nothing to undo */
    TG_LOG(H, TG_INFO, "mode %s, %s fill the PiP view", mode, pip);
    return start_program(mode, stamp, pip);
}

/* DJI's media server crashes when the camera restarts under an open Real View (it keeps buffers
 * of the camera that is gone): a change waits until the view closes. The program may still be
 * about to restart the camera when the view opens: a file tells it. */
static atomic_bool g_waiting, g_open;
static char g_view_file[300];

static void set_open(bool on) {
    if (atomic_exchange(&g_open, on) == on || !g_view_file[0]) return;
    if (!on) {
        unlink(g_view_file);
        return;
    }
    int fd = open(g_view_file, O_WRONLY | O_CREAT | O_CLOEXEC, 0644);
    if (fd >= 0) close(fd);
    else TG_LOG(H, TG_WARN, "%s: %s", g_view_file, strerror(errno));
}

static void apply_waiting(void) {
    if (atomic_exchange(&g_waiting, false)) apply(1);
}

#define STATE_ON 1
#define RESULT_SWITCHING 2

/* VstManager::pushVstStateToEW(state, result): what Real View is now, on every change. */
__attribute__((visibility("default")))
long _ZN10VstManager16pushVstStateToEWE20LIVEVIEW_VST_STATE_t19VST_SWITCH_RESULT_E(
    void *self, int state, int result) {
    static long (*real)(void *, int, int);
    if (!real) real = (long (*)(void *, int, int))dlsym(RTLD_NEXT, __func__);
    bool on = state == STATE_ON || result == RESULT_SWITCHING;
    if (on) set_open(true);
    long rc = real ? real(self, state, result) : 0;
    if (!on) {
        set_open(false);
        apply_waiting();
    }
    return rc;
}

/* A start that fails here fails the init: the session's health shows it, and the loader then
 * passes this UI no setting changes. On a setting change a failure is only logged. */
__attribute__((visibility("default"))) int tg_mod_init(const tg_host *host) {
    H = host;
    char run[256];
    if (H->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) >= 0) {
        snprintf(g_view_file, sizeof g_view_file, "%s/%s", run, TG_REALVIEW_WIDE_VIEW_FILE);
        unlink(g_view_file);                            /* a UI that ended with the view open */
    }
    return apply(0);
}

__attribute__((visibility("default"))) void tg_mod_changed(int what) {
    if (!H || !(what & TG_CHANGED_CONFIG)) return;
    atomic_store(&g_waiting, true);
    if (atomic_load(&g_open)) TG_LOG(H, TG_INFO, "Real View is open: the change waits until it closes");
    else apply_waiting();
}
