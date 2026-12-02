/*
 * realview_wide — the preload half in dji_glasses: start the mod's program.
 *
 * The program (main.c) applies the `mode` setting and keeps it applied. It is
 * started here when the UI starts with a wide mode set, and whenever the setting
 * changes (it is "live": no UI reload). Starting it again is always safe: the new
 * instance takes over from the running one.
 *
 * This library also carries camera.c and display.c, for the injection into the
 * camera and the media server; nothing of them runs in the UI.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "tg.h"
#include "tg_contract.h"

TG_MOD("realview_wide");

static const tg_host *H;

static void start_program(void) {
    char files[256], run[256], data[256], cfg[256], exe[300];
    if (H->path(TG_PATH_KIND_FILES, NULL, files, sizeof files) < 0 || H->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) < 0 ||
        H->path(TG_PATH_KIND_DATA, NULL, data, sizeof data) < 0 || H->path(TG_PATH_KIND_CONFIG, NULL, cfg, sizeof cfg) < 0)
        return;
    snprintf(exe, sizeof exe, "%s/bin/realview_wide", files);

    /* our environment minus LD_PRELOAD and TG_*, plus the program's TG_* (as core.menu does) */
    extern char **environ;
    int n = 0;
    while (environ[n]) n++;
    char **envp = calloc((size_t)n + 6, sizeof *envp);
    if (!envp) return;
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
    char *argv[] = {exe, NULL};

    pid_t pid = fork();
    if (pid == 0) {
        /* double fork: not our child, own session; only exec-safe calls */
        if (fork() != 0) _exit(0);
        setsid();
        int nul = open("/dev/null", O_RDWR);
        if (nul >= 0) { dup2(nul, 0); dup2(nul, 1); dup2(nul, 2); }
        execve(exe, argv, envp);
        _exit(127);
    }
    if (pid > 0) waitpid(pid, NULL, 0);
    else TG_LOG(H, TG_ERROR, "fork: %s", strerror(errno));
    free(envp);
}

/* Enforcing: reading the mode is denied, which is the answer too. */
static int permissive(void) {
    char b[4] = {0};
    int fd = open("/sys/fs/selinux/enforce", O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    ssize_t n = read(fd, b, sizeof b - 1);
    close(fd);
    return n > 0 && b[0] == '0';
}

static void apply(int changed) {
    char mode[16] = "stock";
    H->cfg_get(NULL, "mode", mode, sizeof mode);
    int wide = strcmp(mode, "stock") != 0;
    if (!wide && !changed) return;                 /* stock at start: nothing to undo */
    if (wide && !permissive())
        TG_LOG(H, TG_WARN, "mode %s needs SELinux permissive (tg start --permissive); Real View stays stock", mode);
    TG_LOG(H, TG_INFO, "mode %s", mode);
    start_program();
}

__attribute__((visibility("default"))) int tg_mod_init(const tg_host *host) {
    H = host;
    apply(0);
    return 0;
}

__attribute__((visibility("default"))) void tg_mod_changed(int what) {
    if (H && what == TG_CHANGED_CONFIG) apply(1);
}
