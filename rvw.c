/*
 * realview_wide — the preload half in dji_glasses: start the mod's program.
 *
 * The program (main.c) applies the `mode` setting and keeps it applied. It is
 * started here when the UI starts with a wide mode set, and whenever the setting
 * changes (it is "live": no UI reload). Starting it again is always safe: the new
 * instance takes over from the running one.
 *
 * Mode `off` also disables DJI's double tap: the tap reaches
 * UserInputManager::handleUserInput (libapp_util.so), which calls
 * VstManager::triggerNormalVstToggleRequest or, for the virtual liveview,
 * VirtualLvManager::triggerVirtualToggleRequestByIMU - both through the library's
 * own GOT, where this file puts a filter. A tap that would close Real View still
 * goes through.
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
#include <elf.h>
#include <errno.h>
#include <fcntl.h>
#include <link.h>
#include <pthread.h>
#include <stdint.h>
#include <sys/mman.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "tg.h"
#include "tg_contract.h"

TG_MOD("realview_wide");

static const tg_host *H;

/* ---- the double tap ----------------------------------------------------------------------- */

#define APP_UTIL "libapp_util.so"
#define SYM_VST_INSTANCE "_ZN10VstManager11getInstanceEv"
#define SYM_VST_STATE "_ZNK10VstManager11getVstStateEv"
#define SYM_VST_TOGGLE "_ZN10VstManager29triggerNormalVstToggleRequestEv"
#define SYM_VLV_TOGGLE "_ZN16VirtualLvManager32triggerVirtualToggleRequestByIMUEv"

typedef long (*member_fn)(void *self);
static member_fn real_vst_toggle, real_vlv_toggle;

static int mode_is(const char *m) {
    char mode[16] = "stock";
    H->cfg_get(NULL, "mode", mode, sizeof mode);
    return !strcmp(mode, m);
}

/* Real View is on: then the tap may close it. */
static int vst_on(void) {
    static void *(*inst)(void);
    static int (*state)(void *);
    if (!inst || !state) {
        void *h = dlopen(APP_UTIL, RTLD_NOW | RTLD_NOLOAD);
        inst = h ? (void *(*)(void))dlsym(h, SYM_VST_INSTANCE) : NULL;
        state = h ? (int (*)(void *))dlsym(h, SYM_VST_STATE) : NULL;
        if (!inst || !state) return 0;
    }
    void *v = inst();
    return v && (state(v) & 1);
}

static long tap_vst(void *self) {
    if (mode_is("off") && !vst_on()) {
        TG_LOG(H, TG_INFO, "double tap ignored (Real View is off)");
        return 0;
    }
    return real_vst_toggle(self);
}

static long tap_vlv(void *self) {
    if (mode_is("off") && !vst_on()) {
        TG_LOG(H, TG_INFO, "double tap ignored (Real View is off)");
        return 0;
    }
    return real_vlv_toggle(self);
}

/* Point libapp_util's GOT slots for the two toggles at the filters above. */
static int hook_cb(struct dl_phdr_info *info, size_t size, void *data) {
    (void)size;
    int *n = data;
    const char *name = info->dlpi_name;
    size_t len = name ? strlen(name) : 0, want = strlen(APP_UTIL);
    if (len < want || strcmp(name + len - want, APP_UTIL)) return 0;
    const ElfW(Dyn) *dyn = NULL;
    for (unsigned i = 0; i < info->dlpi_phnum; i++)
        if (info->dlpi_phdr[i].p_type == PT_DYNAMIC) dyn = (const ElfW(Dyn) *)(info->dlpi_addr + info->dlpi_phdr[i].p_vaddr);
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
    long pg = sysconf(_SC_PAGESIZE);
    for (size_t o = 0; o < pltrelsz / sizeof *jmprel; o++) {
        const char *s = strtab + symtab[ELF64_R_SYM(jmprel[o].r_info)].st_name;
        member_fn *real;
        void *hook;
        if (!strcmp(s, SYM_VST_TOGGLE)) { real = &real_vst_toggle; hook = (void *)tap_vst; }
        else if (!strcmp(s, SYM_VLV_TOGGLE)) { real = &real_vlv_toggle; hook = (void *)tap_vlv; }
        else continue;
        void **slot = (void **)(info->dlpi_addr + jmprel[o].r_offset);
        uintptr_t page = (uintptr_t)slot & ~(uintptr_t)(pg - 1);
        if (mprotect((void *)page, (size_t)pg, PROT_READ | PROT_WRITE)) continue;
        *real = (member_fn)*slot;                   /* bind-now: the resolved function */
        __atomic_store_n(slot, hook, __ATOMIC_SEQ_CST);
        mprotect((void *)page, (size_t)pg, PROT_READ);
        (*n)++;
    }
    return 1;
}

/* For tests from the PC: toggle Real View as a double tap would, on a thread of its own
 * (the injector borrows a thread that may hold the UI's locks). */
static void *toggle_thread(void *arg) {
    (void)arg;
    void *h = dlopen(APP_UTIL, RTLD_NOW | RTLD_NOLOAD);
    void *(*inst)(void) = h ? (void *(*)(void))dlsym(h, SYM_VST_INSTANCE) : NULL;
    member_fn toggle = h ? (member_fn)dlsym(h, SYM_VST_TOGGLE) : NULL;
    if (inst && toggle && inst()) toggle(inst());
    return NULL;
}

__attribute__((visibility("default"))) int rvw_vst_toggle(const char *unused);
__attribute__((visibility("default"))) int rvw_vst_toggle(const char *unused) {
    (void)unused;
    pthread_t t;
    if (pthread_create(&t, NULL, toggle_thread, NULL)) return -1;
    pthread_detach(t);
    return 0;
}

/* ---- the program ---------------------------------------------------------------------------- */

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
    int wide = strcmp(mode, "stock") && strcmp(mode, "off");
    if (!wide && !changed) return;                 /* stock at start: nothing to undo */
    if (wide && !permissive())
        TG_LOG(H, TG_WARN, "mode %s needs SELinux permissive (tg start --permissive); Real View stays stock", mode);
    TG_LOG(H, TG_INFO, "mode %s", mode);
    start_program();
}

__attribute__((visibility("default"))) int tg_mod_init(const tg_host *host) {
    H = host;
    int n = 0;
    dl_iterate_phdr(hook_cb, &n);
    if (n != 2) TG_LOG(H, TG_WARN, "double tap: %d of 2 hooks in %s", n, APP_UTIL);
    apply(0);
    return 0;
}

__attribute__((visibility("default"))) void tg_mod_changed(int what) {
    if (H && what == TG_CHANGED_CONFIG) apply(1);
}
