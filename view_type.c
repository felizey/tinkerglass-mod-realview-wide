/*
 * realview_wide — the UI half's hold on Real View's form: always PiP while wide is on.
 *
 * DJI's Real View is either "3D" (type 0: a camera per eye) or "PiP" (type 1). The wide
 * picture has another scale than DJI's 3D calibration expects, so depth and size would be
 * wrong: with wide on, 3D is ignored. The type is changed when Real View opens and the user's
 * own put back when it closes; the saved choice is never touched.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdatomic.h>

#include "tg.h"
#include "tg_sym.h"
#include "view_type.h"

#define TYPE_PIP 1
#define STATE_ON 1
#define RESULT_SWITCHING 2

static atomic_bool g_pip_only, g_open, g_forced;

void rvw_pip_only(bool on) { atomic_store(&g_pip_only, on); }
bool rvw_view_open(void) { return atomic_load(&g_open); }

/* VstManager::doSetVstParam(state, mode, type): asks for Real View to open or close. */
__attribute__((visibility("default")))
int _ZN10VstManager13doSetVstParamE20LIVEVIEW_VST_STATE_t19LIVEVIEW_VST_MODE_t19LIVEVIEW_VST_TYPE_t(
    void *self, int state, int mode, int type) {
    static int (*real)(void *, int, int, int);
    if (!real) real = (int (*)(void *, int, int, int))tg_sym_next(__func__, NULL);
    if (!real) return -1;
    if (state == STATE_ON && type != TYPE_PIP && atomic_load(&g_pip_only)) {
        type = TYPE_PIP;
        atomic_store(&g_forced, true);
    }
    return real(self, state, mode, type);
}

/* VstManager::pushVstStateToEW(state, result): what Real View is now, on every change. */
__attribute__((visibility("default")))
long _ZN10VstManager16pushVstStateToEWE20LIVEVIEW_VST_STATE_t19VST_SWITCH_RESULT_E(
    void *self, int state, int result) {
    static long (*real)(void *, int, int);
    if (!real) real = (long (*)(void *, int, int))tg_sym_next(__func__, NULL);
    long rc = real ? real(self, state, result) : 0;
    bool open = state == STATE_ON || result == RESULT_SWITCHING;
    atomic_store(&g_open, open);
    if (open) return rc;
    if (atomic_exchange(&g_forced, false)) {
        void (*restore)(void) = (void (*)(void))tg_sym("vst_restore_vst_type_from_user_setting");
        if (restore) restore();                 /* only queues it */
    }
    rvw_view_closed();
    return rc;
}
