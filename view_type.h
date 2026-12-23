/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef RVW_VIEW_TYPE_H
#define RVW_VIEW_TYPE_H

#include <stdbool.h>

/* On: Real View opens as PiP whatever the user chose (view_type.c). */
void rvw_pip_only(bool on);

/* Real View is open, opening or closing. */
bool rvw_view_open(void);

/* rvw.c's: called whenever DJI reports it closed. */
void rvw_view_closed(void);

#endif
