/* SPDX-License-Identifier: AGPL-3.0-or-later */
#define _GNU_SOURCE
#include <assert.h>
#include "../display.c"

static unsigned crops, blends, scaler_w, scaler_h;
static bool reject_crop;
static struct crop_arg crop;
static struct blend_arg blend;

static int fake_acquire(void *h, int type, uint8_t *plane) { (void)h; *plane = type == 1 ? 4 : 5; return 0; }
static int fake_release(void *h, uint8_t plane) { (void)h; (void)plane; return 0; }
static int fake_push(void *h, uint8_t plane, void *f) { (void)h; (void)plane; (void)f; return 0; }
static int refuse(void *self, int type) { (void)self; (void)type; return -1001; }
static int fake_scaler(void *self, unsigned w, unsigned h) { (void)self; scaler_w = w; scaler_h = h; return 0; }
static unsigned fake_project(void *self, void *in, void *out) { (void)self; (void)in; (void)out; return 0; }

static int fake_crop(void *h, uint8_t plane, struct crop_arg *arg) {
    (void)h;
    (void)plane;
    if (reject_crop) return -1;
    crop = *arg;
    crops++;
    return 0;
}

static int fake_blend(void *h, uint8_t plane, struct blend_arg *arg) {
    (void)h;
    (void)plane;
    blend = *arg;
    blends++;
    return 0;
}

/* A dji::DisplaySink as far as display.c looks into it. */
struct sink { _Alignas(8) uint8_t b[0x600]; };

static void open_sink(struct sink *s, void *h, int type, bool smoother) {
    memset(s, 0, sizeof *s);
    *(void **)(s->b + SINK_HANDLE_AT) = h;
    assert(hook_acquire(h, type, s->b + SINK_PLANE_AT) == 0);
    if (smoother) *(void **)(s->b + SINK_SMOOTHER_AT) = s;
    struct blend_arg base = {.en = 1, .alpha = 255};
    assert(hook_blend(h, s->b[SINK_PLANE_AT], &base) == 0);
}

static void frame(struct sink *s, uint32_t w, uint32_t h) {
    uint32_t data[16] = {0};
    data[0x38 / 4] = w;
    data[0x3c / 4] = h;
    assert(hook_push(*(void **)(s->b + SINK_HANDLE_AT), s->b[SINK_PLANE_AT], data) == 0);
}

static void close_sink(struct sink *s) {
    assert(hook_release(*(void **)(s->b + SINK_HANDLE_AT), s->b[SINK_PLANE_AT]) == 0);
}

int main(void) {
    real_acquire = fake_acquire;
    real_release = fake_release;
    real_push = fake_push;
    real_crop = fake_crop;
    real_blend = fake_blend;
    real_scaler = fake_scaler;
    real_project = fake_project;
    static struct sink drone, gui, view, eye[2];
    int h1, h2, handles[20];
    g_want = (struct crop_arg){.en = 1, .w = 928, .h = 720};
    g_of_w = 1280;
    g_of_h = 720;

    /* The drone's picture and the UI plane keep DJI's settings, whatever the frame size. */
    open_sink(&drone, &h1, 1, true);
    open_sink(&gui, &h2, 6, false);
    frame(&drone, 1440, 1080);
    frame(&drone, 1920, 1080);
    frame(&gui, 1920, 1080);
    close_sink(&drone);
    assert(crops == 0 && blends == 2);

    /* Real View on the handle the drone's sink had: cropped and centred, once. */
    open_sink(&view, &h1, 1, false);
    frame(&view, 1920, 1080);
    frame(&view, 1920, 1080);
    assert(crops == 1 && crop.en && crop.w == 1392 && crop.h == 1080 && blend.x == 264 && blend.order == 0);

    /* Closed: crop and position are back before the plane changes hands. */
    close_sink(&view);
    assert(crops == 2 && !crop.en && blend.x == 0);
    open_sink(&drone, &h1, 1, true);
    frame(&drone, 1920, 1080);
    close_sink(&drone);
    assert(crops == 2 && blend.x == 0);

    /* Any number of openings: the slots are given back. */
    for (int i = 0; i < 20; i++) {
        open_sink(&view, &handles[i], 1, false);
        frame(&view, 1920, 1080);
        assert(crop.en && blend.x == 264);
        close_sink(&view);
        assert(!crop.en && blend.x == 0);
    }

    /* 3D: both eyes. */
    crops = 0;
    open_sink(&eye[0], &h1, 1, false);
    open_sink(&eye[1], &h2, 1, false);
    frame(&eye[0], 1280, 720);
    frame(&eye[1], 1280, 720);
    assert(crops == 2 && crop.w == 928 && blend.x == 176);
    close_sink(&eye[0]);
    close_sink(&eye[1]);
    assert(crops == 4);

    /* Swapped: small, in the corner, above the UI plane; the drone's quad fills the view. The
     * setting counts when the view opens; the drone's sink closing late does not end it. */
    static _Alignas(8) uint8_t projector[0x400];
    float *quad = (float *)(projector + PROJ_QUAD_AT);
    memcpy(projector + PROJ_QUAD_INIT_AT, QUAD_DJI, sizeof QUAD_DJI);
    open_sink(&drone, &h2, 1, true);
    g_want_swap = true;
    hook_scaler(NULL, 1920, 1080);
    assert(scaler_w == INSET_W && scaler_h == INSET_H);
    close_sink(&drone);
    open_sink(&view, &h1, 1, false);
    frame(&view, INSET_W, INSET_H);
    assert(crop.en && crop.w == 464 && crop.h == 360 && blend.x == INSET_X && blend.order == ORDER_ABOVE_UI);
    hook_project(projector, NULL, NULL);
    assert(!memcmp(quad, QUAD_FULL, sizeof QUAD_FULL));
    g_want_swap = false;
    frame(&view, INSET_W, INSET_H);
    assert(blend.order == ORDER_ABOVE_UI);
    close_sink(&view);
    assert(!crop.en && blend.order == 0);
    hook_scaler(NULL, 1920, 1080);
    assert(scaler_w == 1920 && scaler_h == 1080);
    hook_project(projector, NULL, NULL);
    assert(!memcmp(quad, QUAD_DJI, sizeof QUAD_DJI));

    /* A projector of another build is left alone. */
    memset(projector, 0, sizeof projector);
    hook_project(projector, NULL, NULL);
    assert(quad[0] == 0);

    /* A refused crop leaves the position alone too, and is tried again. */
    open_sink(&view, &h1, 1, false);
    reject_crop = true;
    frame(&view, 1920, 1080);
    assert(blend.x == 0);
    reject_crop = false;
    frame(&view, 1920, 1080);
    assert(crop.en && blend.x == 264);
    /* a form change DJI refuses does not fail the request it came with */
    real_channel = real_type = refuse;
    assert(hook_channel(NULL, 0) == 0 && hook_type(NULL, 0) == 0);

    puts("Drone and UI planes untouched. Real View centred or swapped, and put back on closing.");
}
