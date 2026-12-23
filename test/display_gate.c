/* SPDX-License-Identifier: AGPL-3.0-or-later */
#define _GNU_SOURCE
#include <assert.h>
#include "../display.c"

static unsigned crops, blends, scaler_w, scaler_h;
static bool reject_crop;
static struct crop_arg crop;
static struct blend_arg blend;
static unsigned projected, draws;
static struct draw_arg drawn;

static int fake_acquire(void *h, int type, uint8_t *plane) { (void)h; *plane = type == 1 ? 4 : 5; return 0; }
static int fake_release(void *h, uint8_t plane) { (void)h; (void)plane; return 0; }
static int fake_push(void *h, uint8_t plane, struct frame *f) { (void)h; (void)plane; (void)f; return 0; }
static int refuse(void *self, int type) { (void)self; (void)type; return -1001; }
static int fake_scaler(void *self, unsigned w, unsigned h) { (void)self; scaler_w = w; scaler_h = h; return 0; }
static unsigned fake_project(void *self, void *in, void *out) { (void)self; (void)in; (void)out; projected++; return 0; }
static int fake_draw(void *instance, struct draw_arg *a) { (void)instance; drawn = *a; draws++; return 0; }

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

static void push(struct sink *s, struct frame *f) {
    assert(hook_push(*(void **)(s->b + SINK_HANDLE_AT), s->b[SINK_PLANE_AT], f) == 0);
}

static void frame(struct sink *s, uint32_t w, uint32_t h) {
    struct frame f = {.format = PIXFMT_NV12, .w = w, .h = h};
    push(s, &f);
}

/* An OMX buffer as far as display.c looks into it. */
struct buffer { _Alignas(8) uint8_t b[0x40]; };

static struct buffer buffer_of(struct frame *f) {
    struct buffer b = {0};
    memcpy(b.b + OMX_FRAME_AT, &f, sizeof f);
    return b;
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
    draw_2d = fake_draw;
    g_2d = &draws;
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
    struct frame argb = {.format = 0x4e2f, .w = 1920, .h = 1080, .planes = {7680}, .n_planes = 1};
    push(&gui, &argb);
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

    /* PiP off: a plane per eye. */
    crops = 0;
    open_sink(&eye[0], &h1, 1, false);
    open_sink(&eye[1], &h2, 1, false);
    frame(&eye[0], 1280, 720);
    frame(&eye[1], 1280, 720);
    assert(crops == 2 && crop.w == 928 && blend.x == 176);
    close_sink(&eye[0]);
    close_sink(&eye[1]);
    assert(crops == 4);

    /* Swapped: small, in the corner, above the UI plane; the drone's picture is copied
     * whole, as video, and the UI plane made opaque for it. The setting counts when the view
     * opens; the drone's sink closing late does not end it. */
    struct frame nv12 = {.format = PIXFMT_NV12, .w = 1920, .h = 1080, .planes = {2048}, .n_planes = 2};
    struct frame other = argb;
    struct buffer in = buffer_of(&nv12), out = buffer_of(&argb), out2 = buffer_of(&other);
    open_sink(&drone, &h2, 1, true);
    g_want_swap = true;
    hook_scaler(NULL, 1920, 1080);
    assert(scaler_w == INSET_W && scaler_h == INSET_H);
    close_sink(&drone);
    open_sink(&view, &h1, 1, false);
    frame(&view, INSET_W, INSET_H);
    assert(crop.en && crop.w == 464 && crop.h == 360 && blend.x == INSET_X && blend.order == ORDER_ABOVE_UI);
    assert(hook_project(NULL, &in, &out) == 0 && draws == 1 && projected == 0);
    assert(drawn.src == &nv12 && drawn.dst == &argb && drawn.w == 1920 && drawn.h == 1080);
    assert(argb.format == PIXFMT_NV12 && argb.planes[0] == 2048 && argb.n_planes == 2);
    g_want_swap = false;
    frame(&view, INSET_W, INSET_H);
    assert(blend.order == ORDER_ABOVE_UI);
    push(&gui, &argb);
    assert(blend.en_alpha && blend.alpha == 255 && blend.order == 0);
    close_sink(&view);
    assert(!crop.en && blend.order == 0);
    /* the UI plane goes later: a copied frame is copied again, the others are DJI's */
    hook_project(NULL, &in, &out);
    assert(draws == 2 && projected == 0);
    hook_project(NULL, &in, &out2);
    assert(draws == 2 && projected == 1 && other.format == 0x4e2f);
    push(&gui, &other);
    assert(!blend.en_alpha);
    hook_scaler(NULL, 1920, 1080);
    assert(scaler_w == 1920 && scaler_h == 1080);

    /* A swapped view that closes before its first frame does not swap the next one; the drone's
     * sink does not end the swap either when its smoother goes before its plane. */
    open_sink(&drone, &h2, 1, true);
    g_want_swap = true;
    hook_scaler(NULL, 1920, 1080);
    *(void **)(drone.b + SINK_SMOOTHER_AT) = NULL;
    close_sink(&drone);
    assert(g_swapped);
    open_sink(&view, &h1, 1, false);
    close_sink(&view);
    g_want_swap = false;
    open_sink(&eye[0], &h1, 1, false);
    frame(&eye[0], 1280, 720);
    assert(!g_swapped && blend.x == 176 && blend.order == 0);
    close_sink(&eye[0]);

    /* Without the 2D engine the view opens as DJI's. */
    g_2d = NULL;
    g_want_swap = true;
    hook_scaler(NULL, 1920, 1080);
    assert(scaler_w == 1920 && !g_swapped);
    g_want_swap = false;

    /* A refused crop leaves the position alone too, and is tried again. */
    open_sink(&view, &h1, 1, false);
    reject_crop = true;
    frame(&view, 1920, 1080);
    assert(blend.x == 0);
    reject_crop = false;
    frame(&view, 1920, 1080);
    assert(crop.en && blend.x == 264);
    /* a camera that is away does not fail the request */
    real_channel = refuse;
    assert(hook_channel(NULL, 0) == 0);

    puts("Drone and UI planes untouched. Real View centred or swapped, and put back on closing.");
}
