//
//  Reprojection.h
//  Moonlight (latency-hiding reprojection fork)
//
//  Portable, header-only C core for client-side camera reprojection.
//  No Apple or Moonlight dependencies, so the same file can be reused by the
//  Android (RP6) and PC clients later. All functions are pure and testable.
//
//  Idea: inputs made during the last N ms (N = estimated streaming latency)
//  are not yet visible in the frame on screen. We integrate the right stick
//  over that window to predict how far the game camera has turned since, and
//  shift the displayed frame by that angle so camera motion feels instant.
//

#ifndef REPROJECTION_H
#define REPROJECTION_H

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Button bits (identical values to moonlight-common-c's *_FLAG defines; the
// iOS glue checks this at compile time).
// ---------------------------------------------------------------------------
#define RP_BTN_UP     0x0001
#define RP_BTN_DOWN   0x0002
#define RP_BTN_LEFT   0x0004
#define RP_BTN_RIGHT  0x0008
#define RP_BTN_LS_CLK 0x0040
#define RP_BTN_RS_CLK 0x0080
#define RP_BTN_LB     0x0100
#define RP_BTN_RB     0x0200
#define RP_BTN_A      0x1000
#define RP_BTN_B      0x2000
#define RP_BTN_X      0x4000
#define RP_BTN_Y      0x8000

#define RP_MENU_COMBO (RP_BTN_LS_CLK | RP_BTN_RS_CLK)

#define RP_PI 3.14159265358979323846

// Hard safety limits
#define RP_MAX_WINDOW_MS 300.0
#define RP_MAX_ANGLE_DEG 60.0

// ---------------------------------------------------------------------------
// Configuration (one per game profile)
// ---------------------------------------------------------------------------
typedef struct {
    int   enabled;          // 0/1
    float yawSpeedDeg;      // camera degrees/second at full right-stick X
    float pitchSpeedDeg;    // camera degrees/second at full right-stick Y
    float hfovDeg;          // game's horizontal field of view
    float deadzone;         // radial deadzone, 0..0.9 of full deflection
    float curveExp;         // response curve exponent (1 = linear)
    int   invertY;          // 0/1
    float latencyOffsetMs;  // added to measured latency (tuning knob)
    float marginPct;        // max correction, % of screen per side
    int   edgeZoom;         // 1 = zoom in to hide edges, 0 = black edges
    int   showDebug;        // 0/1 on-screen stats
    float viewFovDeg;       // Wide-FOV mode: 0 = off. Otherwise the game is set to
                            // hfovDeg (wider) and we crop back to this view FOV,
                            // using the real extra picture as the shift border.
} RpConfig;

static inline void rp_config_defaults(RpConfig* c)
{
    c->enabled = 1;
    c->yawSpeedDeg = 180.0f;
    c->pitchSpeedDeg = 120.0f;
    c->hfovDeg = 90.0f;
    c->deadzone = 0.10f;
    c->curveExp = 1.5f;
    c->invertY = 0;
    c->latencyOffsetMs = 0.0f;
    c->marginPct = 6.0f;
    c->edgeZoom = 1;
    c->showDebug = 0;
    c->viewFovDeg = 0.0f;
}

static inline float rp_clampf(float v, float lo, float hi)
{
    if (!(v == v)) return lo;  // NaN guard
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline double rp_clampd(double v, double lo, double hi)
{
    if (!(v == v)) return lo;  // NaN guard
    return v < lo ? lo : (v > hi ? hi : v);
}

// Keeps a config inside safe ranges (also used after loading saved profiles).
static inline void rp_config_sanitize(RpConfig* c)
{
    c->enabled = c->enabled ? 1 : 0;
    c->yawSpeedDeg = rp_clampf(c->yawSpeedDeg, 5.0f, 1440.0f);
    c->pitchSpeedDeg = rp_clampf(c->pitchSpeedDeg, 5.0f, 1440.0f);
    c->hfovDeg = rp_clampf(c->hfovDeg, 30.0f, 150.0f);
    c->deadzone = rp_clampf(c->deadzone, 0.0f, 0.9f);
    c->curveExp = rp_clampf(c->curveExp, 0.5f, 4.0f);
    c->invertY = c->invertY ? 1 : 0;
    c->latencyOffsetMs = rp_clampf(c->latencyOffsetMs, -100.0f, 200.0f);
    c->marginPct = rp_clampf(c->marginPct, 1.0f, 20.0f);
    c->edgeZoom = c->edgeZoom ? 1 : 0;
    c->showDebug = c->showDebug ? 1 : 0;
    if (!(c->viewFovDeg >= 30.0f) || c->viewFovDeg >= c->hfovDeg) {
        c->viewFovDeg = 0.0f;   // off (also catches NaN)
    }
}

// Wide-FOV mode is active when a view FOV narrower than the game FOV is set
static inline int rp_wide_fov_active(const RpConfig* c)
{
    return c->viewFovDeg >= 30.0f && c->viewFovDeg < c->hfovDeg;
}

// ---------------------------------------------------------------------------
// Right-stick history (ring buffer of sample-and-hold values)
// ---------------------------------------------------------------------------
#define RP_HISTORY_CAP 1024

typedef struct {
    uint64_t tUs;  // client clock, microseconds
    float x, y;    // -1..1, +y = stick pushed up
} RpSample;

typedef struct {
    RpSample s[RP_HISTORY_CAP];
    int start;      // index of oldest sample
    int count;
    float baseX;    // value in effect before the oldest stored sample
    float baseY;
} RpHistory;

static inline void rp_history_reset(RpHistory* h)
{
    h->start = 0;
    h->count = 0;
    h->baseX = 0.0f;
    h->baseY = 0.0f;
}

static inline const RpSample* rp_history_at(const RpHistory* h, int i)
{
    return &h->s[(h->start + i) % RP_HISTORY_CAP];
}

// Converts raw Moonlight stick values (-32768..32767) to -1..1
static inline float rp_axis_from_raw(int raw)
{
    return rp_clampf((float)raw / 32767.0f, -1.0f, 1.0f);
}

static inline void rp_history_push(RpHistory* h, uint64_t tUs, float x, float y)
{
    if (h->count > 0) {
        const RpSample* last = rp_history_at(h, h->count - 1);
        // Keep time monotonic
        if (tUs < last->tUs) tUs = last->tUs;
        // Skip duplicates (controllers resend unchanged state constantly)
        if (last->x == x && last->y == y) return;
    }
    else if (h->baseX == x && h->baseY == y) {
        return;
    }

    if (h->count == RP_HISTORY_CAP) {
        // Evict oldest; its value becomes the baseline before the new oldest
        h->baseX = h->s[h->start].x;
        h->baseY = h->s[h->start].y;
        h->start = (h->start + 1) % RP_HISTORY_CAP;
        h->count--;
    }

    RpSample* dst = &h->s[(h->start + h->count) % RP_HISTORY_CAP];
    dst->tUs = tUs;
    dst->x = rp_clampf(x, -1.0f, 1.0f);
    dst->y = rp_clampf(y, -1.0f, 1.0f);
    h->count++;
}

// ---------------------------------------------------------------------------
// Stick response curve (radial deadzone + exponent), output -1..1 per axis
// ---------------------------------------------------------------------------
static inline void rp_apply_curve(const RpConfig* c, float x, float y, float* outX, float* outY)
{
    double mag = sqrt((double)x * x + (double)y * y);
    double dz = c->deadzone;
    if (mag <= dz || mag <= 1e-6) {
        *outX = 0.0f;
        *outY = 0.0f;
        return;
    }
    double norm = (mag - dz) / (1.0 - dz);
    if (norm > 1.0) norm = 1.0;
    double scaled = pow(norm, (double)c->curveExp);
    *outX = (float)(x / mag * scaled);
    *outY = (float)(y / mag * scaled);
}

// ---------------------------------------------------------------------------
// Integrate predicted camera rotation over (t0Us, t1Us]
// yaw > 0 = camera turned right, pitch > 0 = camera turned up (degrees)
// Times after the newest sample assume the stick is held (sample-and-hold).
// ---------------------------------------------------------------------------
static inline void rp_integrate(const RpHistory* h, const RpConfig* c,
                                uint64_t t0Us, uint64_t t1Us,
                                double* yawDeg, double* pitchDeg)
{
    *yawDeg = 0.0;
    *pitchDeg = 0.0;
    if (t1Us <= t0Us) return;

    // Find value in effect at t0: last sample with tUs <= t0
    float vx = h->baseX, vy = h->baseY;
    int i = 0;
    while (i < h->count && rp_history_at(h, i)->tUs <= t0Us) {
        vx = rp_history_at(h, i)->x;
        vy = rp_history_at(h, i)->y;
        i++;
    }

    uint64_t tCur = t0Us;
    double yaw = 0.0, pitch = 0.0;
    for (;;) {
        uint64_t tNext = t1Us;
        int haveNext = (i < h->count && rp_history_at(h, i)->tUs < t1Us);
        if (haveNext) tNext = rp_history_at(h, i)->tUs;

        double dt = (double)(tNext - tCur) / 1e6;
        if (dt > 0.0) {
            float cx, cy;
            rp_apply_curve(c, vx, vy, &cx, &cy);
            yaw += cx * c->yawSpeedDeg * dt;
            pitch += cy * c->pitchSpeedDeg * dt;
        }
        if (!haveNext) break;
        vx = rp_history_at(h, i)->x;
        vy = rp_history_at(h, i)->y;
        tCur = tNext;
        i++;
    }

    if (c->invertY) pitch = -pitch;
    *yawDeg = rp_clampd(yaw, -RP_MAX_ANGLE_DEG, RP_MAX_ANGLE_DEG);
    *pitchDeg = rp_clampd(pitch, -RP_MAX_ANGLE_DEG, RP_MAX_ANGLE_DEG);
}

// ---------------------------------------------------------------------------
// Latency window: how much of the most recent input is missing from the
// frame being displayed.
//   displayUs   - when this vsync will hit the screen (client clock)
//   frameRecvUs - when the first packet of the displayed frame arrived
//   rttMs       - network round trip (input up + video down)
//   hostMs      - host capture->encode latency reported by Sunshine/Apollo
// ---------------------------------------------------------------------------
static inline double rp_window_ms(uint64_t displayUs, uint64_t frameRecvUs,
                                  double rttMs, double hostMs, double offsetMs)
{
    double sinceRecvMs = displayUs > frameRecvUs ? (double)(displayUs - frameRecvUs) / 1000.0 : 0.0;
    double w = sinceRecvMs + rttMs + hostMs + offsetMs;
    return rp_clampd(w, 0.0, RP_MAX_WINDOW_MS);
}

// ---------------------------------------------------------------------------
// Jitter-free frame timing.
// A frame delayed by network jitter arrives "late", but its content is as old
// as its capture time. Each frame carries the host's capture timestamp (PTS,
// host clock). recvUs - ptsUs = clock offset + host/network transit time.
// The smallest value seen recently is the no-jitter transit, so
// ptsUs + minDelta is when the frame *would* have arrived without jitter.
// Using that instead of the real arrival time keeps late frames correctly aged.
// A two-bucket sliding minimum tracks clock drift; big jumps (stream restart,
// 32-bit RTP timestamp wrap) reset it.
// ---------------------------------------------------------------------------
#define RP_CLOCK_BUCKET_US 1000000LL
#define RP_CLOCK_RESET_US  1000000LL

typedef struct {
    int     valid;
    int64_t curMin;      // min delta in the current bucket
    int64_t prevMin;     // min delta in the previous bucket
    uint64_t bucketStartUs;
} RpClockSync;

static inline void rp_clock_reset(RpClockSync* s)
{
    memset(s, 0, sizeof(*s));
}

static inline void rp_clock_update(RpClockSync* s, uint64_t recvUs, uint64_t ptsUs)
{
    int64_t d = (int64_t)recvUs - (int64_t)ptsUs;
    if (s->valid) {
        int64_t best = s->curMin < s->prevMin ? s->curMin : s->prevMin;
        if (d < best - RP_CLOCK_RESET_US || d > best + RP_CLOCK_RESET_US || recvUs < s->bucketStartUs) {
            s->valid = 0;   // discontinuity: start over
        }
    }
    if (!s->valid) {
        s->valid = 1;
        s->curMin = d;
        s->prevMin = d;
        s->bucketStartUs = recvUs;
        return;
    }
    if (recvUs - s->bucketStartUs >= (uint64_t)RP_CLOCK_BUCKET_US) {
        s->prevMin = s->curMin;
        s->curMin = d;
        s->bucketStartUs = recvUs;
    }
    else if (d < s->curMin) {
        s->curMin = d;
    }
}

// Arrival time the frame would have had with no jitter (never later than recvUs).
// Call rp_clock_update() for the frame first.
static inline uint64_t rp_clock_ontime_recv(const RpClockSync* s, uint64_t recvUs, uint64_t ptsUs)
{
    if (!s->valid) return recvUs;
    int64_t best = s->curMin < s->prevMin ? s->curMin : s->prevMin;
    int64_t est = (int64_t)ptsUs + best;
    if (est > (int64_t)recvUs) return recvUs;
    if (est < 0) return 0;
    return (uint64_t)est;
}

// ---------------------------------------------------------------------------
// Angles -> on-screen transform for a layer of size w x h (points).
// Result: layer' = scale * layer + (dx, dy), scaled about the layer center.
// ---------------------------------------------------------------------------
typedef struct {
    double dx, dy;   // points, +x right, +y down
    double scale;
} RpTransform;

static inline RpTransform rp_compute_transform(const RpConfig* c, double yawDeg, double pitchDeg,
                                               double w, double h)
{
    RpTransform t;
    double halfFov = c->hfovDeg * RP_PI / 360.0;
    double margin;
    if (rp_wide_fov_active(c)) {
        // Crop the wider game picture back to the view FOV. Everything outside
        // the view is real picture we can shift into.
        t.scale = tan(halfFov) / tan(c->viewFovDeg * RP_PI / 360.0);
        margin = (t.scale - 1.0) / 2.0;
    }
    else {
        margin = c->marginPct / 100.0;
        t.scale = c->edgeZoom ? (1.0 + 2.0 * margin) : 1.0;
    }
    t.dx = 0.0;
    t.dy = 0.0;
    if (w <= 0.0 || h <= 0.0) return t;

    // Pinhole focal length of the (unscaled) layer, in points. The shift is
    // applied after scaling, so it must be scaled too.
    double f = (w * 0.5) / tan(halfFov) * t.scale;

    // Camera turns right -> world slides left. Camera turns up -> world slides down.
    double dx = -f * tan(yawDeg * RP_PI / 180.0);
    double dy = f * tan(pitchDeg * RP_PI / 180.0);

    // Never shift past the hidden border (in screen points: margin of the layer)
    double maxX = margin * w;
    double maxY = margin * h;
    t.dx = rp_clampd(dx, -maxX, maxX);
    t.dy = rp_clampd(dy, -maxY, maxY);
    return t;
}

// ---------------------------------------------------------------------------
// In-stream settings menu (opened with L3+R3, driven by the controller)
// ---------------------------------------------------------------------------
enum {
    RP_ITEM_ENABLED = 0,
    RP_ITEM_YAW,
    RP_ITEM_PITCH,
    RP_ITEM_FOV,
    RP_ITEM_DEADZONE,
    RP_ITEM_CURVE,
    RP_ITEM_INVERT,
    RP_ITEM_OFFSET,
    RP_ITEM_MARGIN,
    RP_ITEM_EDGE,
    RP_ITEM_VIEWFOV,
    RP_ITEM_DEBUG,
    RP_ITEM_AUTOCAL,
    RP_ITEM_COUNT
};

enum {
    RP_ACT_SEND = 0,         // forward this controller state to the host
    RP_ACT_SEND_NEUTRAL,     // send an all-released state, then stop sending
    RP_ACT_SKIP              // don't send anything
};

typedef struct {
    int active;
    int item;
    int prevFlags;
    int waitRelease;   // after closing, swallow input until all buttons released
    int dirty;         // config changed; glue should save the profile
    int calRequested;  // user chose Auto-calibrate; glue starts it and clears this
} RpMenu;

static inline void rp_menu_reset(RpMenu* m)
{
    memset(m, 0, sizeof(*m));
}

static inline void rp_menu_adjust(RpConfig* c, int item, int dir, int big)
{
    float mul = big ? 10.0f : 1.0f;
    switch (item) {
    case RP_ITEM_ENABLED:  c->enabled = !c->enabled; break;
    case RP_ITEM_YAW:      c->yawSpeedDeg += dir * 5.0f * mul; break;
    case RP_ITEM_PITCH:    c->pitchSpeedDeg += dir * 5.0f * mul; break;
    case RP_ITEM_FOV:      c->hfovDeg += dir * 1.0f * mul; break;
    case RP_ITEM_DEADZONE: c->deadzone += dir * 0.01f * mul; break;
    case RP_ITEM_CURVE:    c->curveExp += dir * 0.1f * mul; break;
    case RP_ITEM_INVERT:   c->invertY = !c->invertY; break;
    case RP_ITEM_OFFSET:   c->latencyOffsetMs += dir * 2.0f * mul; break;
    case RP_ITEM_MARGIN:   c->marginPct += dir * 1.0f * (big ? 5.0f : 1.0f); break;
    case RP_ITEM_EDGE:     c->edgeZoom = !c->edgeZoom; break;
    case RP_ITEM_VIEWFOV:
        if (c->viewFovDeg <= 0.0f) {
            if (dir > 0) c->viewFovDeg = c->hfovDeg - 10.0f;   // turn on
        }
        else {
            c->viewFovDeg += dir * 1.0f * mul;
            if (c->viewFovDeg < 30.0f) c->viewFovDeg = 0.0f;    // below range = off
            if (c->viewFovDeg >= c->hfovDeg) c->viewFovDeg = c->hfovDeg - 1.0f;
        }
        break;
    case RP_ITEM_DEBUG:    c->showDebug = !c->showDebug; break;
    default: break;
    }
    // Round away float drift from repeated steps
    c->deadzone = roundf(c->deadzone * 100.0f) / 100.0f;
    c->curveExp = roundf(c->curveExp * 10.0f) / 10.0f;
    rp_config_sanitize(c);
}

static inline void rp_menu_reset_item(RpConfig* c, int item)
{
    RpConfig d;
    rp_config_defaults(&d);
    switch (item) {
    case RP_ITEM_ENABLED:  c->enabled = d.enabled; break;
    case RP_ITEM_YAW:      c->yawSpeedDeg = d.yawSpeedDeg; break;
    case RP_ITEM_PITCH:    c->pitchSpeedDeg = d.pitchSpeedDeg; break;
    case RP_ITEM_FOV:      c->hfovDeg = d.hfovDeg; break;
    case RP_ITEM_DEADZONE: c->deadzone = d.deadzone; break;
    case RP_ITEM_CURVE:    c->curveExp = d.curveExp; break;
    case RP_ITEM_INVERT:   c->invertY = d.invertY; break;
    case RP_ITEM_OFFSET:   c->latencyOffsetMs = d.latencyOffsetMs; break;
    case RP_ITEM_MARGIN:   c->marginPct = d.marginPct; break;
    case RP_ITEM_EDGE:     c->edgeZoom = d.edgeZoom; break;
    case RP_ITEM_VIEWFOV:  c->viewFovDeg = d.viewFovDeg; break;
    case RP_ITEM_DEBUG:    c->showDebug = d.showDebug; break;
    default: break;
    }
}

// Feed every controller state here before sending it. Returns RP_ACT_*.
static inline int rp_menu_on_input(RpMenu* m, RpConfig* c, int flags)
{
    int pressed = flags & ~m->prevFlags;
    m->prevFlags = flags;

    if (m->waitRelease) {
        if (flags == 0) {
            m->waitRelease = 0;
            return RP_ACT_SEND;  // sends the (neutral) released state
        }
        return RP_ACT_SKIP;
    }

    if (!m->active) {
        if ((flags & RP_MENU_COMBO) == RP_MENU_COMBO && (pressed & RP_MENU_COMBO)) {
            m->active = 1;
            return RP_ACT_SEND_NEUTRAL;
        }
        return RP_ACT_SEND;
    }

    // Menu is open: nothing reaches the game
    if ((pressed & RP_BTN_B) || ((flags & RP_MENU_COMBO) == RP_MENU_COMBO && (pressed & RP_MENU_COMBO))) {
        m->active = 0;
        m->dirty = 1;
        m->waitRelease = 1;
        return RP_ACT_SKIP;
    }
    if (m->item == RP_ITEM_AUTOCAL && (pressed & (RP_BTN_A | RP_BTN_RIGHT))) {
        m->calRequested = 1;
        m->active = 0;
        m->dirty = 1;
        m->waitRelease = 1;
        return RP_ACT_SKIP;
    }
    if (pressed & RP_BTN_UP)   m->item = (m->item + RP_ITEM_COUNT - 1) % RP_ITEM_COUNT;
    if (pressed & RP_BTN_DOWN) m->item = (m->item + 1) % RP_ITEM_COUNT;
    if (pressed & RP_BTN_RIGHT) rp_menu_adjust(c, m->item, +1, 0);
    if (pressed & RP_BTN_LEFT)  rp_menu_adjust(c, m->item, -1, 0);
    if (pressed & RP_BTN_RB)    rp_menu_adjust(c, m->item, +1, 1);
    if (pressed & RP_BTN_LB)    rp_menu_adjust(c, m->item, -1, 1);
    if (pressed & RP_BTN_A)     rp_menu_adjust(c, m->item, +1, 0);
    if (pressed & RP_BTN_Y)     rp_menu_reset_item(c, m->item);
    return RP_ACT_SKIP;
}

static inline void rp_item_text(const RpConfig* c, int item, char* buf, size_t n)
{
    switch (item) {
    case RP_ITEM_ENABLED:  snprintf(buf, n, "Reprojection: %s", c->enabled ? "ON" : "OFF"); break;
    case RP_ITEM_YAW:      snprintf(buf, n, "Turn speed X: %.0f deg/s", c->yawSpeedDeg); break;
    case RP_ITEM_PITCH:    snprintf(buf, n, "Turn speed Y: %.0f deg/s", c->pitchSpeedDeg); break;
    case RP_ITEM_FOV:      snprintf(buf, n, "Game FOV: %.0f deg", c->hfovDeg); break;
    case RP_ITEM_DEADZONE: snprintf(buf, n, "Deadzone: %.2f", c->deadzone); break;
    case RP_ITEM_CURVE:    snprintf(buf, n, "Response curve: %.1f", c->curveExp); break;
    case RP_ITEM_INVERT:   snprintf(buf, n, "Invert Y: %s", c->invertY ? "ON" : "OFF"); break;
    case RP_ITEM_OFFSET:   snprintf(buf, n, "Latency offset: %+.0f ms", c->latencyOffsetMs); break;
    case RP_ITEM_MARGIN:
        if (rp_wide_fov_active(c)) {
            RpTransform t = rp_compute_transform(c, 0.0, 0.0, 1.0, 1.0);
            snprintf(buf, n, "Max shift: %.0f%% (from wide FOV)", (t.scale - 1.0) * 50.0);
        }
        else snprintf(buf, n, "Max shift: %.0f%%", c->marginPct);
        break;
    case RP_ITEM_EDGE:     snprintf(buf, n, "Edges: %s%s", c->edgeZoom ? "Zoom" : "Black",
                                    rp_wide_fov_active(c) ? " (using wide FOV)" : ""); break;
    case RP_ITEM_VIEWFOV:
        if (rp_wide_fov_active(c)) snprintf(buf, n, "Wide FOV: view %.0f of %.0f deg", c->viewFovDeg, c->hfovDeg);
        else snprintf(buf, n, "Wide FOV: OFF");
        break;
    case RP_ITEM_DEBUG:    snprintf(buf, n, "Debug stats: %s", c->showDebug ? "ON" : "OFF"); break;
    case RP_ITEM_AUTOCAL:  snprintf(buf, n, "Auto-calibrate (A, then look around 12 s)"); break;
    default: if (n) buf[0] = 0; break;
    }
}

// Full menu text for an overlay label (newline separated)
static inline void rp_menu_format(const RpMenu* m, const RpConfig* c, const char* profile,
                                  char* buf, size_t n)
{
    size_t used = 0;
    int w = snprintf(buf, n, "REPROJECTION  [%s]\n", profile ? profile : "default");
    if (w < 0) { if (n) buf[0] = 0; return; }
    used = (size_t)w < n ? (size_t)w : n;
    for (int i = 0; i < RP_ITEM_COUNT && used < n; i++) {
        char line[96];
        rp_item_text(c, i, line, sizeof(line));
        w = snprintf(buf + used, n - used, "%s %s\n", i == m->item ? ">" : " ", line);
        if (w < 0) break;
        used += (size_t)w < n - used ? (size_t)w : n - used;
    }
    if (used < n) {
        snprintf(buf + used, n - used,
                 "D-pad: select/adjust  LB/RB: x10\nY: reset item  B or L3+R3: save & close");
    }
}

#ifdef __cplusplus
}
#endif

#endif // REPROJECTION_H
