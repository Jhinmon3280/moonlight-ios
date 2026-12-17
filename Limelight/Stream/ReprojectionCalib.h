//
//  ReprojectionCalib.h
//  Moonlight (latency-hiding reprojection fork)
//
//  Portable, header-only auto-calibration for the reprojection core.
//
//  While the player looks around for a few seconds we record:
//   - every right-stick change (client clock), and
//   - how far the picture actually moved between consecutive decoded video
//     frames (measured from the pixels with a cheap 1D motion estimator).
//  A least-squares fit then finds the turn speeds, response curve, deadzone,
//  Y inversion and latency offset that best explain the measured motion.
//
//  No platform code: the iOS glue feeds luma pixels and stick samples in.
//

#ifndef REPROJECTION_CALIB_H
#define REPROJECTION_CALIB_H

#include "Reprojection.h"

#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Motion estimation from luma (8-bit) pixels.
//
// A camera turn moves the whole picture sideways; a pitch moves it vertically.
// We collapse the middle band of the image into a 1D profile (column means for
// horizontal motion, row means for vertical), take its derivative so lighting
// changes don't matter, and find the shift with the best normalized
// cross-correlation, refined to sub-pixel accuracy. The outer edges, where HUD
// elements usually live, are excluded from matching.
// ---------------------------------------------------------------------------
#define RP_FLOW_COLS 256
#define RP_FLOW_ROWS 144
#define RP_FLOW_MAX_SHIFT_COLS 40   // ~15% of the width per frame
#define RP_FLOW_MAX_SHIFT_ROWS 24

typedef struct {
    float col[RP_FLOW_COLS];   // derivative of column-mean profile
    float row[RP_FLOW_ROWS];   // derivative of row-mean profile
    int   frameW, frameH;      // source frame size (for aspect conversion)
    int   valid;
} RpFlowProfile;

// Samples a luma plane (w x h, rowBytes stride, 8 bits per sample; pass
// bytesPerSample = 2 for 16-bit little-endian planes such as P010, where the
// high byte is used).
// bandOffX/bandOffY move the sampling bands (pixels) so they can follow content
// that has moved; pass 0, 0 normally.
static inline void rp_flow_make_profile_ex(const uint8_t* luma, int w, int h, size_t rowBytes,
                                           int bytesPerSample, int bandOffX, int bandOffY,
                                           RpFlowProfile* out)
{
    out->valid = 0;
    out->frameW = w;
    out->frameH = h;
    if (!luma || w < RP_FLOW_COLS || h < RP_FLOW_ROWS || (bytesPerSample != 1 && bytesPerSample != 2)) {
        return;
    }
    const int off = bytesPerSample - 1;   // high byte for 16-bit LE samples
    float raw[RP_FLOW_COLS > RP_FLOW_ROWS ? RP_FLOW_COLS : RP_FLOW_ROWS];

    // Column profile over the middle 50% of rows. Each bin averages all the
    // columns it covers (box filter) so fine detail doesn't alias.
    if (bandOffY > h / 4) bandOffY = h / 4;
    if (bandOffY < -h / 4) bandOffY = -h / 4;
    if (bandOffX > w / 4) bandOffX = w / 4;
    if (bandOffX < -w / 4) bandOffX = -w / 4;
    int y0 = h / 4 + bandOffY, y1 = h - h / 4 + bandOffY;
    int yStep = (y1 - y0) / 64; if (yStep < 1) yStep = 1;
    for (int i = 0; i < RP_FLOW_COLS; i++) {
        int xa = (int)((long)i * w / RP_FLOW_COLS);
        int xb = (int)((long)(i + 1) * w / RP_FLOW_COLS);
        if (xb <= xa) xb = xa + 1;
        unsigned long sum = 0, n = 0;
        for (int y = y0; y < y1; y += yStep) {
            const uint8_t* line = luma + (size_t)y * rowBytes;
            for (int x = xa; x < xb; x++) {
                sum += line[(size_t)x * bytesPerSample + off];
                n++;
            }
        }
        raw[i] = n ? (float)sum / n : 0.0f;
    }
    for (int i = 0; i < RP_FLOW_COLS - 1; i++) out->col[i] = raw[i + 1] - raw[i];
    out->col[RP_FLOW_COLS - 1] = 0.0f;

    // Row profile over the middle 50% of columns, each bin averaging its rows
    int x0 = w / 4 + bandOffX, x1 = w - w / 4 + bandOffX;
    int xStep = (x1 - x0) / 96; if (xStep < 1) xStep = 1;
    for (int j = 0; j < RP_FLOW_ROWS; j++) {
        int ya = (int)((long)j * h / RP_FLOW_ROWS);
        int yb = (int)((long)(j + 1) * h / RP_FLOW_ROWS);
        if (yb <= ya) yb = ya + 1;
        unsigned long sum = 0, n = 0;
        for (int y = ya; y < yb; y++) {
            const uint8_t* line = luma + (size_t)y * rowBytes;
            for (int x = x0; x < x1; x += xStep) {
                sum += line[(size_t)x * bytesPerSample + off];
                n++;
            }
        }
        raw[j] = n ? (float)sum / n : 0.0f;
    }
    for (int j = 0; j < RP_FLOW_ROWS - 1; j++) out->row[j] = raw[j + 1] - raw[j];
    out->row[RP_FLOW_ROWS - 1] = 0.0f;

    out->valid = 1;
}

static inline void rp_flow_make_profile(const uint8_t* luma, int w, int h, size_t rowBytes,
                                        int bytesPerSample, RpFlowProfile* out)
{
    rp_flow_make_profile_ex(luma, w, h, rowBytes, bytesPerSample, 0, 0, out);
}

// Normalized cross-correlation of a[x] with b[x + s] over the central region.
static inline double rp_flow_ncc(const float* a, const float* b, int n, int border, int s)
{
    double sa = 0, sb = 0, saa = 0, sbb = 0, sab = 0;
    int cnt = 0;
    for (int x = border; x < n - border; x++) {
        int xb = x + s;
        if (xb < 0 || xb >= n) continue;
        double va = a[x], vb = b[xb];
        sa += va; sb += vb; saa += va * va; sbb += vb * vb; sab += va * vb;
        cnt++;
    }
    if (cnt < 8) return -1.0;
    double ma = sa / cnt, mb = sb / cnt;
    double cov = sab / cnt - ma * mb;
    double va = saa / cnt - ma * ma, vb = sbb / cnt - mb * mb;
    if (va <= 1e-9 || vb <= 1e-9) return -1.0;
    return cov / sqrt(va * vb);
}

// Finds how far b's content moved relative to a (positive = right/down).
// Returns the peak correlation (confidence, -1..1); shift in profile samples.
static inline double rp_flow_match(const float* a, const float* b, int n, int maxShift, double* outShift)
{
    int border = maxShift + n / 16;
    double best = -2.0;
    int bestS = 0;
    double scores[2 * 64 + 1];
    if (maxShift > 64) maxShift = 64;
    for (int s = -maxShift; s <= maxShift; s++) {
        double v = rp_flow_ncc(a, b, n, border, s);
        scores[s + maxShift] = v;
        if (v > best) { best = v; bestS = s; }
    }
    double sub = 0.0;
    if (bestS > -maxShift && bestS < maxShift) {
        double l = scores[bestS - 1 + maxShift], c = scores[bestS + maxShift], r = scores[bestS + 1 + maxShift];
        double den = l - 2.0 * c + r;
        if (den < -1e-12) {
            sub = 0.5 * (l - r) / den;
            if (sub > 0.5) sub = 0.5;
            if (sub < -0.5) sub = -0.5;
        }
    }
    *outShift = bestS + sub;
    return best;
}

// Motion of the picture from prev to cur, in units of the frame WIDTH
// (both axes, so square-pixel geometry holds). Returns confidence (min of axes).
static inline double rp_flow_estimate(const RpFlowProfile* prev, const RpFlowProfile* cur,
                                      double* dxWidths, double* dyWidths, double* confX, double* confY)
{
    *dxWidths = 0; *dyWidths = 0; *confX = -1; *confY = -1;
    if (!prev->valid || !cur->valid || prev->frameW != cur->frameW || prev->frameH != cur->frameH) {
        return -1.0;
    }
    double sx, sy;
    *confX = rp_flow_match(prev->col, cur->col, RP_FLOW_COLS, RP_FLOW_MAX_SHIFT_COLS, &sx);
    *confY = rp_flow_match(prev->row, cur->row, RP_FLOW_ROWS, RP_FLOW_MAX_SHIFT_ROWS, &sy);
    *dxWidths = sx / RP_FLOW_COLS;
    // Row samples span the frame height; convert to widths
    *dyWidths = sy / RP_FLOW_ROWS * ((double)cur->frameH / (double)cur->frameW);
    return *confX < *confY ? *confX : *confY;
}

// Full measurement for a new frame: builds the frame's profile (stored in
// *curOut for the next call) and measures motion since *prev. Pass 1 measures
// both axes; pass 2 re-samples the new frame with its bands moved to follow the
// content, which removes cross-talk between axes on diagonal textures.
// Returns confidence (min of axes), or -1 if there's no previous profile.
static inline double rp_flow_measure(const RpFlowProfile* prev, const uint8_t* luma, int w, int h,
                                     size_t rowBytes, int bytesPerSample, RpFlowProfile* curOut,
                                     double* dxWidths, double* dyWidths, double* confX, double* confY)
{
    rp_flow_make_profile(luma, w, h, rowBytes, bytesPerSample, curOut);
    double conf = rp_flow_estimate(prev, curOut, dxWidths, dyWidths, confX, confY);
    if (conf < 0) return conf;

    RpFlowProfile follow;
    int offX = (int)lround(*dxWidths * w);
    int offY = (int)lround(*dyWidths * w);   // dy is in widths too
    if (offX == 0 && offY == 0) return conf;
    rp_flow_make_profile_ex(luma, w, h, rowBytes, bytesPerSample, offX, offY, &follow);
    double dx2, dy2, cx2, cy2;
    double conf2 = rp_flow_estimate(prev, &follow, &dx2, &dy2, &cx2, &cy2);
    if (conf2 < 0) return conf;
    // The column profile's row band followed the vertical motion, so it now sees
    // the same content as before and measures only the horizontal shift (and
    // vice versa for the row profile). Moving a band along the *other* axis
    // doesn't change that profile's coordinates, so no correction is needed.
    *dxWidths = dx2;
    *dyWidths = dy2;
    *confX = cx2;
    *confY = cy2;
    return cx2 < cy2 ? cx2 : cy2;
}

// ---------------------------------------------------------------------------
// Calibration recording
// ---------------------------------------------------------------------------
#define RP_CAL_MAX_STICK  16384
#define RP_CAL_MAX_FRAMES 4096
#define RP_CAL_DURATION_US 12000000ULL     // how long the player looks around
#define RP_CAL_MIN_CONF   0.5

typedef struct {
    uint64_t t0Us, t1Us;   // content times of the two frames (client clock, before offset)
    float dx, dy;          // picture motion between them, in frame widths
    float confX, confY;
} RpCalFrame;

typedef struct {
    int active;
    uint64_t startUs;
    float initX, initY;          // stick value at start
    int nStick;
    RpSample stick[RP_CAL_MAX_STICK];
    int nFrames;
    RpCalFrame frames[RP_CAL_MAX_FRAMES];
} RpCalib;

static inline void rp_cal_start(RpCalib* c, uint64_t nowUs, float curX, float curY)
{
    c->active = 1;
    c->startUs = nowUs;
    c->initX = curX;
    c->initY = curY;
    c->nStick = 0;
    c->nFrames = 0;
}

static inline void rp_cal_add_stick(RpCalib* c, uint64_t tUs, float x, float y)
{
    if (!c->active || c->nStick >= RP_CAL_MAX_STICK) return;
    if (c->nStick > 0) {
        RpSample* last = &c->stick[c->nStick - 1];
        if (tUs < last->tUs) tUs = last->tUs;
        if (last->x == x && last->y == y) return;
    }
    c->stick[c->nStick].tUs = tUs;
    c->stick[c->nStick].x = x;
    c->stick[c->nStick].y = y;
    c->nStick++;
}

static inline void rp_cal_add_frame(RpCalib* c, uint64_t t0Us, uint64_t t1Us,
                                    double dx, double dy, double confX, double confY)
{
    if (!c->active || c->nFrames >= RP_CAL_MAX_FRAMES || t1Us <= t0Us) return;
    RpCalFrame* f = &c->frames[c->nFrames++];
    f->t0Us = t0Us; f->t1Us = t1Us;
    f->dx = (float)dx; f->dy = (float)dy;
    f->confX = (float)confX; f->confY = (float)confY;
}

static inline int rp_cal_done(const RpCalib* c, uint64_t nowUs)
{
    return c->active && nowUs >= c->startUs + RP_CAL_DURATION_US;
}

// ---------------------------------------------------------------------------
// Fitting
// ---------------------------------------------------------------------------
typedef struct {
    int   ok;
    int   pitchOk;          // vertical motion was enough to fit pitch
    float yawSpeedDeg;
    float pitchSpeedDeg;
    float deadzone;
    float curveExp;
    int   invertY;
    float latencyOffsetMs;
    float r2x, r2y;         // goodness of fit (1 = perfect)
    int   framesUsed;
    char  message[160];
} RpCalResult;

#define RP_CAL_OFFSET_MIN_MS (-30)
#define RP_CAL_OFFSET_MAX_MS 120
#define RP_CAL_OFFSET_STEP_MS 1
#define RP_CAL_PRE_MS 400      // stick timeline starts this long before calibration

// Least-squares gains and residuals for one latency offset, given prefix sums
// of the curved stick on the 1 ms grid. Returns frames used (x axis).
static inline int rp_cal_score(const RpCalib* c, const double* px, const double* py, int N,
                               int64_t gridStartUs, int off,
                               double* kx, double* ky, double* ex, double* ey)
{
    double spx = 0, spxx = 0, spy = 0, spyy = 0;
    int used = 0;
    for (int i = 0; i < c->nFrames; i++) {
        const RpCalFrame* f = &c->frames[i];
        long i0 = (long)(((int64_t)f->t0Us - (int64_t)off * 1000 - gridStartUs) / 1000);
        long i1 = (long)(((int64_t)f->t1Us - (int64_t)off * 1000 - gridStartUs) / 1000);
        if (i0 < 0 || i1 > N || i1 <= i0) continue;
        double ix = px[i1] - px[i0], iy = py[i1] - py[i0];
        if (f->confX >= RP_CAL_MIN_CONF) { spx += ix * f->dx; spxx += ix * ix; used++; }
        if (f->confY >= RP_CAL_MIN_CONF) { spy += iy * f->dy; spyy += iy * iy; }
    }
    *kx = spxx > 1e-9 ? spx / spxx : 0.0;
    *ky = spyy > 1e-9 ? spy / spyy : 0.0;
    double sx = 0, sy = 0;
    for (int i = 0; i < c->nFrames; i++) {
        const RpCalFrame* f = &c->frames[i];
        long i0 = (long)(((int64_t)f->t0Us - (int64_t)off * 1000 - gridStartUs) / 1000);
        long i1 = (long)(((int64_t)f->t1Us - (int64_t)off * 1000 - gridStartUs) / 1000);
        if (i0 < 0 || i1 > N || i1 <= i0) continue;
        double ix = px[i1] - px[i0], iy = py[i1] - py[i0];
        if (f->confX >= RP_CAL_MIN_CONF) { double e = f->dx - *kx * ix; sx += e * e; }
        if (f->confY >= RP_CAL_MIN_CONF) { double e = f->dy - *ky * iy; sy += e * e; }
    }
    *ex = sx;
    *ey = sy;
    return (spxx > 1e-9) ? used : 0;
}

static inline void rp_cal_prefix(float dz, float ex, const float* gx, const float* gy, int N,
                                 double* px, double* py)
{
    RpConfig cc;
    rp_config_defaults(&cc);
    cc.deadzone = dz;
    cc.curveExp = ex;
    px[0] = 0; py[0] = 0;
    for (int i = 0; i < N; i++) {
        float ox, oy;
        rp_apply_curve(&cc, gx[i], gy[i], &ox, &oy);
        px[i + 1] = px[i] + ox * 0.001;
        py[i + 1] = py[i] + oy * 0.001;
    }
}

// Fits on a 1 ms grid using prefix sums of the response curve, so trying
// hundreds of parameter combinations stays cheap. The latency offset is then
// refined below 1 ms by fitting a parabola through the best score and its
// neighbours.
static inline void rp_cal_fit(const RpCalib* c, float hfovDeg, RpCalResult* r)
{
    memset(r, 0, sizeof(*r));

    // Usable frames
    int nUse = 0;
    uint64_t lastT = 0;
    for (int i = 0; i < c->nFrames; i++) {
        if (c->frames[i].confX >= RP_CAL_MIN_CONF) nUse++;
        if (c->frames[i].t1Us > lastT) lastT = c->frames[i].t1Us;
    }
    if (nUse < 60) {
        snprintf(r->message, sizeof(r->message),
                 "Not enough clear video motion (%d frames). Look around more, in a detailed area.", nUse);
        return;
    }

    // Stick timeline on a 1 ms grid
    const int64_t gridStartUs = (int64_t)c->startUs - (int64_t)RP_CAL_PRE_MS * 1000;
    int64_t endUs = (int64_t)lastT;
    if (c->nStick > 0 && (int64_t)c->stick[c->nStick - 1].tUs > endUs) endUs = (int64_t)c->stick[c->nStick - 1].tUs;
    endUs += 10000;
    int N = (int)((endUs - gridStartUs) / 1000) + 2;
    if (N < 100 || N > 200000) {
        snprintf(r->message, sizeof(r->message), "Calibration timing was invalid. Try again.");
        return;
    }
    float* gx = (float*)malloc(sizeof(float) * (size_t)N);
    float* gy = (float*)malloc(sizeof(float) * (size_t)N);
    double* px = (double*)malloc(sizeof(double) * (size_t)(N + 1));
    double* py = (double*)malloc(sizeof(double) * (size_t)(N + 1));
    if (!gx || !gy || !px || !py) {
        free(gx); free(gy); free(px); free(py);
        snprintf(r->message, sizeof(r->message), "Out of memory.");
        return;
    }
    {
        float vx = c->initX, vy = c->initY;
        int k = 0;
        for (int i = 0; i < N; i++) {
            int64_t t = gridStartUs + (int64_t)i * 1000;
            while (k < c->nStick && (int64_t)c->stick[k].tUs <= t) {
                vx = c->stick[k].x; vy = c->stick[k].y; k++;
            }
            gx[i] = vx; gy[i] = vy;
        }
    }

    // Focal length in frame widths for the game's FOV
    const double fW = 0.5 / tan(hfovDeg * RP_PI / 360.0);
    const double degToWidth = fW * RP_PI / 180.0;   // small-angle: widths per degree

    double bestScore = 1e300;
    RpCalResult best;
    memset(&best, 0, sizeof(best));
    double sumDx2 = 0, sumDy2 = 0;
    for (int i = 0; i < c->nFrames; i++) {
        if (c->frames[i].confX >= RP_CAL_MIN_CONF) sumDx2 += (double)c->frames[i].dx * c->frames[i].dx;
        if (c->frames[i].confY >= RP_CAL_MIN_CONF) sumDy2 += (double)c->frames[i].dy * c->frames[i].dy;
    }
    if (sumDx2 < 1e-6) {
        free(gx); free(gy); free(px); free(py);
        snprintf(r->message, sizeof(r->message), "The picture barely moved. Turn the camera left and right at different speeds.");
        return;
    }

    for (int di = 0; di <= 6; di++) {
        for (int ei = 0; ei <= 8; ei++) {
            float dz = 0.05f * di, cexp = 1.0f + 0.25f * ei;
            rp_cal_prefix(dz, cexp, gx, gy, N, px, py);
            for (int off = RP_CAL_OFFSET_MIN_MS; off <= RP_CAL_OFFSET_MAX_MS; off += RP_CAL_OFFSET_STEP_MS) {
                double kx, ky, ex, ey;
                int used = rp_cal_score(c, px, py, N, gridStartUs, off, &kx, &ky, &ex, &ey);
                if (used < 60) continue;
                double score = ex + ey;
                if (score < bestScore) {
                    bestScore = score;
                    best.deadzone = dz;
                    best.curveExp = cexp;
                    best.latencyOffsetMs = (float)off;
                    // Camera right -> picture moves left: dx = -yawSpeed * degToWidth * stickSeconds
                    best.yawSpeedDeg = (float)(fabs(kx) / degToWidth);
                    // Camera up (non-inverted stick up) -> picture moves down (+dy)
                    best.pitchSpeedDeg = (float)(fabs(ky) / degToWidth);
                    best.invertY = ky < 0.0;
                    best.r2x = (float)(1.0 - ex / sumDx2);
                    best.r2y = (float)(sumDy2 > 1e-9 ? 1.0 - ey / sumDy2 : 0.0);
                    best.framesUsed = used;
                    best.ok = kx < 0.0;   // positive would mean horizontal is backwards
                }
            }
        }
    }

    // Sub-millisecond latency offset: parabola through the scores at off-1, off, off+1
    if (bestScore < 1e299) {
        int off = (int)best.latencyOffsetMs;
        if (off > RP_CAL_OFFSET_MIN_MS && off < RP_CAL_OFFSET_MAX_MS) {
            rp_cal_prefix(best.deadzone, best.curveExp, gx, gy, N, px, py);
            double s3[3];
            int ok = 1;
            for (int k = -1; k <= 1; k++) {
                double kx, ky, ex, ey;
                if (rp_cal_score(c, px, py, N, gridStartUs, off + k, &kx, &ky, &ex, &ey) < 60) ok = 0;
                s3[k + 1] = ex + ey;
            }
            double den = s3[0] - 2.0 * s3[1] + s3[2];
            if (ok && den > 1e-15) {
                double frac = 0.5 * (s3[0] - s3[2]) / den;
                if (frac > 0.5) frac = 0.5;
                if (frac < -0.5) frac = -0.5;
                best.latencyOffsetMs = (float)(off + frac);
            }
        }
    }
    free(gx); free(gy); free(px); free(py);

    *r = best;
    if (bestScore >= 1e299) {
        r->ok = 0;
        snprintf(r->message, sizeof(r->message), "Couldn't match stick input to the video. Try again.");
        return;
    }
    if (r->r2x < 0.6f) {
        r->ok = 0;
        snprintf(r->message, sizeof(r->message),
                 "Fit too weak (%.0f%%). Avoid moving the character; just turn the camera, in a detailed area.",
                 r->r2x * 100.0f);
        return;
    }
    if (!r->ok) {
        snprintf(r->message, sizeof(r->message), "The picture moved the opposite way to the stick. Is horizontal look inverted?");
        return;
    }
    if (r->yawSpeedDeg < 5.0f || r->yawSpeedDeg > 1440.0f) {
        r->ok = 0;
        snprintf(r->message, sizeof(r->message), "Measured turn speed out of range (%.0f deg/s). Check Game FOV.", r->yawSpeedDeg);
        return;
    }
    r->pitchOk = (r->r2y >= 0.5f && r->pitchSpeedDeg >= 5.0f && r->pitchSpeedDeg <= 1440.0f);
    snprintf(r->message, sizeof(r->message),
             "Calibrated: X %.0f deg/s, curve %.2f, deadzone %.2f, offset %+.0f ms (fit %.0f%%)",
             r->yawSpeedDeg, r->curveExp, r->deadzone, r->latencyOffsetMs, r->r2x * 100.0f);
    if (r->pitchOk) {
        size_t len = strlen(r->message);
        snprintf(r->message + len, sizeof(r->message) - len, ", Y %.0f deg/s%s",
                 r->pitchSpeedDeg, r->invertY ? " inverted" : "");
    }
}

// Applies a successful result to a config (keeps pitch if it couldn't be fit).
static inline void rp_cal_apply(const RpCalResult* r, RpConfig* c)
{
    if (!r->ok) return;
    c->yawSpeedDeg = r->yawSpeedDeg;
    c->deadzone = r->deadzone;
    c->curveExp = r->curveExp;
    c->latencyOffsetMs = r->latencyOffsetMs;
    if (r->pitchOk) {
        c->pitchSpeedDeg = r->pitchSpeedDeg;
        c->invertY = r->invertY;
    }
    rp_config_sanitize(c);
}

#ifdef __cplusplus
}
#endif

#endif // REPROJECTION_CALIB_H
