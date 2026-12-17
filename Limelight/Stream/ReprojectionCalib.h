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
// Motion estimation.
//
// Each decoded frame is box-filtered down to a 512x288 working copy. A camera
// turn moves the whole picture sideways; a pitch moves it vertically. We
// collapse the picture into 1D profiles (column means for horizontal motion,
// row means for vertical), take their derivative so lighting changes don't
// matter, and find the shift with the best normalized cross-correlation,
// refined to sub-pixel accuracy.
//
// Anything that doesn't move with the camera would drag the result toward
// zero: the HUD, the crosshair, your own character (third person) or weapon
// (first person). So for each pair of frames we first mark "static" pixels,
// ones with clear detail that didn't change at all. Horizontal motion is then
// measured only from rows with (almost) no static pixels, and vertical motion
// only from such columns. Whole rows/columns are chosen, rather than skipping
// single pixels, so every average is built the same way in both frames (mixing
// would create fake fixed patterns at the edges of static areas). A second
// pass re-samples the new frame with its sampling region moved along with the
// content, which removes cross-talk between the axes on diagonal textures.
// ---------------------------------------------------------------------------
#define RP_SW 512                   // working copy size
#define RP_SH 288
#define RP_FLOW_COLS 256            // horizontal profile samples (2 px each)
#define RP_FLOW_ROWS 144            // vertical profile samples (2 px each)
#define RP_FLOW_MAX_SHIFT_COLS 40   // ~15% of the width per frame
#define RP_FLOW_MAX_SHIFT_ROWS 24
#define RP_STATIC_DIFF 2            // a pixel changed by at most this much (+ a share of its detail) is static

typedef struct {
    uint8_t px[RP_SH * RP_SW];
    int frameW, frameH;             // source size (for aspect)
    int valid;
} RpSmallFrame;

// Box-filtered downsample of a luma plane (8-bit, or 16-bit LE with
// bytesPerSample = 2, where the high byte is used) into the working copy.
static inline void rp_small_from_luma(const uint8_t* luma, int w, int h, size_t rowBytes,
                                      int bytesPerSample, RpSmallFrame* out)
{
    out->valid = 0;
    out->frameW = w;
    out->frameH = h;
    if (!luma || w < RP_SW / 2 || h < RP_SH / 2 || (bytesPerSample != 1 && bytesPerSample != 2)) return;
    const int off = bytesPerSample - 1;
    // Full box filter: every source pixel counts (about 2 ms for a 1080p frame)
    for (int y = 0; y < RP_SH; y++) {
        int ya = (int)((long)y * h / RP_SH), yb = (int)((long)(y + 1) * h / RP_SH);
        if (yb <= ya) yb = ya + 1;
        for (int x = 0; x < RP_SW; x++) {
            int xa = (int)((long)x * w / RP_SW), xb = (int)((long)(x + 1) * w / RP_SW);
            if (xb <= xa) xb = xa + 1;
            unsigned sum = 0, n = 0;
            for (int yy = ya; yy < yb; yy++) {
                const uint8_t* line = luma + (size_t)yy * rowBytes;
                for (int xx = xa; xx < xb; xx++) { sum += line[(size_t)xx * bytesPerSample + off]; n++; }
            }
            out->px[y * RP_SW + x] = (uint8_t)((sum + n / 2) / n);
        }
    }
    out->valid = 1;
}

// mask[i] = 1 where a pixel didn't change between frames (allowing for a share
// of its local detail). That includes flat areas: a flat HUD panel is static,
// and flat moving areas (sky, plain walls) carry no motion information anyway.
static inline int rp_static_mask(const RpSmallFrame* a, const RpSmallFrame* b, uint8_t* mask)
{
    int count = 0;
    for (int y = 0; y < RP_SH; y++) {
        for (int x = 0; x < RP_SW; x++) {
            int i = y * RP_SW + x;
            int gx = x + 1 < RP_SW ? abs((int)b->px[i + 1] - b->px[i]) : 0;
            int gy = y + 1 < RP_SH ? abs((int)b->px[i + RP_SW] - b->px[i]) : 0;
            int grad = gx > gy ? gx : gy;
            int diff = abs((int)b->px[i] - a->px[i]);
            int st = diff <= RP_STATIC_DIFF + grad / 4;
            mask[i] = (uint8_t)st;
            count += st;
        }
    }
    return count;
}

// Fraction of static pixels in each row (over columns [xa, xb)) and each
// column (over rows [ya, yb))
static inline void rp_static_fractions(const uint8_t* mask, int xa, int xb, int ya, int yb,
                                       float* rowFrac, float* colFrac)
{
    for (int y = 0; y < RP_SH; y++) {
        int n = 0;
        for (int x = xa; x < xb; x++) n += mask[y * RP_SW + x];
        rowFrac[y] = (float)n / (float)(xb - xa);
    }
    for (int x = 0; x < RP_SW; x++) {
        int n = 0;
        for (int y = ya; y < yb; y++) n += mask[y * RP_SW + x];
        colFrac[x] = (float)n / (float)(yb - ya);
    }
}

// Picks lines (rows or columns) in [lo, hi) whose static fraction is low at
// both line i and line i + off (so a moved sampling region stays clean too).
// "Low" is judged against the cleanest lines (20th percentile), since static
// things like a character can cover most lines: keeps lines at most
// max(5%, 1.5 x that) static. If that leaves fewer than 30% of the range,
// takes the cleanest 30%. Returns the count written to sel.
static inline int rp_select_lines(const float* frac, int total, int lo, int hi, int off, int* sel)
{
    int n = 0;
    float vals[RP_SW > RP_SH ? RP_SW : RP_SH];
    int idx[RP_SW > RP_SH ? RP_SW : RP_SH];
    for (int i = lo; i < hi; i++) {
        int j = i + off;
        if (j < 0 || j >= total) continue;
        float f = frac[i] > frac[j] ? frac[i] : frac[j];
        vals[n] = f;
        idx[n] = i;
        n++;
    }
    if (n == 0) return 0;
    // 20th percentile by partial selection
    float tmp[RP_SW > RP_SH ? RP_SW : RP_SH];
    memcpy(tmp, vals, sizeof(float) * (size_t)n);
    int q = n / 5;
    for (int i = 0; i <= q; i++) {
        int mi = i;
        for (int k = i + 1; k < n; k++) if (tmp[k] < tmp[mi]) mi = k;
        float t = tmp[i]; tmp[i] = tmp[mi]; tmp[mi] = t;
    }
    float limit = 1.5f * tmp[q];
    if (limit < 0.05f) limit = 0.05f;
    int cnt = 0;
    for (int i = 0; i < n; i++) if (vals[i] <= limit) sel[cnt++] = idx[i];
    int need = (int)(0.3 * (hi - lo));
    if (cnt < need) {
        // Take the cleanest lines instead
        for (int i = 0; i < need && i < n; i++) {
            int mi = i;
            for (int k = i + 1; k < n; k++) if (vals[k] < vals[mi]) mi = k;
            float t = vals[i]; vals[i] = vals[mi]; vals[mi] = t;
            int ti = idx[i]; idx[i] = idx[mi]; idx[mi] = ti;
        }
        cnt = need < n ? need : n;
        for (int i = 0; i < cnt; i++) sel[i] = idx[i];
    }
    return cnt;
}

// Static fraction of every column over the given rows (byColumn = 1), or of
// every row over the given columns (byColumn = 0)
static inline void rp_lines_static_in(const uint8_t* mask, const int* sel, int nSel, int byColumn, float* out)
{
    if (byColumn) {
        for (int x = 0; x < RP_SW; x++) out[x] = 0.0f;
        for (int k = 0; k < nSel; k++) {
            const uint8_t* m = mask + sel[k] * RP_SW;
            for (int x = 0; x < RP_SW; x++) out[x] += m[x];
        }
        for (int x = 0; x < RP_SW; x++) out[x] /= (float)(nSel > 0 ? nSel : 1);
    }
    else {
        for (int y = 0; y < RP_SH; y++) {
            const uint8_t* m = mask + y * RP_SW;
            int n = 0;
            for (int k = 0; k < nSel; k++) n += m[sel[k]];
            out[y] = (float)n / (float)(nSel > 0 ? nSel : 1);
        }
    }
}

// Threshold above which a row/column counts as a fixed (static) line: well
// above what's typical for this frame pair. Returns > 1 (never) when most of
// the picture is static anyway (no motion).
static inline float rp_static_line_threshold(const float* frac, int total)
{
    float tmp[RP_SW > RP_SH ? RP_SW : RP_SH];
    memcpy(tmp, frac, sizeof(float) * (size_t)total);
    int mid = total / 2;
    for (int i = 0; i <= mid; i++) {
        int mi = i;
        for (int k = i + 1; k < total; k++) if (tmp[k] < tmp[mi]) mi = k;
        float t = tmp[i]; tmp[i] = tmp[mi]; tmp[mi] = t;
    }
    float med = tmp[mid];
    if (med > 0.4f) return 2.0f;
    float thr = 2.5f * med;
    if (thr < 0.3f) thr = 0.3f;
    return thr;
}

// Zeroes profile entries whose lines (with a line of margin) are mostly static,
// e.g. the edge of a HUD bar spanning the screen, so fixed edges can't win the
// match. lineFrac[total] holds the threshold from rp_static_line_threshold.
static inline void rp_profile_drop_static(float* out, int nBins, int lo, int hi,
                                          const float* lineFrac, int total)
{
    if (!lineFrac) return;
    const float thr = lineFrac[total];
    for (int i = 0; i < nBins; i++) {
        int l0 = lo + (int)((long)i * (hi - lo) / nBins) - 1;
        int l1 = lo + (int)((long)(i + 1) * (hi - lo) / nBins) + 1;
        for (int l = l0; l <= l1; l++) {
            if (l >= 0 && l < total && lineFrac[l] > thr) { out[i] = 0.0f; break; }
        }
    }
}

// Derivative of the mean over the selected rows (each + offY) of each column
// bin in [xa, xb). colFrac (optional) blanks mostly-static columns.
static inline void rp_profile_cols(const RpSmallFrame* f, const int* rows, int nRows, int offY,
                                   int xa, int xb, int nBins, const float* colFrac, float* out)
{
    float raw[RP_FLOW_COLS > 128 ? RP_FLOW_COLS : 128];
    if (xa < 0) xa = 0;
    if (xb > RP_SW) xb = RP_SW;
    for (int i = 0; i < nBins; i++) {
        int x0 = xa + (int)((long)i * (xb - xa) / nBins), x1 = xa + (int)((long)(i + 1) * (xb - xa) / nBins);
        if (x1 <= x0) x1 = x0 + 1;
        unsigned sum = 0, n = 0;
        for (int r = 0; r < nRows; r++) {
            int y = rows[r] + offY;
            if (y < 0 || y >= RP_SH) continue;
            const uint8_t* row = f->px + y * RP_SW;
            for (int x = x0; x < x1 && x < RP_SW; x++) { sum += row[x]; n++; }
        }
        raw[i] = n ? (float)sum / n : 0.0f;
    }
    for (int i = 0; i < nBins - 1; i++) out[i] = raw[i + 1] - raw[i];
    out[nBins - 1] = 0.0f;
    rp_profile_drop_static(out, nBins, xa, xb, colFrac, RP_SW);
}

// Same for rows: mean over the selected columns (each + offX) of each row bin
// in [ya, yb). rowFrac (optional) blanks mostly-static rows.
static inline void rp_profile_rows(const RpSmallFrame* f, const int* cols, int nCols, int offX,
                                   int ya, int yb, int nBins, const float* rowFrac, float* out)
{
    float raw[RP_FLOW_ROWS];
    for (int j = 0; j < nBins; j++) {
        int y0 = ya + (int)((long)j * (yb - ya) / nBins), y1 = ya + (int)((long)(j + 1) * (yb - ya) / nBins);
        if (y1 <= y0) y1 = y0 + 1;
        unsigned sum = 0, n = 0;
        for (int y = y0; y < y1; y++) {
            if (y < 0 || y >= RP_SH) continue;
            const uint8_t* row = f->px + y * RP_SW;
            for (int c = 0; c < nCols; c++) {
                int x = cols[c] + offX;
                if (x < 0 || x >= RP_SW) continue;
                sum += row[x]; n++;
            }
        }
        raw[j] = n ? (float)sum / n : 0.0f;
    }
    for (int j = 0; j < nBins - 1; j++) out[j] = raw[j + 1] - raw[j];
    out[nBins - 1] = 0.0f;
    rp_profile_drop_static(out, nBins, ya, yb, rowFrac, RP_SH);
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

// Best shift in [lo, hi] (profile samples) of b relative to a; returns the
// peak correlation (confidence, -1..1), shift refined to sub-sample accuracy.
static inline double rp_flow_match_range(const float* a, const float* b, int n, int lo, int hi, double* outShift)
{
    if (lo > hi) { int t = lo; lo = hi; hi = t; }
    int ext = abs(lo) > abs(hi) ? abs(lo) : abs(hi);
    int border = ext + 1 + n / 16;
    double best = -2.0;
    int bestS = lo;
    for (int s = lo; s <= hi; s++) {
        double v = rp_flow_ncc(a, b, n, border, s);
        if (v > best) { best = v; bestS = s; }
    }
    double sub = 0.0;
    if (bestS > lo && bestS < hi) {
        double l = rp_flow_ncc(a, b, n, border, bestS - 1);
        double r = rp_flow_ncc(a, b, n, border, bestS + 1);
        double den = l - 2.0 * best + r;
        if (den < -1e-12) {
            sub = 0.5 * (l - r) / den;
            if (sub > 0.5) sub = 0.5;
            if (sub < -0.5) sub = -0.5;
        }
    }
    *outShift = bestS + sub;
    return best;
}

static inline double rp_flow_match(const float* a, const float* b, int n, int maxShift, double* outShift)
{
    return rp_flow_match_range(a, b, n, -maxShift, maxShift, outShift);
}

// ---------------------------------------------------------------------------
// Field-of-view detection support: motion in three vertical bands.
//
// When the camera turns, the picture doesn't slide uniformly: things near the
// left and right edges move faster than things in the center, by a factor
// 1 + (x/f)^2 where x is the distance from the center and f the focal length.
// Measuring the shift separately in a left, center and right band therefore
// reveals f, and so the game's FOV. The overall motion (already known) limits
// each band's search: the center moves about as much, the edges 0.9x to 3.6x
// as much, in the same direction. That rules out false matches in repeating
// detail (fences, tiles, grass).
// ---------------------------------------------------------------------------
#define RP_BANDS 3
#define RP_BAND_SAMPLES 128
#define RP_BAND_MAX_SHIFT 28          // samples (~0.057 widths)
#define RP_BAND_EDGE_MIN_RATIO 0.9
#define RP_BAND_EDGE_MAX_RATIO 3.6
#define RP_FOV_MIN_CENTER 0.003       // widths per frame: smaller turns aren't used for FOV
#define RP_FOV_MAX_CENTER 0.012       // ...nor bigger ones

static inline double rp_band_lo(int b) { return b == 0 ? 0.04 : (b == 1 ? 0.37 : 0.70); }
static inline double rp_band_hi(int b) { return b == 0 ? 0.30 : (b == 1 ? 0.63 : 0.96); }

// Mean of x^2 over the band, x measured from the image center in widths
static inline double rp_band_mean_sq(int b)
{
    double x1 = rp_band_lo(b) - 0.5, x2 = rp_band_hi(b) - 0.5;
    return (x2 * x2 * x2 - x1 * x1 * x1) / (3.0 * (x2 - x1));
}

typedef struct {
    double dx, dy;                  // picture motion, in frame widths (+ = right / down)
    double confX, confY;            // -1 when not measured
    double bandDx[RP_BANDS];        // band motion (widths), for FOV
    double bandConf[RP_BANDS];      // -1 when not measured
    int staticPixels;               // pixels left out as static (HUD, character...)
    double aspect;                  // frame height / width
} RpFlowResult;

// The main motion is averaged over a wide region, and in perspective the
// picture moves faster away from the center: by 1 + x^2/f^2 at distance x.
// These are the mean x^2 (and y^2, in widths) over the regions that get
// matched, used to convert to motion at the center once the FOV is known.
static inline double rp_flow_mean_sq_x(void)
{
    double border = (double)(RP_FLOW_MAX_SHIFT_COLS + 1 + RP_FLOW_COLS / 16) / RP_FLOW_COLS;
    double half = 0.5 - border;
    return half * half / 3.0;
}
static inline double rp_flow_mean_sq_y(double aspect)
{
    double border = (double)(RP_FLOW_MAX_SHIFT_ROWS + 1 + RP_FLOW_ROWS / 16) / RP_FLOW_ROWS;
    double half = (0.5 - border) * aspect;
    return half * half / 3.0;
}

// Measures how the picture moved from prev to cur. maskScratch must hold
// RP_SW * RP_SH bytes.
static inline void rp_flow_measure_pair(const RpSmallFrame* prev, const RpSmallFrame* cur,
                                        uint8_t* maskScratch, RpFlowResult* r)
{
    memset(r, 0, sizeof(*r));
    r->confX = r->confY = -1.0;
    for (int b = 0; b < RP_BANDS; b++) r->bandConf[b] = -1.0;
    if (!prev->valid || !cur->valid || prev->frameW != cur->frameW || prev->frameH != cur->frameH) return;
    const double aspect = (double)cur->frameH / (double)cur->frameW;

    r->staticPixels = rp_static_mask(prev, cur, maskScratch);
    r->aspect = aspect;

    // Regions: rows 1/6..5/6 for horizontal, columns 1/8..7/8 for vertical,
    // leaving room for pass 2 to move them with the content
    const int ya = RP_SH / 6, yb = RP_SH - RP_SH / 6;
    const int xa = RP_SW / 8, xb = RP_SW - RP_SW / 8;
    float rowFrac[RP_SH], colFrac[RP_SW];
    rp_static_fractions(maskScratch, 0, RP_SW, 0, RP_SH, rowFrac, colFrac);
    int rows[RP_SH], cols[RP_SW];
    int nRows = rp_select_lines(rowFrac, RP_SH, ya, yb, 0, rows);
    int nCols = rp_select_lines(colFrac, RP_SW, xa, xb, 0, cols);
    if (nRows == 0 || nCols == 0) return;

    // Fixed lines to blank: columns that are static *within the rows we use*
    // (e.g. a vertical HUD bar) and rows static within the columns we use
    // (e.g. a HUD strip across the top). One extra slot holds the threshold.
    float colBlank[RP_SW + 1], rowBlank[RP_SH + 1];
    rp_lines_static_in(maskScratch, rows, nRows, 1, colBlank);
    rp_lines_static_in(maskScratch, cols, nCols, 0, rowBlank);
    colBlank[RP_SW] = rp_static_line_threshold(colBlank, RP_SW);
    rowBlank[RP_SH] = rp_static_line_threshold(rowBlank, RP_SH);

    // Pass 1
    float pc[RP_FLOW_COLS], cc[RP_FLOW_COLS], pr[RP_FLOW_ROWS], cr[RP_FLOW_ROWS];
    rp_profile_cols(prev, rows, nRows, 0, 0, RP_SW, RP_FLOW_COLS, colBlank, pc);
    rp_profile_cols(cur, rows, nRows, 0, 0, RP_SW, RP_FLOW_COLS, colBlank, cc);
    rp_profile_rows(prev, cols, nCols, 0, 0, RP_SH, RP_FLOW_ROWS, rowBlank, pr);
    rp_profile_rows(cur, cols, nCols, 0, 0, RP_SH, RP_FLOW_ROWS, rowBlank, cr);
    double sx, sy;
    double cx = rp_flow_match(pc, cc, RP_FLOW_COLS, RP_FLOW_MAX_SHIFT_COLS, &sx);
    double cy = rp_flow_match(pr, cr, RP_FLOW_ROWS, RP_FLOW_MAX_SHIFT_ROWS, &sy);

    // Pass 2, in order of reliability: horizontal motion is the camera's main
    // motion and measures cleanly, so first move the vertical-motion columns
    // along with it and re-measure vertical motion; then move the
    // horizontal-motion rows with that and re-measure horizontal motion. Lines
    // are chosen to be clean at both the old and the moved position.
    int offX = (int)lround(sx * RP_SW / RP_FLOW_COLS);
    if (offX > RP_SW / 8) offX = RP_SW / 8;
    if (offX < -RP_SW / 8) offX = -RP_SW / 8;
    if (offX != 0) {
        int cols2[RP_SW];
        int nCols2 = rp_select_lines(colFrac, RP_SW, xa, xb, offX, cols2);
        if (nCols2 > 0) {
            float pr2[RP_FLOW_ROWS];
            rp_profile_rows(prev, cols2, nCols2, 0, 0, RP_SH, RP_FLOW_ROWS, rowBlank, pr2);
            rp_profile_rows(cur, cols2, nCols2, offX, 0, RP_SH, RP_FLOW_ROWS, rowBlank, cr);
            cy = rp_flow_match(pr2, cr, RP_FLOW_ROWS, RP_FLOW_MAX_SHIFT_ROWS, &sy);
        }
    }
    int offY = (int)lround(sy * RP_SH / RP_FLOW_ROWS);
    if (offY > RP_SH / 6) offY = RP_SH / 6;
    if (offY < -RP_SH / 6) offY = -RP_SH / 6;
    if (offY != 0) {
        int rows2[RP_SH];
        int nRows2 = rp_select_lines(rowFrac, RP_SH, ya, yb, offY, rows2);
        if (nRows2 > 0) {
            float pc2[RP_FLOW_COLS];
            rp_profile_cols(prev, rows2, nRows2, 0, 0, RP_SW, RP_FLOW_COLS, colBlank, pc2);
            rp_profile_cols(cur, rows2, nRows2, offY, 0, RP_SW, RP_FLOW_COLS, colBlank, cc);
            cx = rp_flow_match(pc2, cc, RP_FLOW_COLS, RP_FLOW_MAX_SHIFT_COLS, &sx);
            memcpy(rows, rows2, sizeof(int) * (size_t)nRows2);
            nRows = nRows2;
        }
        else {
            offY = 0;
        }
    }
    r->dx = sx / RP_FLOW_COLS;
    r->dy = sy / RP_FLOW_ROWS * aspect;
    r->confX = cx;
    r->confY = cy;

    // Bands, for FOV: only moderate, clear horizontal turns
    if (fabs(r->dx) < RP_FOV_MIN_CENTER || fabs(r->dx) > RP_FOV_MAX_CENTER || cx < 0.5) return;
    (void)nRows;
    for (int b = 0; b < RP_BANDS; b++) {
        int bxa = (int)(rp_band_lo(b) * RP_SW), bxb = (int)(rp_band_hi(b) * RP_SW);
        // Clean rows chosen for this band alone: a small static thing (the
        // crosshair, a minimap) is a big part of one narrow band
        float bandRowFrac[RP_SH], unusedCols[RP_SW];
        rp_static_fractions(maskScratch, bxa, bxb, 0, RP_SH, bandRowFrac, unusedCols);
        int bandRows[RP_SH];
        int nBandRows = rp_select_lines(bandRowFrac, RP_SH, ya, yb, offY, bandRows);
        if (nBandRows == 0) continue;
        float pb[RP_BAND_SAMPLES], cb[RP_BAND_SAMPLES];
        rp_profile_cols(prev, bandRows, nBandRows, 0, bxa, bxb, RP_BAND_SAMPLES, NULL, pb);
        rp_profile_cols(cur, bandRows, nBandRows, offY, bxa, bxb, RP_BAND_SAMPLES, NULL, cb);
        double perSample = (rp_band_hi(b) - rp_band_lo(b)) / RP_BAND_SAMPLES;   // widths
        double c = r->dx / perSample;
        double rLo = (b == 1) ? 0.75 : RP_BAND_EDGE_MIN_RATIO;
        double rHi = (b == 1) ? 1.35 : RP_BAND_EDGE_MAX_RATIO;
        // Search window in the direction of motion only, never including "no motion"
        int slack = 1 + (int)(0.1 * fabs(c));
        int lo = (int)floor(c * (c > 0 ? rLo : rHi)) - slack;
        int hi = (int)ceil(c * (c > 0 ? rHi : rLo)) + slack;
        if (c > 0 && lo < 1) lo = 1;
        if (c < 0 && hi > -1) hi = -1;
        if (lo < -RP_BAND_MAX_SHIFT) lo = -RP_BAND_MAX_SHIFT;
        if (hi > RP_BAND_MAX_SHIFT) hi = RP_BAND_MAX_SHIFT;
        if (lo > hi) continue;
        double sh;
        r->bandConf[b] = rp_flow_match_range(pb, cb, RP_BAND_SAMPLES, lo, hi, &sh);
        r->bandDx[b] = sh * perSample;
    }
}

// ---------------------------------------------------------------------------
// HUD detection.
//
// While the camera turns, the game world moves but HUD elements (minimap,
// ammo, health) stay put. On a small copy of each frame we look, cell by cell,
// for detail that doesn't change while the picture as a whole moves. Large
// static regions (your own character or weapon, which also stay fixed on screen
// in third/first person) are ignored: only small elements count as HUD, and the
// crosshair area in the center doesn't limit anything.
// ---------------------------------------------------------------------------
#define RP_HUD_W 256
#define RP_HUD_H 144
#define RP_HUD_CX 64            // 4x4-pixel cells: 1.6% x 2.8% of the screen
#define RP_HUD_CY 36
#define RP_HUD_MIN_MOTION 0.006 // widths of picture motion to count a frame (~1.5 px here)
#define RP_HUD_TEXTURE 5.0f     // min mean gradient for a cell to be judged
#define RP_HUD_MAX_ELEMENT 0.04 // components bigger than 4% of the screen aren't HUD

#if (RP_HUD_W * 2 != RP_SW) || (RP_HUD_H * 2 != RP_SH)
#error "HUD image must be half the working copy size"
#endif

typedef struct {
    uint8_t prev[RP_HUD_H * RP_HUD_W];
    int havePrev;
    float staticVotes[RP_HUD_CY * RP_HUD_CX];
    float judged[RP_HUD_CY * RP_HUD_CX];
    int framesUsed;
} RpHudAccum;

typedef struct {
    int ok;                      // enough frames were analyzed
    int elements;                // HUD elements found
    float maxMarginPct;          // largest border that keeps them all on screen (0 = no limit)
    uint64_t mask[RP_HUD_CY];    // HUD cells (bit x of row y)
} RpHudResult;

static inline void rp_hud_reset(RpHudAccum* a)
{
    memset(a, 0, sizeof(*a));
}

// HUD image (RP_HUD_W x RP_HUD_H) from the working copy, by 2x2 averaging
static inline void rp_hud_from_small(const RpSmallFrame* f, uint8_t* out)
{
    for (int y = 0; y < RP_HUD_H; y++) {
        for (int x = 0; x < RP_HUD_W; x++) {
            const uint8_t* p = f->px + (y * 2) * RP_SW + x * 2;
            out[y * RP_HUD_W + x] = (uint8_t)((p[0] + p[1] + p[RP_SW] + p[RP_SW + 1] + 2) / 4);
        }
    }
}

// Adds one frame (already downsampled). motionWidths: how far the picture moved
// since the previous frame (from rp_flow_measure).
static inline void rp_hud_add(RpHudAccum* a, const uint8_t* small, double motionWidths)
{
    if (a->havePrev && motionWidths >= RP_HUD_MIN_MOTION) {
        a->framesUsed++;
        for (int cy = 0; cy < RP_HUD_CY; cy++) {
            for (int cx = 0; cx < RP_HUD_CX; cx++) {
                float tex = 0, chg = 0;
                int n = 0;
                for (int y = cy * 4; y < cy * 4 + 4; y++) {
                    for (int x = cx * 4; x < cx * 4 + 4; x++) {
                        int i = y * RP_HUD_W + x;
                        int gx = x + 1 < RP_HUD_W ? abs((int)small[i + 1] - small[i]) : 0;
                        int gy = y + 1 < RP_HUD_H ? abs((int)small[i + RP_HUD_W] - small[i]) : 0;
                        tex += (float)(gx + gy);
                        chg += (float)abs((int)small[i] - a->prev[i]);
                        n++;
                    }
                }
                tex /= n;
                chg /= n;
                if (tex >= RP_HUD_TEXTURE) {
                    int c = cy * RP_HUD_CX + cx;
                    a->judged[c] += 1.0f;
                    if (chg < 0.3f * tex + 1.5f) a->staticVotes[c] += 1.0f;
                }
            }
        }
    }
    memcpy(a->prev, small, sizeof(a->prev));
    a->havePrev = 1;
}

static inline void rp_hud_result(const RpHudAccum* a, RpHudResult* r)
{
    memset(r, 0, sizeof(*r));
    if (a->framesUsed < 20) return;
    r->ok = 1;

    // Static cells
    uint8_t hud[RP_HUD_CY * RP_HUD_CX];
    for (int c = 0; c < RP_HUD_CY * RP_HUD_CX; c++) {
        hud[c] = (a->judged[c] >= 8.0f && a->staticVotes[c] >= 0.8f * a->judged[c]) ? 1 : 0;
    }
    // Connected components (8-neighbour); keep only small ones away from the center
    int16_t stack[RP_HUD_CY * RP_HUD_CX];
    uint8_t seen[RP_HUD_CY * RP_HUD_CX];
    memset(seen, 0, sizeof(seen));
    const int maxCells = (int)(RP_HUD_MAX_ELEMENT * RP_HUD_CY * RP_HUD_CX);
    // Smallest distance (fraction of width/height) from any HUD element to each edge
    double dL = 1.0, dR = 1.0, dT = 1.0, dB = 1.0;
    for (int start = 0; start < RP_HUD_CY * RP_HUD_CX; start++) {
        if (!hud[start] || seen[start]) continue;
        int sp = 0, count = 0;
        int minX = RP_HUD_CX, maxX = -1, minY = RP_HUD_CY, maxY = -1;
        int16_t members[RP_HUD_CY * RP_HUD_CX];
        stack[sp++] = (int16_t)start;
        seen[start] = 1;
        while (sp > 0) {
            int c = stack[--sp];
            members[count++] = (int16_t)c;
            int x = c % RP_HUD_CX, y = c / RP_HUD_CX;
            if (x < minX) minX = x;
            if (x > maxX) maxX = x;
            if (y < minY) minY = y;
            if (y > maxY) maxY = y;
            // Cells up to one empty cell apart belong to the same element
            // (fine text and icons leave gaps)
            for (int dy = -2; dy <= 2; dy++) {
                for (int dxn = -2; dxn <= 2; dxn++) {
                    int nx = x + dxn, ny = y + dy;
                    if (nx < 0 || ny < 0 || nx >= RP_HUD_CX || ny >= RP_HUD_CY) continue;
                    int nc = ny * RP_HUD_CX + nx;
                    if (hud[nc] && !seen[nc]) { seen[nc] = 1; stack[sp++] = (int16_t)nc; }
                }
            }
        }
        if (count > maxCells) continue;   // character / weapon model, not HUD
        // Elements entirely in the middle third (crosshair etc.) never limit the crop
        double cxl = (double)minX / RP_HUD_CX, cxr = (double)(maxX + 1) / RP_HUD_CX;
        double cyt = (double)minY / RP_HUD_CY, cyb = (double)(maxY + 1) / RP_HUD_CY;
        if (cxl > 0.33 && cxr < 0.67 && cyt > 0.33 && cyb < 0.67) continue;
        r->elements++;
        for (int k = 0; k < count; k++) {
            int x = members[k] % RP_HUD_CX, y = members[k] / RP_HUD_CX;
            r->mask[y] |= (uint64_t)1 << x;
        }
        // Pad by one cell: a cell only partly covered by the element may not
        // have been detected, so the element can reach one cell further. This
        // keeps the limit on the safe side.
        double padX = 1.0 / RP_HUD_CX, padY = 1.0 / RP_HUD_CY;
        double el = cxl - padX, er = 1.0 - cxr - padX, et = cyt - padY, eb = 1.0 - cyb - padY;
        if (el < dL) dL = el;
        if (er < dR) dR = er;
        if (et < dT) dT = et;
        if (eb < dB) dB = eb;
    }
    if (r->elements == 0) return;   // no limit
    double m = dL;
    if (dR < m) m = dR;
    if (dT < m) m = dT;
    if (dB < m) m = dB;
    if (m < 0.0) m = 0.0;
    r->maxMarginPct = (float)(m * 100.0);
    if (r->maxMarginPct < 0.01f) r->maxMarginPct = 0.01f;   // touches an edge: any crop cuts it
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
    float bandDx[RP_BANDS];     // horizontal motion in the left/center/right bands
    float bandConf[RP_BANDS];   // -1 when not measured
} RpCalFrame;

typedef struct {
    int active;
    uint64_t startUs;
    float aspect;                // frame height / width (0 = unknown)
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
    c->aspect = 0.0f;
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
    for (int b = 0; b < RP_BANDS; b++) { f->bandDx[b] = 0.0f; f->bandConf[b] = -1.0f; }
}

static inline void rp_cal_add_frame_bands(RpCalib* c, uint64_t t0Us, uint64_t t1Us,
                                          double dx, double dy, double confX, double confY,
                                          const double bandDx[RP_BANDS], const double bandConf[RP_BANDS])
{
    int before = c->nFrames;
    rp_cal_add_frame(c, t0Us, t1Us, dx, dy, confX, confY);
    if (c->nFrames == before) return;
    RpCalFrame* f = &c->frames[c->nFrames - 1];
    for (int b = 0; b < RP_BANDS; b++) { f->bandDx[b] = (float)bandDx[b]; f->bandConf[b] = (float)bandConf[b]; }
}

// Adds a frame straight from a motion measurement
static inline void rp_cal_add_flow(RpCalib* c, uint64_t t0Us, uint64_t t1Us, const RpFlowResult* f)
{
    rp_cal_add_frame_bands(c, t0Us, t1Us, f->dx, f->dy, f->confX, f->confY, f->bandDx, f->bandConf);
    if (f->aspect > 0.0) c->aspect = (float)f->aspect;
}

// ---------------------------------------------------------------------------
// FOV estimate from band motion. Returns the horizontal FOV in degrees, or -1
// if there wasn't enough clear, moderate turning to tell.
// ---------------------------------------------------------------------------
#define RP_FOV_MIN_FRAMES 40

static inline double rp_cal_estimate_fov(const RpCalib* c, int* framesUsed)
{
    // Per-frame edge/center speed ratio; the median is robust to the odd
    // frame where something moved through the picture
    static float ratios[RP_CAL_MAX_FRAMES];
    int n = 0;
    for (int i = 0; i < c->nFrames; i++) {
        const RpCalFrame* f = &c->frames[i];
        if (f->bandConf[0] < 0.8f || f->bandConf[1] < 0.8f || f->bandConf[2] < 0.8f) continue;
        double cdx = f->bandDx[1];
        if (fabs(cdx) < RP_FOV_MIN_CENTER * 0.75 || fabs(cdx) > RP_FOV_MAX_CENTER * 1.35) continue;
        double kL = f->bandDx[0] / cdx, kR = f->bandDx[2] / cdx;
        if (kL <= 0.0 || kR <= 0.0) continue;
        if (fabs(kL - kR) > 0.35 * (kL + kR) / 2.0) continue;   // left and right disagree
        ratios[n++] = (float)((kL + kR) / 2.0);
    }
    if (framesUsed) *framesUsed = n;
    if (n < RP_FOV_MIN_FRAMES) return -1.0;
    int mid = n / 2;
    for (int i = 0; i <= mid; i++) {
        int mi = i;
        for (int k = i + 1; k < n; k++) if (ratios[k] < ratios[mi]) mi = k;
        float t = ratios[i]; ratios[i] = ratios[mi]; ratios[mi] = t;
    }
    double k = ratios[mid];
    double mE = 0.5 * (rp_band_mean_sq(0) + rp_band_mean_sq(2)), mC = rp_band_mean_sq(1);
    // Edge/center speed ratio k = (1 + mE/f^2) / (1 + mC/f^2)  ->  f^2 = (mE - k mC) / (k - 1)
    if (k <= 1.01) return -1.0;
    double f2 = (mE - k * mC) / (k - 1.0);
    if (!(f2 > 0.0)) return -1.0;
    double fov = 2.0 * atan(0.5 / sqrt(f2)) * 180.0 / RP_PI;
    if (fov < 30.0 || fov > 150.0) return -1.0;
    return fov;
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

// ---------------------------------------------------------------------------
// Full auto-setup: FOV, speeds/curve/latency, HUD, border needed, and the
// zoom / wide-FOV decision, with a plain-language summary.
// ---------------------------------------------------------------------------
#define RP_WIDE_AUTO_MIN_DEG 4.0   // game FOV this much above the usual one = wide-FOV mode

typedef struct {
    RpCalResult fit;
    int   fovOk;
    float fovDeg;              // detected game FOV
    int   fovFrames;
    RpHudResult hud;
    float neededPct;           // border the calibration's turning needed (95th percentile)
    float allowedPct;          // largest border that keeps the HUD on screen (15 if no HUD limit)
    int   wideAuto;            // wide FOV switched on: game FOV raised above the usual view
    float viewFovDeg;          // the usual view (what the screen shows in wide FOV mode)
    float baseFovDeg;          // usual FOV to remember for this game
    int   recommendGameFov;    // suggested in-game FOV for full corrections (0 = none needed)
    char  summary[640];
} RpCalFullResult;

// 95th percentile of the border needed during calibration, using the fitted
// settings, the latency window and free space around the video.
static inline float rp_cal_needed_pct(const RpCalib* c, const RpConfig* cfg, double windowMs,
                                      double freeX, double freeY)
{
    if (c->nStick == 0 || windowMs <= 0.0) return 0.0f;
    uint64_t t0 = c->startUs, t1 = c->stick[c->nStick - 1].tUs;
    if (t1 <= t0 + 1000000) t1 = t0 + RP_CAL_DURATION_US;
    int N = (int)((t1 - t0) / 1000) + 2;
    if (N < 100 || N > 200000) return 0.0f;
    double* px = (double*)malloc(sizeof(double) * (size_t)(N + 1));
    double* py = (double*)malloc(sizeof(double) * (size_t)(N + 1));
    float* vals = (float*)malloc(sizeof(float) * (size_t)N);
    if (!px || !py || !vals) { free(px); free(py); free(vals); return 0.0f; }
    float vx = c->initX, vy = c->initY;
    int k = 0;
    px[0] = 0; py[0] = 0;
    for (int i = 0; i < N; i++) {
        uint64_t t = t0 + (uint64_t)i * 1000;
        while (k < c->nStick && c->stick[k].tUs <= t) { vx = c->stick[k].x; vy = c->stick[k].y; k++; }
        float ox, oy;
        rp_apply_curve(cfg, vx, vy, &ox, &oy);
        px[i + 1] = px[i] + ox * cfg->yawSpeedDeg * 0.001;
        py[i + 1] = py[i] + oy * cfg->pitchSpeedDeg * 0.001;
    }
    int W = (int)windowMs;
    if (W < 1) W = 1;
    int nv = 0;
    for (int i = W; i < N; i += 8) {
        double yaw = px[i] - px[i - W], pitch = py[i] - py[i - W];
        if (rp_needed_margin(cfg, yaw, pitch) <= 0.002) continue;   // only while turning
        vals[nv++] = (float)(rp_needed_margin_ex(cfg, yaw, pitch, freeX, freeY) * 100.0);
    }
    float result = 0.0f;
    if (nv > 0) {
        // 95th percentile by partial selection sort (nv is small)
        int target = (int)(nv * 0.95);
        if (target >= nv) target = nv - 1;
        for (int i = 0; i <= target; i++) {
            int mi = i;
            for (int j = i + 1; j < nv; j++) if (vals[j] < vals[mi]) mi = j;
            float tmp = vals[i]; vals[i] = vals[mi]; vals[mi] = tmp;
        }
        result = vals[target] * 1.1f;
    }
    free(px); free(py); free(vals);
    return result;
}

// Game FOV that would give a border of marginPct around the given view FOV
static inline float rp_wide_fov_for_margin(float viewDeg, float marginPct)
{
    double s = 1.0 + 2.0 * marginPct / 100.0;
    double g = 2.0 * atan(s * tan(viewDeg * RP_PI / 360.0)) * 180.0 / RP_PI;
    return (float)g;
}

static inline void rp_cal_full(const RpCalib* c, const RpHudAccum* hud, const RpConfig* prev,
                               double windowMs, double freeX, double freeY, RpCalFullResult* r)
{
    memset(r, 0, sizeof(*r));
    char line[200];
    size_t used = 0;
#define RP_SUMMARY(...) do { snprintf(line, sizeof(line), __VA_ARGS__); \
        size_t _l = strlen(line); \
        if (used + _l + 2 < sizeof(r->summary)) { \
            if (used) r->summary[used++] = '\n'; \
            memcpy(r->summary + used, line, _l); used += _l; r->summary[used] = 0; } } while (0)

    // 1. FOV
    double fov = rp_cal_estimate_fov(c, &r->fovFrames);
    r->fovOk = fov > 0.0;
    r->fovDeg = r->fovOk ? (float)fov : prev->hfovDeg;

    // 2. Speeds, curve, deadzone, latency (with the detected FOV). The measured
    // motion is averaged over a wide part of the picture, where perspective
    // makes it a bit faster than at the center; convert it to center motion.
    RpCalib* cc = (RpCalib*)malloc(sizeof(RpCalib));
    if (!cc) {
        snprintf(r->summary, sizeof(r->summary), "Out of memory.");
        return;
    }
    memcpy(cc, c, sizeof(RpCalib));
    {
        double fW = 0.5 / tan(r->fovDeg * RP_PI / 360.0);
        double aspect = c->aspect > 0.0f ? c->aspect : 9.0 / 16.0;
        double kx = 1.0 + rp_flow_mean_sq_x() / (fW * fW);
        double ky = 1.0 + rp_flow_mean_sq_y(aspect) / (fW * fW);
        // How much the wide-area motion exceeds center motion depends on where
        // the detail is (edges look stretched in perspective and count for
        // less), so measure it: compare with the center band, which has almost
        // no perspective effect, over the session. Theory is the fallback.
        {
            static float ratios[RP_CAL_MAX_FRAMES];
            int n = 0;
            for (int i = 0; i < c->nFrames; i++) {
                const RpCalFrame* f = &c->frames[i];
                if (f->bandConf[1] < 0.8f || f->confX < 0.8f) continue;
                if (fabs(f->bandDx[1]) < RP_FOV_MIN_CENTER * 0.75) continue;
                double q = f->dx / f->bandDx[1];
                if (q > 0.7 && q < 2.0) ratios[n++] = (float)q;
            }
            if (n >= RP_FOV_MIN_FRAMES) {
                int mid = n / 2;
                for (int i = 0; i <= mid; i++) {
                    int mi = i;
                    for (int k = i + 1; k < n; k++) if (ratios[k] < ratios[mi]) mi = k;
                    float t = ratios[i]; ratios[i] = ratios[mi]; ratios[mi] = t;
                }
                // main = center * kx, band = center * (1 + mC/f^2)  ->  kx = ratio * (1 + mC/f^2)
                kx = ratios[mid] * (1.0 + rp_band_mean_sq(1) / (fW * fW));
                // Vertical motion is measured over a similar wide region; scale its
                // perspective factor by what we learned horizontally
                double kxTheory = 1.0 + rp_flow_mean_sq_x() / (fW * fW);
                ky = 1.0 + (ky - 1.0) * (kx - 1.0) / (kxTheory - 1.0 > 1e-9 ? kxTheory - 1.0 : 1.0);
            }
        }
        for (int i = 0; i < cc->nFrames; i++) {
            cc->frames[i].dx = (float)(cc->frames[i].dx / kx);
            cc->frames[i].dy = (float)(cc->frames[i].dy / ky);
        }
    }
    rp_cal_fit(cc, r->fovDeg, &r->fit);
    RP_SUMMARY("%s", r->fit.message);
    if (!r->fit.ok) {
        free(cc);
        return;
    }
    if (r->fovOk) {
        snprintf(line, sizeof(line), "Game FOV: %.0f deg (detected)", r->fovDeg);
    }
    else {
        snprintf(line, sizeof(line), "Game FOV: %.0f deg (couldn't detect; set it in the menu if wrong)", r->fovDeg);
    }
    {
        size_t l = strlen(line);
        if (used + l + 2 < sizeof(r->summary)) { r->summary[used++] = '\n'; memcpy(r->summary + used, line, l); used += l; r->summary[used] = 0; }
    }

    // 3. HUD
    if (hud) rp_hud_result(hud, &r->hud);
    r->allowedPct = RP_AZ_MAX_PCT;
    if (r->hud.ok && r->hud.elements > 0 && r->hud.maxMarginPct < r->allowedPct) r->allowedPct = r->hud.maxMarginPct;

    // 4. Usual FOV and wide-FOV mode
    float base = prev->baseFovDeg;
    r->baseFovDeg = base;
    if (r->fovOk) {
        if (base > 0.0f && r->fovDeg >= base + RP_WIDE_AUTO_MIN_DEG) {
            r->wideAuto = 1;
            r->viewFovDeg = base;
        }
        else {
            r->baseFovDeg = r->fovDeg;   // first detection, or the player changed their usual FOV
        }
    }
    else if (rp_wide_fov_active(prev)) {
        r->wideAuto = 1;                 // keep the existing wide-FOV setup
        r->viewFovDeg = prev->viewFovDeg;
    }

    // 5. Border needed, with the new settings
    RpConfig cfg = *prev;
    rp_cal_apply(&r->fit, &cfg);
    cfg.hfovDeg = r->fovDeg;
    cfg.edgeZoom = 1;
    cfg.viewFovDeg = 0.0f;
    r->neededPct = rp_cal_needed_pct(cc, &cfg, windowMs, freeX, freeY);
    free(cc);

    // 6. Summary and recommendation
#define RP_SUMMARY2(...) do { snprintf(line, sizeof(line), __VA_ARGS__); \
        size_t _l = strlen(line); \
        if (used + _l + 2 < sizeof(r->summary)) { \
            r->summary[used++] = '\n'; memcpy(r->summary + used, line, _l); used += _l; r->summary[used] = 0; } } while (0)
    if (!r->hud.ok) RP_SUMMARY2("HUD: not enough turning to check");
    else if (r->hud.elements == 0) RP_SUMMARY2("HUD: nothing near the edges");
    else if (r->allowedPct < 1.0f) RP_SUMMARY2("HUD: %d element%s at the screen edge, so zoom is off to keep %s visible",
                     r->hud.elements, r->hud.elements == 1 ? "" : "s", r->hud.elements == 1 ? "it" : "them");
    else RP_SUMMARY2("HUD: %d element%s found; zoom kept under %.1f%% so %s stay%s on screen",
                     r->hud.elements, r->hud.elements == 1 ? "" : "s", r->allowedPct,
                     r->hud.elements == 1 ? "it" : "they", r->hud.elements == 1 ? "s" : "");

    float view = r->wideAuto ? r->viewFovDeg : r->fovDeg;
    if (r->wideAuto) {
        RpConfig w = cfg;
        w.hfovDeg = r->fovDeg;
        w.viewFovDeg = r->viewFovDeg;
        RpTransform t = rp_compute_transform(&w, 0.0, 0.0, 1.0, 1.0);
        float border = (float)((t.scale - 1.0) * 50.0);
        RP_SUMMARY2("Wide FOV ON: showing %.0f of %.0f deg, %.0f%% border, nothing cut off",
                    r->viewFovDeg, r->fovDeg, border);
        if (border + 0.5f < r->neededPct) {
            r->recommendGameFov = (int)ceil(rp_wide_fov_for_margin(view, r->neededPct));
            if (r->recommendGameFov > 150) r->recommendGameFov = 150;
            RP_SUMMARY2("Tip: game FOV %d would cover even your fastest turns", r->recommendGameFov);
        }
    }
    else if (r->neededPct > r->allowedPct + 0.5f) {
        r->recommendGameFov = (int)ceil(rp_wide_fov_for_margin(view, r->neededPct));
        if (r->recommendGameFov > 150) r->recommendGameFov = 150;
        RP_SUMMARY2("Needs ~%.0f%% border, HUD allows %.0f%%. For full corrections, set the game's FOV to %d",
                    r->neededPct, r->allowedPct, r->recommendGameFov);
        RP_SUMMARY2("and calibrate again: wide FOV turns on by itself, nothing cut off.");
    }
    else {
        RP_SUMMARY2("Auto zoom covers this game (needs about %.0f%%)", r->neededPct < 2.0f ? 2.0f : r->neededPct);
    }
#undef RP_SUMMARY
#undef RP_SUMMARY2
}

// Applies everything from a successful full calibration
static inline void rp_cal_apply_full(const RpCalFullResult* r, RpConfig* c)
{
    if (!r->fit.ok) return;
    rp_cal_apply(&r->fit, c);
    c->hfovDeg = r->fovDeg;
    if (r->baseFovDeg > 0.0f) c->baseFovDeg = r->baseFovDeg;
    if (r->hud.ok) c->hudMaxPct = r->hud.elements > 0 ? r->hud.maxMarginPct : 0.0f;
    if (r->wideAuto) c->viewFovDeg = r->viewFovDeg;
    else if (r->fovOk) c->viewFovDeg = 0.0f;
    if (c->autoMargin && c->hudMaxPct > 0.0f && c->marginPct > rp_az_max_pct(c)) {
        c->marginPct = rp_az_max_pct(c);   // never start above the HUD limit
    }
    rp_config_sanitize(c);
}

#ifdef __cplusplus
}
#endif

#endif // REPROJECTION_CALIB_H
