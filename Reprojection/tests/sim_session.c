// Play-session simulator for the reprojection core (5 minutes by default,
// 10 minutes with -DS_SECONDS=600).
//
// One continuous session, like real use:
//   0-5 s     stream starts, default (untuned) settings
//   5-17 s    player runs Auto-calibrate (looks around), result applied
//   17-90 s   calm exploring on good home Wi-Fi
//   90-180 s  mixed play while Wi-Fi gets busy (more jitter, spikes)
//   180-300 s intense fighting (fast flicks) back on good Wi-Fi
// 10-minute sessions continue:
//   300-390 s calm exploring on busy Wi-Fi
//   390-480 s mixed play on bad Wi-Fi (a couple of rooms from the router)
//   480-600 s intense fighting back on good Wi-Fi
// The PC's and phone's clocks drift apart (40 ppm) the whole time.
//
// Camera error = angle on screen vs the angle with an instant response to the
// stick (no streaming lag and no game lag). Reports, every 30 s: camera error
// with and without reprojection, the zoom
// auto zoom chose, and whether the zoom ever changed during a turn. Compares
// auto zoom with fixed 6% and with the best fixed setting in hindsight.
// Exits non-zero if anything is off.
//
// Build & run:
//   cc -std=gnu99 -O2 -Wall -Wextra -o /tmp/rp_session Reprojection/tests/sim_session.c -lm && /tmp/rp_session

#include "../../Limelight/Stream/ReprojectionCalib.h"

#include <stdlib.h>

#ifndef S_SECONDS
#define S_SECONDS 300
#endif
#define S_MS (S_SECONDS * 1000)
#define S_CTRL_US 4000
#define S_GAME_LAG_MS 8.0
#define S_FPS 60
#define S_HZ 120
#define S_CAL_START_US 5000000ULL
#define S_WINDOW_S 30

static uint64_t g_rng;
static double urand(void)
{
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17;
    return (double)(g_rng >> 11) / 9007199254740992.0;
}
static double exprand(double mean) { return -mean * log(1.0 - urand()); }
static double gauss(double sd)
{
    double u = urand() + 1e-12, v = urand();
    return sd * sqrt(-2.0 * log(u)) * cos(2 * RP_PI * v);
}

// ------------------------------------------------------------ session phases
typedef struct { double oneWayMs, jitterMs, spikeProb, spikeMaxMs; } Net;

static Net net_at(double tMs)
{
    Net good = { 3.0, 1.0, 0.02, 25.0 };
    Net busy = { 6.0, 3.0, 0.06, 40.0 };
    Net bad  = { 10.0, 5.0, 0.10, 60.0 };
    if (tMs >= 90000 && tMs < 180000) return busy;
    if (tMs >= 300000 && tMs < 390000) return busy;
    if (tMs >= 390000 && tMs < 480000) return bad;
    return good;
}

// 0 = calm, 1 = mixed, 2 = intense (calibration handled separately)
static int style_at(double tS)
{
    if (tS < 90) return 0;
    if (tS < 180) return 1;
    if (tS < 300) return 2;
    if (tS < 390) return 0;
    if (tS < 480) return 1;
    return 2;
}

static const char* phase_name(double tS)
{
    if (tS < 5) return "start (untuned)";
    if (tS < 17) return "auto-calibrating";
    if (tS < 90) return "calm, good Wi-Fi";
    if (tS < 180) return "mixed, busy Wi-Fi";
    if (tS < 300) return "intense, good Wi-Fi";
    if (tS < 390) return "calm, busy Wi-Fi";
    if (tS < 480) return "mixed, BAD Wi-Fi";
    return "intense, good Wi-Fi";
}

static float g_sx[S_MS + 1], g_sy[S_MS + 1];
static float g_hx[S_MS + 1], g_hy[S_MS + 1];   // stick as the PC sees it (delayed reports)
static float g_lx[S_MS + 1], g_ly[S_MS + 1];   // stick as a local game sees it (reports, no delay)
static double g_localYaw[S_MS + 1], g_localPitch[S_MS + 1];
static double g_hostYaw[S_MS + 1], g_hostPitch[S_MS + 1];

static void fill(int* t, int len, float x, float y, int rampMs)
{
    for (int i = 0; i < len && *t <= S_MS; i++, (*t)++) {
        float r = (rampMs > 0 && i < rampMs) ? (float)i / rampMs : 1.0f;
        g_sx[*t] = x * r;
        g_sy[*t] = y * r;
    }
}

static void gen_stick(void)
{
    int t = 0;
    while (t <= S_MS) {
        double ts = t / 1000.0;
        double r = urand();
        float sgn = urand() < 0.5 ? -1.0f : 1.0f;
        float vy = (float)((urand() - 0.5) * 0.5);   // some vertical in everything
        if (ts >= 5 && ts < 17) {
            // Calibration: turn around at varied speeds, both axes, with stops
            if (r < 0.15) fill(&t, 150 + (int)(urand() * 250), 0, 0, 0);
            else fill(&t, 200 + (int)(urand() * 500), sgn * (float)(0.2 + 0.8 * urand()),
                      (float)((urand() - 0.5) * 1.4), 40);
        }
        else if (style_at(ts) == 0) {
            // Calm exploring: slow looks, tracking, rests
            if (r < 0.45) fill(&t, 300 + (int)(urand() * 1200), 0, 0, 0);
            else if (r < 0.80) fill(&t, 500 + (int)(urand() * 1500), sgn * (float)(0.2 + 0.4 * urand()), vy * 0.5f, 120);
            else {
                int len = 1000 + (int)(urand() * 2000);
                double f = 0.3 + urand() * 0.8;
                for (int i = 0; i < len && t <= S_MS; i++, t++) {
                    g_sx[t] = (float)(0.45 * sin(2 * RP_PI * f * i / 1000.0));
                    g_sy[t] = (float)(0.2 * sin(2 * RP_PI * f * 0.7 * i / 1000.0));
                }
            }
        }
        else if (style_at(ts) == 1) {
            // Mixed
            if (r < 0.30) fill(&t, 200 + (int)(urand() * 800), 0, 0, 0);
            else if (r < 0.60) fill(&t, 60 + (int)(urand() * 240), sgn * (float)(0.7 + 0.3 * urand()), vy, 0);
            else fill(&t, 400 + (int)(urand() * 1600), sgn * (float)(0.3 + 0.7 * urand()), vy, 80);
        }
        else {
            // Intense: lots of fast flicks and snap turns, short rests
            if (r < 0.20) fill(&t, 80 + (int)(urand() * 300), 0, 0, 0);
            else if (r < 0.70) fill(&t, 50 + (int)(urand() * 200), sgn * (float)(0.8 + 0.2 * urand()), vy * 1.5f, 0);
            else fill(&t, 200 + (int)(urand() * 800), sgn * (float)(0.6 + 0.4 * urand()), vy, 40);
        }
    }
}

// ------------------------------------------------------------ inputs & host
static int g_nRep;
static uint64_t* g_repUs;
static float *g_repX, *g_repY;

static void deliver_inputs(void)
{
    g_nRep = S_MS * 1000 / S_CTRL_US + 1;
    g_repUs = malloc(sizeof(uint64_t) * g_nRep);
    g_repX = malloc(sizeof(float) * g_nRep);
    g_repY = malloc(sizeof(float) * g_nRep);
    double* arr = malloc(sizeof(double) * g_nRep);
    double last = 0;
    for (int k = 0; k < g_nRep; k++) {
        uint64_t tUs = (uint64_t)k * S_CTRL_US + 1;
        int ms = (int)(tUs / 1000);
        g_repUs[k] = tUs;
        g_repX[k] = g_sx[ms];
        g_repY[k] = g_sy[ms];
        Net n = net_at(ms);
        double a = tUs / 1000.0 + n.oneWayMs + exprand(n.jitterMs * 0.5);
        if (a < last) a = last;
        last = a;
        arr[k] = a;
    }
    int k = 0, kl = 0;
    float hx = 0, hy = 0, lx = 0, ly = 0;
    for (int ms = 0; ms <= S_MS; ms++) {
        while (k < g_nRep && arr[k] <= ms) { hx = g_repX[k]; hy = g_repY[k]; k++; }
        g_hx[ms] = hx; g_hy[ms] = hy;
        // Playing locally, the game reads the same controller reports, just without the network
        while (kl < g_nRep && g_repUs[kl] <= (uint64_t)ms * 1000) { lx = g_repX[kl]; ly = g_repY[kl]; kl++; }
        g_lx[ms] = lx; g_ly[ms] = ly;
    }
    free(arr);
}

static void integrate_cameras(const RpConfig* truth)
{
    double ly = 0, lp = 0, hy = 0, hp = 0;
    for (int ms = 0; ms <= S_MS; ms++) {
        g_localYaw[ms] = ly; g_localPitch[ms] = lp;
        g_hostYaw[ms] = hy; g_hostPitch[ms] = hp;
        float ox, oy;
        rp_apply_curve(truth, g_lx[ms], g_ly[ms], &ox, &oy);
        ly += ox * truth->yawSpeedDeg / 1000.0;
        lp += oy * truth->pitchSpeedDeg / 1000.0;
        rp_apply_curve(truth, g_hx[ms], g_hy[ms], &ox, &oy);
        hy += ox * truth->yawSpeedDeg / 1000.0;
        hp += oy * truth->pitchSpeedDeg / 1000.0;
    }
}

static double lerp_at(const double* a, double tMs)
{
    if (tMs <= 0) return a[0];
    if (tMs >= S_MS) return a[S_MS];
    int i = (int)tMs;
    double f = tMs - i;
    return a[i] * (1 - f) + a[i + 1] * f;
}

typedef struct {
    uint64_t recvUs, ptsUs, readyUs;
    double hostMs, yaw, pitch;
} Frame;

static Frame* g_fr;
static int g_nFr;

static void make_frames(void)
{
    g_nFr = (S_SECONDS - 1) * S_FPS;
    g_fr = calloc((size_t)g_nFr, sizeof(Frame));
    const int64_t offUs = 987654321;
    const double driftPpm = 40.0;
    double lastReady = 0;
    for (int k = 0; k < g_nFr; k++) {
        double cap = 300.0 + k * 1000.0 / S_FPS;
        Net n = net_at(cap);
        double host = 4.0 + gauss(0.7); if (host < 2.0) host = 2.0;
        double down = n.oneWayMs + exprand(n.jitterMs);
        if (urand() < n.spikeProb) down += 5.0 + urand() * (n.spikeMaxMs - 5.0);
        double recv = cap + host + down;
        double ready = recv + 1.0 + urand() * 2.0 + 2.0;
        if (ready < lastReady) ready = lastReady;
        lastReady = ready;
        g_fr[k].ptsUs = (uint64_t)((int64_t)(cap * 1000 * (1.0 + driftPpm * 1e-6)) + offUs);
        g_fr[k].recvUs = (uint64_t)(recv * 1000);
        g_fr[k].readyUs = (uint64_t)(ready * 1000);
        g_fr[k].hostMs = host;
        g_fr[k].yaw = lerp_at(g_hostYaw, cap - S_GAME_LAG_MS);
        g_fr[k].pitch = lerp_at(g_hostPitch, cap - S_GAME_LAG_MS);
    }
}

// ------------------------------------------------------------ client playback
enum { MODE_NONE, MODE_FIXED6, MODE_AUTO, MODE_FIXED };

typedef struct {
    double sumSq[S_SECONDS / S_WINDOW_S];
    long n[S_SECONDS / S_WINDOW_S];
    double marginSum[S_SECONDS / S_WINDOW_S];
    long marginN[S_SECONDS / S_WINDOW_S];
    double totalSq; long totalN;
    int zoomChangesWhileTurning;
    double maxZoomRatePctS;
    int calOk;
    RpCalResult cal;
    double windowBiasSum[S_SECONDS / S_WINDOW_S];  // our window minus true staleness (ms)
    long windowBiasN[S_SECONDS / S_WINDOW_S];
} SessionStats;

static void play(int mode, double fixedPct, SessionStats* st)
{
    memset(st, 0, sizeof(*st));
    RpConfig cfg;
    rp_config_defaults(&cfg);        // untuned start: 180/120 deg/s, curve 1.5, dz 0.10
    cfg.autoMargin = (mode == MODE_AUTO);
    if (mode == MODE_FIXED6) cfg.marginPct = 6.0f;
    if (mode == MODE_FIXED) cfg.marginPct = (float)fixedPct;

    static RpHistory hist;
    rp_history_reset(&hist);
    static RpCalib cal;
    static RpAutoZoom az;
    rp_az_reset(&az);
    RpClockSync cs;
    rp_clock_reset(&cs);

    const double fW = 0.5 / tan(cfg.hfovDeg * RP_PI / 360.0);
    int calState = 0;   // 0 before, 1 recording, 2 done
    uint64_t calPrevT = 0;
    double calPrevYaw = 0, calPrevPitch = 0;

    int nextRep = 0, nextFr = 0, shown = -1;
    uint64_t shownOnTime = 0;
    double hostAvg = 0.0;
    double nextSubmit = 1000000.0;
    const double period = 1e6 / S_HZ;
    double lastMargin = cfg.marginPct;

    for (double cb = 1000000.0; cb < (S_SECONDS - 2) * 1e6; cb += period) {
        // Live controller input
        while (nextRep < g_nRep && g_repUs[nextRep] <= (uint64_t)cb) {
            rp_history_push(&hist, g_repUs[nextRep], g_repX[nextRep], g_repY[nextRep]);
            if (calState == 1) rp_cal_add_stick(&cal, g_repUs[nextRep], g_repX[nextRep], g_repY[nextRep]);
            nextRep++;
        }
        // Calibration start/finish (as the app: user chooses Auto-calibrate at 5 s)
        if (calState == 0 && cb >= S_CAL_START_US && mode != MODE_NONE) {
            float x = 0, y = 0;
            if (hist.count) { x = rp_history_at(&hist, hist.count - 1)->x; y = rp_history_at(&hist, hist.count - 1)->y; }
            rp_cal_start(&cal, (uint64_t)cb, x, y);
            calState = 1;
        }
        if (calState == 1 && rp_cal_done(&cal, (uint64_t)cb)) {
            cal.active = 0;
            rp_cal_fit(&cal, cfg.hfovDeg, &st->cal);
            st->calOk = st->cal.ok;
            float keepMargin = cfg.marginPct;
            rp_cal_apply(&st->cal, &cfg);
            cfg.marginPct = keepMargin;
            calState = 2;
        }
        // Frame submission at stream rate
        while (cb + 0.5 >= nextSubmit) {
            while (nextFr < g_nFr && g_fr[nextFr].readyUs <= (uint64_t)nextSubmit) {
                Frame* f = &g_fr[nextFr];
                rp_clock_update(&cs, f->recvUs, f->ptsUs);
                shownOnTime = rp_clock_typical_recv(&cs, f->recvUs, f->ptsUs);
                hostAvg = hostAvg <= 0 ? f->hostMs : hostAvg + 0.05 * (f->hostMs - hostAvg);
                shown = nextFr;
                if (calState == 1) {
                    // Second decoder: motion between consecutive frames (+ measurement noise)
                    Net n = net_at(nextSubmit / 1000.0);
                    double rttEst = 2 * n.oneWayMs + 1.5 * n.jitterMs;
                    uint64_t content = shownOnTime - (uint64_t)((rttEst + hostAvg) * 1000);
                    if (calPrevT) {
                        double dx = -fW * (f->yaw - calPrevYaw) * RP_PI / 180.0 + (urand() - 0.5) * 0.0006;
                        double dy = fW * (f->pitch - calPrevPitch) * RP_PI / 180.0 + (urand() - 0.5) * 0.0006;
                        rp_cal_add_frame(&cal, calPrevT, content, dx, dy, 0.95, 0.9);
                    }
                    calPrevT = content; calPrevYaw = f->yaw; calPrevPitch = f->pitch;
                }
                nextFr++;
            }
            nextSubmit += 1e6 / S_FPS;
        }
        if (shown < 0) continue;

        // Reprojection for this refresh
        uint64_t displayUs = (uint64_t)(cb + period);
        Net n = net_at(cb / 1000.0);
        double rttEst = 2 * n.oneWayMs + 1.5 * n.jitterMs;   // ENet-like smoothed RTT
        double yaw = 0, pitch = 0, corrYaw = 0, corrPitch = 0;
        RpTransform t = { 0, 0, 1 };
        if (mode != MODE_NONE) {
            double w = rp_window_ms(displayUs, shownOnTime, rttEst, hostAvg, cfg.latencyOffsetMs);
            rp_integrate(&hist, &cfg, displayUs - (uint64_t)(w * 1000), displayUs, &yaw, &pitch);
            t = rp_compute_transform(&cfg, yaw, pitch, 1.0, 9.0 / 16.0);
            double fS = fW * t.scale;
            corrYaw = atan(-t.dx / fS) * 180.0 / RP_PI;
            corrPitch = atan(t.dy / fS) * 180.0 / RP_PI;

            // Window accuracy: true staleness = display - (capture - uplink - game lag), vs ours
            int win = (int)(cb / 1e6) / S_WINDOW_S;
            double capMs = 300.0 + shown * 1000.0 / S_FPS;
            double trueStaleMs = displayUs / 1000.0 - (capMs - n.oneWayMs - 0.5 * n.jitterMs - S_GAME_LAG_MS);
            st->windowBiasSum[win] += w - trueStaleMs;
            st->windowBiasN[win]++;

            float before = cfg.marginPct;
            if (mode == MODE_AUTO) rp_az_step(&az, &cfg, yaw, pitch, period / 1e6);
            double rate = fabs(cfg.marginPct - before) / (period / 1e6);
            if (rate > st->maxZoomRatePctS) st->maxZoomRatePctS = rate;
            if (cfg.marginPct != before && rp_needed_margin(&cfg, yaw, pitch) > 0.002) st->zoomChangesWhileTurning++;
            lastMargin = cfg.marginPct;
        }

        double tMs = displayUs / 1000.0;
        // Target: the game's own camera as it will be once the input you're
        // giving right now reaches the PC, i.e. an instant response from the real
        // game. (Using the game's camera, not an ideal one, matters: Wi-Fi jitter
        // makes the game's absolute angle drift a little from a perfect
        // integration of the stick, and that drift is real and invisible to you.)
        double upMs = n.oneWayMs + 0.5 * n.jitterMs;
        double ey = g_fr[shown].yaw + corrYaw - lerp_at(g_hostYaw, tMs + upMs);
        double ep = g_fr[shown].pitch + corrPitch - lerp_at(g_hostPitch, tMs + upMs);
        double e2 = ey * ey + ep * ep;
        int win = (int)(cb / 1e6) / S_WINDOW_S;
        st->sumSq[win] += e2; st->n[win]++;
        st->totalSq += e2; st->totalN++;
        st->marginSum[win] += (mode == MODE_NONE) ? 0 : lastMargin;
        st->marginN[win]++;
    }
}

int main(void)
{
    g_rng = 0xC0FFEE1234567ULL;
    RpConfig truth;
    rp_config_defaults(&truth);
    truth.yawSpeedDeg = 220.0f;
    truth.pitchSpeedDeg = 140.0f;
    truth.deadzone = 0.12f;
    truth.curveExp = 1.75f;

    gen_stick();
    deliver_inputs();
    integrate_cameras(&truth);
    make_frames();

    static SessionStats none, fixed6, autoz, best;
    play(MODE_NONE, 0, &none);
    play(MODE_FIXED6, 6, &fixed6);
    play(MODE_AUTO, 0, &autoz);

    // Fair comparison: a fixed setting that crops the same amount on average
    // as auto zoom did over the session (more zoom always "wins" in a simulator,
    // since it can't see the cost of cropping the picture).
    double avgAuto = 0; long avgN = 0;
    for (int w = 0; w < S_SECONDS / S_WINDOW_S; w++) { avgAuto += autoz.marginSum[w]; avgN += autoz.marginN[w]; }
    avgAuto /= avgN;
    play(MODE_FIXED, avgAuto, &best);
    double bestRms = sqrt(best.totalSq / best.totalN), bestPct = avgAuto;

    int failures = 0;
    printf("%d-minute session (game truth: X 220 deg/s, Y 140, curve 1.75, deadzone 0.12)\n", S_SECONDS / 60);
    printf("Auto-calibration at 5-17 s: %s\n\n", autoz.cal.message);
    if (!autoz.calOk || fabs(autoz.cal.yawSpeedDeg - 220) > 11 || fabs(autoz.cal.pitchSpeedDeg - 140) > 11) {
        printf("FAIL: calibration off\n");
        failures++;
    }

    printf("%-9s %-20s %9s %9s %9s %9s %10s\n", "time", "phase", "none", "fixed 6%", "auto", "hidden", "auto zoom");
    for (int w = 0; w < S_SECONDS / S_WINDOW_S; w++) {
        if (!none.n[w]) continue;
        double rn = sqrt(none.sumSq[w] / none.n[w]);
        double rf = sqrt(fixed6.sumSq[w] / fixed6.n[w]);
        double ra = sqrt(autoz.sumSq[w] / autoz.n[w]);
        double zoom = 1 + 2 * autoz.marginSum[w] / autoz.marginN[w] / 100.0;
        printf("%3d-%3ds  %-20s %8.2f° %8.2f° %8.2f° %8.0f%% %9.2fx\n", w * S_WINDOW_S, (w + 1) * S_WINDOW_S,
               phase_name(w * S_WINDOW_S + S_WINDOW_S / 2.0), rn, rf, ra, 100 * (1 - ra / rn), zoom);
    }
    double rn = sqrt(none.totalSq / none.totalN);
    double rf = sqrt(fixed6.totalSq / fixed6.totalN);
    double ra = sqrt(autoz.totalSq / autoz.totalN);
    printf("\nWhole session: none %.2f°, fixed 6%% %.2f° (%.0f%% hidden), auto zoom %.2f° (%.0f%% hidden), "
           "fixed at auto's average (%.1f%%) %.2f° (%.0f%% hidden)\n",
           rn, rf, 100 * (1 - rf / rn), ra, 100 * (1 - ra / rn), bestPct, bestRms, 100 * (1 - bestRms / rn));
    printf("Zoom changes during a turn: %d (must be 0). Fastest zoom glide: %.1f%%/s of margin.\n",
           autoz.zoomChangesWhileTurning, autoz.maxZoomRatePctS);

    printf("\nLatency window estimate vs true staleness (mean, ms) per 30 s:");
    for (int w = 0; w < S_SECONDS / S_WINDOW_S; w++) {
        if (autoz.windowBiasN[w]) printf(" %+.1f", autoz.windowBiasSum[w] / autoz.windowBiasN[w]);
    }
    printf("\n");

    if (autoz.zoomChangesWhileTurning != 0) { printf("FAIL: zoom changed during a turn\n"); failures++; }
    if (autoz.maxZoomRatePctS > RP_AZ_RATE_PCT_S + 0.01) { printf("FAIL: zoom glided too fast\n"); failures++; }
    if (ra > rf * 1.01) { printf("FAIL: auto zoom worse than fixed 6%%\n"); failures++; }
    if (ra > bestRms) { printf("FAIL: auto zoom worse than a fixed setting with the same average zoom\n"); failures++; }
    // Lag hiding must not decay over the session (clock drift, buffers, etc.):
    // compare first and last good-Wi-Fi windows after calibration relative to "none"
    // (first: 30-60 s, calm good Wi-Fi; last: final window, intense good Wi-Fi,
    // compared with the same kind of window from the first 5 minutes)
    {
        const int nw = S_SECONDS / S_WINDOW_S;
        double first = sqrt(autoz.sumSq[1] / autoz.n[1]) / sqrt(none.sumSq[1] / none.n[1]);
        double last = sqrt(autoz.sumSq[nw - 1] / autoz.n[nw - 1]) / sqrt(none.sumSq[nw - 1] / none.n[nw - 1]);
        double intense5 = sqrt(autoz.sumSq[9] / autoz.n[9]) / sqrt(none.sumSq[9] / none.n[9]);
        if (last > first * 1.5 + 0.05) { printf("FAIL: lag hiding degraded over the session\n"); failures++; }
        if (nw > 10 && last > intense5 * 1.25 + 0.02) {
            printf("FAIL: intense play at the end is worse than intense play at 5 min\n");
            failures++;
        }
        // Internal buffers must not have filled up in ways that matter
        printf("Unexplained error after %d min vs at 5 min (intense, good Wi-Fi): %.1f%% vs %.1f%% of the lag left\n",
               S_SECONDS / 60, 100 * last, 100 * intense5);
    }
    printf("\n%s\n", failures ? "SESSION FAILED" : "session OK");
    return failures ? 1 : 0;
}
