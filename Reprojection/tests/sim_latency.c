// End-to-end latency simulator for the reprojection core.
//
// Models: a player's right stick (flicks, sustained turns, tracking), a PC game
// running at the stream frame rate with its own input lag, Wi-Fi with jitter and
// spikes, host encode time, client decode, and the phone's display refresh.
// It then measures the camera angle the player SEES vs the angle of an instant
// response to the stick (no streaming lag and no game lag).
//
// Uses the real functions from Limelight/Stream/Reprojection.h.
//
// Build & run:
//   cc -std=gnu99 -O2 -Wall -Wextra -o /tmp/rp_sim Reprojection/tests/sim_latency.c -lm && /tmp/rp_sim

#include "../../Limelight/Stream/ReprojectionCalib.h"

#include <stdlib.h>

#define SIM_SECONDS 120
#define SIM_MS (SIM_SECONDS * 1000)
#define CTRL_PERIOD_US 4000        // controller reports at 250 Hz
#define GAME_LAG_US 8000           // game's own input->capture lag

// ------------------------------------------------------------------ RNG
static uint64_t g_rng = 0x9E3779B97F4A7C15ULL;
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

// ------------------------------------------------------------------ scenario
typedef struct {
    const char* name;
    int streamFps;
    int displayHz;
    double netOneWayMs;     // base one-way network latency
    double jitterMeanMs;    // exponential jitter, per direction
    double spikeProb;       // chance a frame gets a big delay
    double spikeMaxMs;
} Scenario;

// Per-ms arrays
static float g_stickX[SIM_MS + 1];        // client-side stick (what the player does)
static float g_hostStickX[SIM_MS + 1];    // stick state as the host sees it
static float g_localStickX[SIM_MS + 1];   // controller reports as a local game sees them
static double g_localYaw[SIM_MS + 1];     // camera yaw if played locally
static double g_hostYaw[SIM_MS + 1];      // camera yaw on the streaming host

static void gen_stick(void)
{
    int t = 0;
    while (t <= SIM_MS) {
        double r = urand();
        int len;
        if (r < 0.30) {            // rest
            len = 200 + (int)(urand() * 800);
            for (int i = 0; i < len && t <= SIM_MS; i++, t++) g_stickX[t] = 0;
        }
        else if (r < 0.60) {       // flick
            len = 60 + (int)(urand() * 240);
            float v = (urand() < 0.5 ? -1.0f : 1.0f) * (float)(0.7 + 0.3 * urand());
            for (int i = 0; i < len && t <= SIM_MS; i++, t++) g_stickX[t] = v;
        }
        else if (r < 0.85) {       // sustained turn with ramp
            len = 400 + (int)(urand() * 1600);
            float v = (urand() < 0.5 ? -1.0f : 1.0f) * (float)(0.3 + 0.7 * urand());
            for (int i = 0; i < len && t <= SIM_MS; i++, t++) {
                float ramp = i < 80 ? i / 80.0f : 1.0f;
                g_stickX[t] = v * ramp;
            }
        }
        else {                     // tracking a moving target (sine)
            len = 1000 + (int)(urand() * 2000);
            double f = 0.5 + urand() * 1.5;
            for (int i = 0; i < len && t <= SIM_MS; i++, t++) {
                g_stickX[t] = (float)(0.6 * sin(2 * RP_PI * f * i / 1000.0));
            }
        }
    }
}

// Quantize the stick to controller reports and deliver to host with latency.
static int g_nReports;
static uint64_t* g_reportUs;
static float* g_reportVal;

static void deliver_inputs(const Scenario* sc)
{
    double lastArrivalMs = 0;
    int ms = 0;
    float hostVal = 0;
    // Reports at 250 Hz; host state changes at arrival times (ordered channel)
    int nReports = SIM_MS * 1000 / CTRL_PERIOD_US + 1;
    g_nReports = nReports;
    free(g_reportUs); free(g_reportVal);
    g_reportUs = malloc(sizeof(uint64_t) * nReports);
    g_reportVal = malloc(sizeof(float) * nReports);
    double* arr = malloc(sizeof(double) * nReports);
    float* val = malloc(sizeof(float) * nReports);
    for (int k = 0; k < nReports; k++) {
        uint64_t tUs = (uint64_t)k * CTRL_PERIOD_US;
        float v = g_stickX[tUs / 1000];
        val[k] = v;
        g_reportUs[k] = tUs + 1;
        g_reportVal[k] = v;
        double a = tUs / 1000.0 + sc->netOneWayMs + exprand(sc->jitterMeanMs * 0.5);
        if (a < lastArrivalMs) a = lastArrivalMs;        // reliable, ordered
        lastArrivalMs = a;
        arr[k] = a;
    }
    int k = 0, kl = 0;
    float localVal = 0;
    for (ms = 0; ms <= SIM_MS; ms++) {
        while (k < nReports && arr[k] <= ms) hostVal = val[k++];
        g_hostStickX[ms] = hostVal;
        while (kl < nReports && g_reportUs[kl] <= (uint64_t)ms * 1000) localVal = val[kl++];
        g_localStickX[ms] = localVal;
    }
    free(arr);
    free(val);
}

static void integrate_cameras(const RpConfig* c)
{
    double ly = 0, hy = 0;
    for (int ms = 0; ms <= SIM_MS; ms++) {
        g_localYaw[ms] = ly;
        g_hostYaw[ms] = hy;
        float ox, oy;
        rp_apply_curve(c, g_localStickX[ms], 0, &ox, &oy);
        ly += ox * c->yawSpeedDeg / 1000.0;
        rp_apply_curve(c, g_hostStickX[ms], 0, &ox, &oy);
        hy += ox * c->yawSpeedDeg / 1000.0;
    }
}

static double yaw_at(const double* arr, double tMs)
{
    if (tMs <= 0) return arr[0];
    if (tMs >= SIM_MS) return arr[SIM_MS];
    int i = (int)tMs;
    double f = tMs - i;
    return arr[i] * (1 - f) + arr[i + 1] * f;
}

// ------------------------------------------------------------------ frames
typedef struct {
    uint64_t captureUs;    // client clock
    uint64_t ptsUs;        // host clock
    uint64_t recvUs;       // first packet received (client clock)
    uint64_t readyUs;      // decoded and ready to submit
    double hostMs;
    double contentYaw;
} Frame;

enum { M_NONE, M_RECV, M_PTS, M_PTS_FAST, M_COUNT };
static const char* kMethodNames[M_COUNT] = {
    "No reprojection",
    "v1: arrival-time aging",
    "v2: capture-time aging (clock sync)",
    "v2 + shift at full display rate",
};

typedef struct { double sumSq, maxAbs; long n; double p95; } Stats;

// Optional hooks: calibrate during a run, or run with a given config
static RpCalib* g_cal = NULL;
static const RpConfig* g_cfgOverride = NULL;
#define SIM_CAL_START_US 5000000ULL

static int cmp_double(const void* a, const void* b)
{
    double x = *(const double*)a, y = *(const double*)b;
    return (x > y) - (x < y);
}

static void run(const Scenario* sc, double speedMiscal, double marginPct, Stats out[M_COUNT])
{
    g_rng = 0x9E3779B97F4A7C15ULL;   // same input + network for every method
    RpConfig truth;
    rp_config_defaults(&truth);
    truth.yawSpeedDeg = 200.0f;
    truth.deadzone = 0.1f;
    truth.curveExp = 1.5f;
    RpConfig cfg = truth;                       // what the user calibrated
    cfg.yawSpeedDeg = (float)(truth.yawSpeedDeg * speedMiscal);
    cfg.latencyOffsetMs = GAME_LAG_US / 1000.0f;   // perfectly calibrated: includes the game's own lag
    if (g_cfgOverride) cfg = *g_cfgOverride;
    cfg.marginPct = (float)marginPct;

    static RpHistory hist;
    gen_stick();
    deliver_inputs(sc);
    integrate_cameras(&truth);

    // Frames
    int nFrames = SIM_SECONDS * sc->streamFps;
    Frame* fr = calloc((size_t)nFrames, sizeof(Frame));
    const int64_t clockOffsetUs = 123456789;     // host clock = client + offset (+ drift)
    const double driftPpm = 40.0;
    double lastReady = 0;
    for (int k = 0; k < nFrames; k++) {
        double capMs = 500.0 + k * 1000.0 / sc->streamFps;
        if (capMs > SIM_MS - 200) { nFrames = k; break; }
        double hostMs = 4.0 + gauss(0.7); if (hostMs < 2.0) hostMs = 2.0;
        double down = sc->netOneWayMs + exprand(sc->jitterMeanMs);
        if (urand() < sc->spikeProb) down += 5.0 + urand() * (sc->spikeMaxMs - 5.0);
        double recv = capMs + hostMs + down;
        double ready = recv + 1.0 + urand() * 2.0 + 2.0;  // receive remaining packets + decode
        if (ready < lastReady) ready = lastReady;          // decoded in order
        lastReady = ready;
        fr[k].captureUs = (uint64_t)(capMs * 1000);
        fr[k].ptsUs = (uint64_t)((int64_t)(capMs * 1000 * (1.0 + driftPpm * 1e-6)) + clockOffsetUs);
        fr[k].recvUs = (uint64_t)(recv * 1000);
        fr[k].readyUs = (uint64_t)(ready * 1000);
        fr[k].hostMs = hostMs;
        fr[k].contentYaw = yaw_at(g_hostYaw, capMs - GAME_LAG_US / 1000.0);
    }

    const double rttEstMs = 2 * sc->netOneWayMs + sc->jitterMeanMs * 1.5;   // ENet-like smoothed RTT
    const double streamPeriodUs = 1e6 / sc->streamFps;
    const double dispPeriodUs = 1e6 / sc->displayHz;
    const double f = 0.5 / tan(truth.hfovDeg * RP_PI / 360.0);   // focal in screen widths (w = 1)

    if (g_cal) {
        // Auto-calibration exactly as the app does it: stick log + motion between
        // consecutive decoded frames, each frame's content time from the same
        // clock-sync / RTT / host-latency estimate the app uses.
        rp_cal_start(g_cal, SIM_CAL_START_US, 0, 0);
        uint64_t calEnd = SIM_CAL_START_US + RP_CAL_DURATION_US;
        for (int k = 0; k < g_nReports; k++) {
            if (g_reportUs[k] >= SIM_CAL_START_US && g_reportUs[k] < calEnd) {
                rp_cal_add_stick(g_cal, g_reportUs[k], g_reportVal[k], 0.0f);
            }
            else if (g_reportUs[k] < SIM_CAL_START_US) {
                g_cal->initX = g_reportVal[k];
            }
        }
        RpClockSync cs;
        rp_clock_reset(&cs);
        double calHostAvg = 0.0;
        uint64_t prevT = 0;
        double prevYaw = 0;
        for (int k = 0; k < nFrames; k++) {
            rp_clock_update(&cs, fr[k].recvUs, fr[k].ptsUs);
            uint64_t onTime = rp_clock_typical_recv(&cs, fr[k].recvUs, fr[k].ptsUs);
            calHostAvg = calHostAvg <= 0 ? fr[k].hostMs : calHostAvg + 0.05 * (fr[k].hostMs - calHostAvg);
            uint64_t contentUs = onTime - (uint64_t)((rttEstMs + calHostAvg) * 1000);
            if (fr[k].readyUs >= SIM_CAL_START_US && fr[k].readyUs < calEnd && prevT) {
                double dx = -f * (fr[k].contentYaw - prevYaw) * RP_PI / 180.0 + (urand() - 0.5) * 0.0006;
                rp_cal_add_frame(g_cal, prevT, contentUs, dx, 0.0, 0.95, 0.1);
            }
            prevT = contentUs;
            prevYaw = fr[k].contentYaw;
        }
    }

    for (int m = 0; m < M_COUNT; m++) {
        RpClockSync cs;
        rp_clock_reset(&cs);
        rp_history_reset(&hist);
        int nextReport = 0;
        int next = 0, shown = -1;
        uint64_t shownRecvOnTime = 0;
        double hostAvg = 0.0;
        size_t cap = (size_t)(SIM_SECONDS * sc->displayHz + 8);
        double* errs = malloc(sizeof(double) * cap);
        long n = 0;
        double sumSq = 0, maxAbs = 0;
        double nextSubmitTick = 1000000.0;   // frame-submit display link (stream rate)

        int refreshHz = (m == M_PTS_FAST) ? sc->displayHz : sc->streamFps;
        double refreshPeriodUs = 1e6 / refreshHz;

        for (double cb = 1000000.0; cb < (SIM_SECONDS - 1) * 1e6; cb += refreshPeriodUs) {
            // Frame submission happens on the stream-rate link
            while (cb + 0.5 >= nextSubmitTick) {
                while (next < nFrames && fr[next].readyUs <= (uint64_t)nextSubmitTick) {
                    shown = next;
                    rp_clock_update(&cs, fr[next].recvUs, fr[next].ptsUs);
                    shownRecvOnTime = rp_clock_typical_recv(&cs, fr[next].recvUs, fr[next].ptsUs);
                    hostAvg = hostAvg <= 0 ? fr[next].hostMs : hostAvg + 0.05 * (fr[next].hostMs - hostAvg);
                    next++;
                }
                nextSubmitTick += streamPeriodUs;
            }
            // Controller reports that happened before this callback (live, like the app)
            while (nextReport < g_nReports && g_reportUs[nextReport] <= (uint64_t)cb) {
                rp_history_push(&hist, g_reportUs[nextReport], g_reportVal[nextReport], 0.0f);
                nextReport++;
            }
            if (shown < 0) continue;

            uint64_t displayUs = (uint64_t)(cb + refreshPeriodUs);
            double corr = 0.0;
            if (m != M_NONE) {
                uint64_t ageBase = (m == M_RECV) ? fr[shown].recvUs : shownRecvOnTime;
                double hostForWindow = (m == M_RECV) ? fr[shown].hostMs : hostAvg;
                double w = rp_window_ms(displayUs, ageBase, rttEstMs, hostForWindow, cfg.latencyOffsetMs);
                double yaw, pitch;
                rp_integrate(&hist, &cfg, displayUs - (uint64_t)(w * 1000), displayUs, &yaw, &pitch);
                RpTransform t = rp_compute_transform(&cfg, yaw, 0.0, 1.0, 9.0 / 16.0);
                // Screen shift -> camera angle, using the on-screen (zoomed) focal length
                corr = atan(-t.dx / (f * t.scale)) * 180.0 / RP_PI;
            }

            // The shown image persists for the whole refresh interval(s) until the next update;
            // sample error at each physical display refresh in that interval.
            int sub = (int)(refreshPeriodUs / dispPeriodUs + 0.5);
            if (sub < 1) sub = 1;
            for (int s = 0; s < sub; s++) {
                double tDisp = (displayUs + s * dispPeriodUs) / 1000.0;
                double seen = fr[shown].contentYaw + corr;
                // Instant response from the real game: its camera once the input
                // given now arrives (see sim_session.c for why the game's camera)
                double ideal = yaw_at(g_hostYaw, tDisp + sc->netOneWayMs + 0.5 * sc->jitterMeanMs);
                double e = seen - ideal;
                if ((size_t)n < cap) errs[n] = fabs(e);
                n++;
                sumSq += e * e;
                if (fabs(e) > maxAbs) maxAbs = fabs(e);
            }
        }
        if ((size_t)n > cap) n = (long)cap;
        qsort(errs, (size_t)n, sizeof(double), cmp_double);
        out[m].sumSq = sumSq;
        out[m].n = n;
        out[m].maxAbs = maxAbs;
        out[m].p95 = errs[(size_t)(n * 0.95)];
        free(errs);
    }
    free(fr);
}

static int g_simFailures = 0;

// Prints a table; fails the run if the shipped method improves less than minPct.
static void report(const Scenario* sc, double miscal, double margin, double minPct)
{
    Stats st[M_COUNT];
    run(sc, miscal, margin, st);
    printf("\n%s  |  stream %d fps, display %d Hz, net %.0f ms one-way, jitter %.1f ms, spikes %.0f%%  |  speed calib x%.2f, max shift %.0f%%\n",
           sc->name, sc->streamFps, sc->displayHz, sc->netOneWayMs, sc->jitterMeanMs, sc->spikeProb * 100, miscal, margin);
    printf("  %-38s %10s %10s %10s %12s\n", "method", "RMS deg", "p95 deg", "max deg", "vs none");
    double base = sqrt(st[M_NONE].sumSq / st[M_NONE].n);
    for (int m = 0; m < M_COUNT; m++) {
        double rms = sqrt(st[m].sumSq / st[m].n);
        printf("  %-38s %10.3f %10.3f %10.3f %11.0f%%\n", kMethodNames[m], rms, st[m].p95, st[m].maxAbs,
               100.0 * (1.0 - rms / base));
    }
    double shipped = 100.0 * (1.0 - sqrt(st[M_PTS_FAST].sumSq / st[M_PTS_FAST].n) / base);
    if (shipped < minPct) {
        printf("  FAIL: shipped method improved %.0f%%, expected at least %.0f%%\n", shipped, minPct);
        g_simFailures++;
    }
}

int main(void)
{
    Scenario home   = { "Home Wi-Fi",        60, 120, 3.0, 1.0, 0.02, 25.0 };
    Scenario home120= { "Home Wi-Fi 120fps", 120, 120, 3.0, 1.0, 0.02, 25.0 };
    Scenario busy   = { "Busy Wi-Fi",        60, 120, 6.0, 3.0, 0.06, 40.0 };
    Scenario remote = { "Remote (internet)", 60, 120, 20.0, 3.0, 0.04, 40.0 };

    RpConfig d;
    rp_config_defaults(&d);
    const double m = d.marginPct;   // shipped default max shift

    printf("Camera error = angle on screen vs an instant response to the stick (lower is better)\n");
    report(&home, 1.0, m, 80);
    report(&home120, 1.0, m, 75);
    report(&busy, 1.0, m, 70);
    report(&remote, 1.0, m, 55);
    report(&remote, 1.0, 12.0, 80);
    report(&home, 0.9, m, 75);     // turn speed set 10% too low
    report(&home, 1.1, m, 75);     // 10% too high
    report(&home, 1.3, m, 65);     // 30% too high
    // Auto-calibration end to end: calibrate from the simulated stream, then
    // play with the calibrated settings and compare against perfect settings.
    {
        static RpCalib cal;
        Scenario* scs[3] = { &home, &busy, &remote };
        printf("\nAuto-calibration (12 s of looking around, then play with the result):\n");
        for (int i = 0; i < 3; i++) {
            Stats perfect[M_COUNT], calibrated[M_COUNT];
            run(scs[i], 1.0, m, perfect);

            // A fresh config with wrong guesses, as if never tuned
            RpConfig start;
            rp_config_defaults(&start);
            start.yawSpeedDeg = 120.0f; start.curveExp = 1.0f; start.deadzone = 0.0f;
            g_cal = &cal;
            g_cfgOverride = &start;
            Stats ignore[M_COUNT];
            run(scs[i], 1.0, m, ignore);       // records the calibration session
            g_cal = NULL;
            RpCalResult r;
            rp_cal_fit(&cal, start.hfovDeg, &r);
            RpConfig tuned = start;
            rp_cal_apply(&r, &tuned);
            g_cfgOverride = &tuned;
            run(scs[i], 1.0, m, calibrated);
            g_cfgOverride = &start;
            Stats untuned[M_COUNT];
            run(scs[i], 1.0, m, untuned);
            g_cfgOverride = NULL;

            double base = sqrt(perfect[M_NONE].sumSq / perfect[M_NONE].n);
            double pPerfect = 100.0 * (1.0 - sqrt(perfect[M_PTS_FAST].sumSq / perfect[M_PTS_FAST].n) / base);
            double pCal = 100.0 * (1.0 - sqrt(calibrated[M_PTS_FAST].sumSq / calibrated[M_PTS_FAST].n) / base);
            double pUntuned = 100.0 * (1.0 - sqrt(untuned[M_PTS_FAST].sumSq / untuned[M_PTS_FAST].n) / base);
            printf("  %-18s %s\n", scs[i]->name, r.message);
            printf("  %-18s untuned %3.0f%%  ->  auto-calibrated %3.0f%%   (perfect settings %3.0f%%)\n",
                   "", pUntuned, pCal, pPerfect);
            if (!r.ok || pCal < pPerfect - 3.0) {
                printf("  FAIL: auto-calibration should be within 3 points of perfect\n");
                g_simFailures++;
            }
        }
    }

    printf("\n%s\n", g_simFailures ? "SIMULATION REGRESSION" : "simulation OK");
    return g_simFailures ? 1 : 0;
}
