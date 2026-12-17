// Tests for Limelight/Stream/ReprojectionCalib.h
// Build & run:  cc -std=gnu99 -Wall -Wextra -Werror -O2 -o /tmp/rp_cal Reprojection/tests/test_calib.c -lm && /tmp/rp_cal

#include "../../Limelight/Stream/ReprojectionCalib.h"

static int g_failures = 0, g_checks = 0;
#define CHECK(cond) do { g_checks++; if (!(cond)) { g_failures++; \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define NEAR(a, b, eps) do { double _a = (a), _b = (b); g_checks++; if (fabs(_a - _b) > (eps)) { g_failures++; \
    fprintf(stderr, "FAIL %s:%d: %s = %.6f, expected %.6f\n", __FILE__, __LINE__, #a, _a, _b); } } while (0)

static uint64_t g_rng = 0x1234567887654321ULL;
static double urand(void)
{
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17;
    return (double)(g_rng >> 11) / 9007199254740992.0;
}

// A smooth random "world" texture: sum of sinusoids, sampled at (u, v) in widths
static double world(double u, double v)
{
    static double amp[24], fu[24], fv[24], ph[24];
    static int init = 0;
    if (!init) {
        for (int i = 0; i < 24; i++) {
            amp[i] = 10 + urand() * 25; fu[i] = 2 + urand() * 30; fv[i] = 2 + urand() * 30; ph[i] = urand() * 6.283;
        }
        init = 1;
    }
    double s = 128;
    for (int i = 0; i < 24; i++) s += amp[i] / 3 * sin(fu[i] * u * 6.283 + fv[i] * v * 6.283 * (i % 3) + ph[i]);
    return s < 0 ? 0 : s > 255 ? 255 : s;
}

// Render a frame looking at world offset (ou, ov) widths, with an optional static HUD
static void render(uint8_t* img, int w, int h, size_t stride, double ou, double ov, int hud, int bps)
{
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            double u = (double)x / w + ou, v = (double)y / w + ov;
            int val = (int)(world(u, v) + 0.5);
            if (hud && ((x < w / 10 && y > h * 8 / 10) || (y < h / 12)))  val = 230;   // corner box + top bar
            uint8_t* p = img + (size_t)y * stride + (size_t)x * bps;
            if (bps == 1) p[0] = (uint8_t)val;
            else { p[0] = 0; p[1] = (uint8_t)val; }  // 16-bit LE, value in high byte
        }
    }
}

static void test_flow(void)
{
    const int w = 640, h = 360;
    for (int bps = 1; bps <= 2; bps++) {
        size_t stride = (size_t)w * bps + 64;   // padded rows like real pixel buffers
        uint8_t* a = calloc(stride * h, 1);
        uint8_t* b = calloc(stride * h, 1);
        RpFlowProfile pa, pb;
        double maxErrX = 0, maxErrY = 0, minConf = 1;
        double shifts[][2] = { {0, 0}, {0.01, 0}, {-0.023, 0}, {0.004, 0.006}, {-0.07, -0.02}, {0.05, 0.03},
                               {0.0015, -0.0035}, {0, 0.05}, {-0.03, 0.04}, {0.08, -0.04} };
        for (size_t k = 0; k < sizeof(shifts) / sizeof(shifts[0]); k++) {
            // Camera moves right by su -> picture content moves LEFT by su
            double su = shifts[k][0], sv = shifts[k][1];
            render(a, w, h, stride, 0.3, 0.2, 1, bps);
            render(b, w, h, stride, 0.3 + su, 0.2 + sv, 1, bps);
            rp_flow_make_profile(a, w, h, stride, bps, &pa);
            double dx, dy, cx, cy;
            double conf = rp_flow_measure(&pa, b, w, h, stride, bps, &pb, &dx, &dy, &cx, &cy);
            CHECK(pa.valid && pb.valid);
            double ex = fabs(dx - (-su)), ey = fabs(dy - (-sv));
            if (ex > maxErrX) maxErrX = ex;
            if (ey > maxErrY) maxErrY = ey;
            if (conf < minConf) minConf = conf;
        }
        // Accurate to well under a profile sample (1/256 width = 0.0039)
        CHECK(maxErrX < 0.0015);
        CHECK(maxErrY < 0.0025);
        CHECK(minConf > 0.8);
        printf("flow (%d-byte): max error x %.5f, y %.5f widths, min confidence %.3f\n", bps, maxErrX, maxErrY, minConf);

        // Flat image -> no confidence
        memset(a, 100, stride * h); memset(b, 100, stride * h);
        rp_flow_make_profile(a, w, h, stride, bps, &pa);
        rp_flow_make_profile(b, w, h, stride, bps, &pb);
        double dx, dy, cx, cy;
        CHECK(rp_flow_estimate(&pa, &pb, &dx, &dy, &cx, &cy) < RP_CAL_MIN_CONF);
        free(a); free(b);
    }

    // Too-small or mismatched frames are rejected
    RpFlowProfile p1, p2;
    uint8_t tiny[16 * 16];
    rp_flow_make_profile(tiny, 16, 16, 16, 1, &p1);
    CHECK(!p1.valid);
    p1.valid = 1; p1.frameW = 640; p1.frameH = 360;
    p2.valid = 1; p2.frameW = 1280; p2.frameH = 720;
    double dx, dy, cx, cy;
    CHECK(rp_flow_estimate(&p1, &p2, &dx, &dy, &cx, &cy) < 0);
}

// Simulate a calibration session with a known "true" game configuration and
// check the fit recovers it.
static void simulate_session(RpCalib* cal, const RpConfig* truth, double hfov, double offsetMs,
                             double noiseWidths, int withPitch)
{
    rp_cal_start(cal, 10000000, 0, 0);
    // Stick: varied turns for 12 s, 250 Hz reports
    double seg = 0; float vx = 0, vy = 0;
    for (uint64_t t = 10000000; t < 10000000 + RP_CAL_DURATION_US; t += 4000) {
        if (t >= seg) {
            double r = urand();
            vx = (float)((urand() < 0.5 ? -1 : 1) * (r < 0.2 ? 0.0 : 0.15 + 0.85 * urand()));
            vy = withPitch ? (float)((urand() - 0.5) * 1.2) : 0.0f;
            if (vy > 1) vy = 1;
            if (vy < -1) vy = -1;
            seg = t + 150000 + urand() * 600000;
        }
        rp_cal_add_stick(cal, t, vx, vy);
    }
    // Frames at 60 fps; content time = time the host had input up to, before offset
    const double fW = 0.5 / tan(hfov * RP_PI / 360.0);
    RpHistory* h = malloc(sizeof(RpHistory));
    rp_history_reset(h);
    for (int i = 0; i < cal->nStick; i++) rp_history_push(h, cal->stick[i].tUs, cal->stick[i].x, cal->stick[i].y);
    (void)h;
    double yawPrev = 0, pitchPrev = 0;
    uint64_t prevT = 0;
    for (uint64_t t = 10300000; t < 10000000 + RP_CAL_DURATION_US; t += 16667) {
        // Integrate the TRUE camera from the start to (t - offset)
        double yaw = 0, pitch = 0;
        RpConfig tc = *truth;
        tc.invertY = 0;
        // integrate in pieces from calibration start
        uint64_t trueT = t - (uint64_t)(offsetMs * 1000);
        double y1, p1;
        // rp_integrate clamps to 60 degrees, so integrate in 100 ms chunks
        for (uint64_t a = 10000000; a < trueT; a += 100000) {
            uint64_t b = a + 100000 < trueT ? a + 100000 : trueT;
            rp_integrate(h, &tc, a, b, &y1, &p1);
            yaw += y1; pitch += p1;
        }
        if (truth->invertY) pitch = -pitch;
        if (prevT) {
            double dx = -fW * (yaw - yawPrev) * RP_PI / 180.0 + (urand() - 0.5) * 2 * noiseWidths;
            double dy = fW * (pitch - pitchPrev) * RP_PI / 180.0 + (urand() - 0.5) * 2 * noiseWidths;
            rp_cal_add_frame(cal, prevT, t, dx, dy, 0.95, withPitch ? 0.95 : 0.2);
        }
        yawPrev = yaw; pitchPrev = pitch; prevT = t;
    }
    free(h);
}

static void test_fit(void)
{
    static RpCalib cal;
    RpCalResult r;

    struct { float yaw, pitch, dz, ex; int inv; double off, noise; } cases[] = {
        { 200, 120, 0.10f, 1.50f, 0,  8, 0.0005 },
        { 360,  90, 0.00f, 1.00f, 1, 20, 0.0005 },
        { 120, 120, 0.20f, 2.00f, 0, 34, 0.0010 },
        {  90,  60, 0.05f, 2.50f, 1,  0, 0.0003 },
    };
    for (size_t k = 0; k < sizeof(cases) / sizeof(cases[0]); k++) {
        RpConfig truth;
        rp_config_defaults(&truth);
        truth.yawSpeedDeg = cases[k].yaw; truth.pitchSpeedDeg = cases[k].pitch;
        truth.deadzone = cases[k].dz; truth.curveExp = cases[k].ex; truth.invertY = cases[k].inv;
        simulate_session(&cal, &truth, 90.0, cases[k].off, cases[k].noise, 1);
        rp_cal_fit(&cal, 90.0f, &r);
        printf("fit case %zu: %s\n", k, r.message);
        CHECK(r.ok);
        CHECK(r.pitchOk);
        NEAR(r.yawSpeedDeg, truth.yawSpeedDeg, truth.yawSpeedDeg * 0.05);
        NEAR(r.pitchSpeedDeg, truth.pitchSpeedDeg, truth.pitchSpeedDeg * 0.08);
        NEAR(r.deadzone, truth.deadzone, 0.051);
        NEAR(r.curveExp, truth.curveExp, 0.26);
        NEAR(r.latencyOffsetMs, cases[k].off, 4.1);
        CHECK(r.invertY == truth.invertY);
        CHECK(r.r2x > 0.9f);

        RpConfig applied;
        rp_config_defaults(&applied);
        rp_cal_apply(&r, &applied);
        NEAR(applied.yawSpeedDeg, r.yawSpeedDeg, 1e-3);
        CHECK(applied.invertY == truth.invertY);
    }

    // No vertical motion: yaw still calibrates, pitch is left alone
    {
        RpConfig truth;
        rp_config_defaults(&truth);
        truth.yawSpeedDeg = 250;
        simulate_session(&cal, &truth, 90.0, 10, 0.0005, 0);
        rp_cal_fit(&cal, 90.0f, &r);
        CHECK(r.ok);
        CHECK(!r.pitchOk);
        RpConfig applied;
        rp_config_defaults(&applied);
        float pitchBefore = applied.pitchSpeedDeg;
        rp_cal_apply(&r, &applied);
        NEAR(applied.pitchSpeedDeg, pitchBefore, 1e-6);
        NEAR(applied.yawSpeedDeg, 250, 12.5);
    }

    // Too few frames -> clear failure
    rp_cal_start(&cal, 1000000, 0, 0);
    rp_cal_fit(&cal, 90.0f, &r);
    CHECK(!r.ok);
    CHECK(strstr(r.message, "Not enough") != NULL);

    // Pure noise (video not related to stick) -> rejected
    {
        RpConfig truth;
        rp_config_defaults(&truth);
        simulate_session(&cal, &truth, 90.0, 10, 0.0, 1);
        for (int i = 0; i < cal.nFrames; i++) {
            cal.frames[i].dx = (float)((urand() - 0.5) * 0.02);
            cal.frames[i].dy = (float)((urand() - 0.5) * 0.02);
        }
        rp_cal_fit(&cal, 90.0f, &r);
        CHECK(!r.ok);
        printf("noise case: %s\n", r.message);
    }

    // Recording limits and done-ness
    rp_cal_start(&cal, 0, 0, 0);
    for (int i = 0; i < RP_CAL_MAX_STICK + 100; i++) rp_cal_add_stick(&cal, (uint64_t)i, (float)(i % 2), 0);
    CHECK(cal.nStick == RP_CAL_MAX_STICK);
    for (int i = 0; i < RP_CAL_MAX_FRAMES + 100; i++) rp_cal_add_frame(&cal, (uint64_t)i, (uint64_t)i + 1, 0, 0, 1, 1);
    CHECK(cal.nFrames == RP_CAL_MAX_FRAMES);
    rp_cal_add_frame(&cal, 5, 5, 0, 0, 1, 1);  // zero-length ignored (and full anyway)
    CHECK(!rp_cal_done(&cal, RP_CAL_DURATION_US - 1));
    CHECK(rp_cal_done(&cal, RP_CAL_DURATION_US));
    cal.active = 0;
    rp_cal_add_stick(&cal, 1, 0.5f, 0);
    CHECK(cal.nStick == RP_CAL_MAX_STICK);
}

int main(void)
{
    test_flow();
    test_fit();
    printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
