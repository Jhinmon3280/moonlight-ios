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
    static RpSmallFrame sa, sb;
    static uint8_t mask[RP_SW * RP_SH];
    for (int bps = 1; bps <= 2; bps++) {
        size_t stride = (size_t)w * bps + 64;   // padded rows like real pixel buffers
        uint8_t* a = calloc(stride * h, 1);
        uint8_t* b = calloc(stride * h, 1);
        double maxErrX = 0, maxErrY = 0, minConf = 1;
        double shifts[][2] = { {0, 0}, {0.01, 0}, {-0.023, 0}, {0.004, 0.006}, {-0.07, -0.02}, {0.05, 0.03},
                               {0.0015, -0.0035}, {0, 0.05}, {-0.03, 0.04}, {0.08, -0.04} };
        for (size_t k = 0; k < sizeof(shifts) / sizeof(shifts[0]); k++) {
            // Camera moves right by su -> picture content moves LEFT by su
            double su = shifts[k][0], sv = shifts[k][1];
            render(a, w, h, stride, 0.3, 0.2, 1, bps);
            render(b, w, h, stride, 0.3 + su, 0.2 + sv, 1, bps);
            rp_small_from_luma(a, w, h, stride, bps, &sa);
            rp_small_from_luma(b, w, h, stride, bps, &sb);
            CHECK(sa.valid && sb.valid);
            RpFlowResult fr;
            rp_flow_measure_pair(&sa, &sb, mask, &fr);
            double ex = fabs(fr.dx - (-su)), ey = fabs(fr.dy - (-sv));
            if (ex > maxErrX) maxErrX = ex;
            if (ey > maxErrY) maxErrY = ey;
            double conf = fr.confX < fr.confY ? fr.confX : fr.confY;
            if (conf < minConf) minConf = conf;
        }
        // Accurate to well under a profile sample (1/256 width = 0.0039)
        CHECK(maxErrX < 0.0015);
        CHECK(maxErrY < 0.0025);
        CHECK(minConf > 0.8);
        printf("flow (%d-byte): max error x %.5f, y %.5f widths, min confidence %.3f\n", bps, maxErrX, maxErrY, minConf);

        // Flat image -> no confidence
        memset(a, 100, stride * h); memset(b, 100, stride * h);
        rp_small_from_luma(a, w, h, stride, bps, &sa);
        rp_small_from_luma(b, w, h, stride, bps, &sb);
        RpFlowResult fr;
        rp_flow_measure_pair(&sa, &sb, mask, &fr);
        CHECK(fr.confX < RP_CAL_MIN_CONF);
        free(a); free(b);
    }

    // Too-small or mismatched frames are rejected
    uint8_t tiny[16 * 16];
    rp_small_from_luma(tiny, 16, 16, 16, 1, &sa);
    CHECK(!sa.valid);
    sa.valid = 1; sa.frameW = 640; sa.frameH = 360;
    sb.valid = 1; sb.frameW = 1280; sb.frameH = 720;
    RpFlowResult fr;
    rp_flow_measure_pair(&sa, &sb, mask, &fr);
    CHECK(fr.confX < 0);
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

// ---------------------------------------------------------------- perspective
// A real rotating camera: each pixel looks along a ray; the world is a
// textured cylinder around the player. Yaw rotation is exact, so edge motion
// is faster than center motion exactly as in a game.
typedef struct { double x0, y0, x1, y1; int val; } Box;   // screen fractions

// Cheaper non-periodic texture for the many perspective frames
static double world2(double u, double v)
{
    static double amp[10], fu[10], fv[10], ph[10];
    static int init = 0;
    if (!init) {
        for (int i = 0; i < 10; i++) {
            amp[i] = 12 + urand() * 22; fu[i] = 1.7 + urand() * 23; fv[i] = 1.3 + urand() * 23; ph[i] = urand() * 6.283;
        }
        init = 1;
    }
    double s = 128;
    for (int i = 0; i < 10; i++) s += amp[i] * sin(fu[i] * u * 6.283 + fv[i] * v * 6.283 * ((i % 3) * 0.5) + ph[i]);
    return s < 0 ? 0 : s > 255 ? 255 : s;
}

static void render_persp(uint8_t* img, int w, int h, double hfovDeg, double yawDeg, double pitchV,
                         const Box* boxes, int nBoxes)
{
    double f = (w * 0.5) / tan(hfovDeg * RP_PI / 360.0);
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            double px = x + 0.5 - w * 0.5, py = y + 0.5 - h * 0.5;
            double theta = yawDeg * RP_PI / 180.0 + atan(px / f);
            double v = py / sqrt(f * f + px * px) + pitchV;
            // Map cylinder (theta, v) into the texture: theta wraps every 2*pi
            double val = world2(theta / (2 * RP_PI) * 4.0, v * 0.7);
            int out = (int)(val + 0.5);
            double fx = (x + 0.5) / w, fy = (y + 0.5) / h;
            for (int b = 0; b < nBoxes; b++) {
                if (fx >= boxes[b].x0 && fx < boxes[b].x1 && fy >= boxes[b].y0 && fy < boxes[b].y1) {
                    // Textured HUD (static detail), not a flat box
                    out = boxes[b].val + (((x / 3) + (y / 3)) % 2 ? 40 : -40);
                }
            }
            img[(size_t)y * w + x] = (uint8_t)(out < 0 ? 0 : out > 255 ? 255 : out);
        }
    }
}

static void test_fov_and_hud(void)
{
    const int w = 512, h = 288;
    uint8_t* a = malloc((size_t)w * h);
    uint8_t* small = malloc(RP_HUD_W * RP_HUD_H);
    static RpCalib cal;
    static RpHudAccum hud;

    // HUD: minimap top-left, ammo bottom-right, objective text top-right,
    // crosshair in the center (ignored), and a big static character model
    // bottom-center (ignored: too big to be HUD).
    Box boxes[] = {
        { 0.08, 0.10, 0.18, 0.26, 150 },   // minimap: 8% from left, 10% from top
        { 0.84, 0.86, 0.93, 0.93, 160 },   // ammo: 7% from right and bottom
        { 0.78, 0.12, 0.90, 0.16, 170 },   // objective text
        { 0.49, 0.48, 0.51, 0.52, 200 },   // crosshair
        { 0.38, 0.50, 0.62, 1.00, 90 },    // character model (huge)
    };
    const int nBoxes = sizeof(boxes) / sizeof(boxes[0]);

    double fovs[] = { 60.0, 90.0, 110.0, 125.0 };
    for (int k = 0; k < 4; k++) {
        double hfov = fovs[k];
        rp_cal_start(&cal, 1000000, 0, 0);
        rp_hud_reset(&hud);
        static RpSmallFrame prev, cur;
        static uint8_t mask[RP_SW * RP_SH];
        prev.valid = 0;
        double yaw = 10.0, pv = 0.0;
        uint64_t t = 1000000;
        for (int i = 0; i < 140; i++, t += 16667) {
            // Varied moderate turning, both directions, some pitch: center motion
            // from 0.2% to 1.1% of the width per frame (60-330 deg/s at 90 deg FOV)
            double fWt = 0.5 / tan(hfov * RP_PI / 360.0);
            double centerW = 0.002 + 0.00045 * (i % 20);
            double rate = (i % 40 < 20 ? 1 : -1) * centerW / fWt * 180.0 / RP_PI;   // deg per frame
            yaw += rate;
            pv += ((i / 10) % 2 ? 0.004 : -0.004);
            render_persp(a, w, h, hfov, yaw, pv, boxes, nBoxes);
            rp_small_from_luma(a, w, h, w, 1, &cur);
            if (prev.valid) {
                RpFlowResult fr;
                rp_flow_measure_pair(&prev, &cur, mask, &fr);
                rp_cal_add_frame_bands(&cal, t - 16667, t, fr.dx, fr.dy, fr.confX, fr.confY, fr.bandDx, fr.bandConf);
                rp_hud_from_small(&cur, small);
                rp_hud_add(&hud, small, fabs(fr.dx) + fabs(fr.dy));
            }
            else {
                rp_hud_from_small(&cur, small);
                rp_hud_add(&hud, small, 0.0);
            }
            prev = cur;
        }
        int used;
        double est = rp_cal_estimate_fov(&cal, &used);
        printf("FOV %.0f: detected %.1f deg from %d frames\n", hfov, est, used);
        // Narrow FOVs bend the picture less, so they're harder to pin down
        // (and matter less: speed and FOV trade off in the fit)
        NEAR(est, hfov, 3.0 + (hfov < 90.0 ? (90.0 - hfov) / 10.0 : 0.0));

        RpHudResult hr;
        rp_hud_result(&hud, &hr);
        char rowbuf[RP_HUD_CX + 1];
        if (k == 1) {
            printf("HUD map (90 deg):\n");
            for (int y = 0; y < RP_HUD_CY; y++) {
                for (int x = 0; x < RP_HUD_CX; x++) rowbuf[x] = (hr.mask[y] >> x) & 1 ? '#' : '.';
                rowbuf[RP_HUD_CX] = 0;
                printf("  %s\n", rowbuf);
            }
        }
        printf("HUD: ok %d, %d elements, max border %.1f%%\n", hr.ok, hr.elements, hr.maxMarginPct);
        CHECK(hr.ok);
        CHECK(hr.elements == 3);                 // minimap, ammo, objective (not crosshair/character)
        // Nearest element edge: ammo at 7% from right/bottom. The result must
        // never be larger than the truth, and within ~2 cells (5.6%) of it.
        CHECK(hr.maxMarginPct <= 7.0f + 1e-3);
        CHECK(hr.maxMarginPct >= 7.0f - 2.0f * 100.0f / RP_HUD_CY - 0.01f);
    }

    // No HUD at all -> no limit
    rp_hud_reset(&hud);
    {
        static RpSmallFrame sf;
        for (int i = 0; i < 60; i++) {
            render_persp(a, w, h, 90.0, 10.0 + i * 1.5, 0.0, NULL, 0);
            rp_small_from_luma(a, w, h, w, 1, &sf);
            rp_hud_from_small(&sf, small);
            rp_hud_add(&hud, small, 0.02);
        }
    }
    RpHudResult none;
    rp_hud_result(&hud, &none);
    CHECK(none.ok && none.elements == 0 && none.maxMarginPct == 0.0f);

    // Too little motion -> not ok (can't tell HUD from a still scene)
    rp_hud_reset(&hud);
    for (int i = 0; i < 60; i++) { rp_hud_add(&hud, small, 0.001); }
    rp_hud_result(&hud, &none);
    CHECK(!none.ok);

    free(a);
    free(small);
}

// Makes synthetic center motion look like a real measurement at this FOV:
// band motion with perspective, and main motion averaged over the wide region
static void add_perspective(RpCalib* cal, double fov, double mE, double mC)
{
    double fW = 0.5 / tan(fov * RP_PI / 360.0);
    double kEdge = (1 + mE / (fW * fW)) / (1 + mC / (fW * fW));
    double kx = 1.0 + rp_flow_mean_sq_x() / (fW * fW);
    double ky = 1.0 + rp_flow_mean_sq_y(9.0 / 16.0) / (fW * fW);
    cal->aspect = 9.0f / 16.0f;
    for (int i = 0; i < cal->nFrames; i++) {
        RpCalFrame* f = &cal->frames[i];
        f->bandDx[1] = f->dx * (float)(1 + mC / (fW * fW));
        f->bandDx[0] = f->bandDx[2] = (float)(f->bandDx[1] * kEdge);
        f->bandConf[0] = f->bandConf[1] = f->bandConf[2] = 0.9f;
        f->dx = (float)(f->dx * kx);
        f->dy = (float)(f->dy * ky);
    }
}

// The real thing, end to end: render a 3D game view (with HUD and a static
// character) driven by a stick through a known game camera, measure motion
// from the pixels exactly like the app, run the full calibration, and check
// it recovers the game's settings.
static void test_rendered_calibration(void)
{
    const int w = 512, h = 288;   // the working copy's size (real streams are larger)
    uint8_t* img = malloc((size_t)w * h);
    uint8_t* hsmall = malloc(RP_HUD_W * RP_HUD_H);
    static RpCalib cal;
    static RpHudAccum hud;
    static RpSmallFrame prev, cur;
    static uint8_t mask[RP_SW * RP_SH];
    Box boxes[] = {
        { 0.08, 0.10, 0.18, 0.26, 150 },   // minimap
        { 0.84, 0.86, 0.93, 0.93, 160 },   // ammo
        { 0.78, 0.12, 0.90, 0.16, 170 },   // objective text
        { 0.49, 0.48, 0.51, 0.52, 200 },   // crosshair
        { 0.38, 0.50, 0.62, 1.00, 90 },    // character model
    };
    const double fovs[] = { 80.0, 105.0 };
    for (int fi = 0; fi < 2; fi++) {
        const double fov = fovs[fi];
        RpConfig truth;
        rp_config_defaults(&truth);
        truth.yawSpeedDeg = 200.0f; truth.pitchSpeedDeg = 110.0f;
        truth.deadzone = 0.10f; truth.curveExp = 1.5f;

        rp_cal_start(&cal, 1000000, 0, 0);
        rp_hud_reset(&hud);
        prev.valid = 0;
        // Stick: varied turns with stops; the game camera integrates it per ms
        double yaw = 20.0, pitch = 0.0;
        float sx = 0, sy = 0;
        uint64_t nextSeg = 1000000;
        const uint64_t frameUs = 16667;
        uint64_t nextFrame = 1000000 + frameUs, lastFrameT = 0;
        int frames = 0;
        for (uint64_t t = 1000000; t < 1000000 + 8000000; t += 1000) {   // 8 s keeps the test quick
            if (t >= nextSeg) {
                double r = urand();
                sx = r < 0.15 ? 0.0f : (float)((urand() < 0.5 ? -1 : 1) * (0.25 + 0.6 * urand()));
                sy = (float)((urand() - 0.5) * 0.6);
                if (pitch > 8 && sy > 0) sy = -sy;      // stay near the horizon
                if (pitch < -8 && sy < 0) sy = -sy;
                nextSeg = t + 200000 + (uint64_t)(urand() * 500000);
                rp_cal_add_stick(&cal, t, sx, sy);
            }
            float ox, oy;
            rp_apply_curve(&truth, sx, sy, &ox, &oy);
            yaw += ox * truth.yawSpeedDeg / 1000.0;
            pitch += oy * truth.pitchSpeedDeg / 1000.0;
            if (t >= nextFrame) {
                nextFrame += frameUs;
                // Camera up -> world moves down on screen: cylinder v offset ~ -pitch
                render_persp(img, w, h, fov, yaw, -tan(pitch * RP_PI / 180.0), boxes, 5);
                rp_small_from_luma(img, w, h, w, 1, &cur);
                rp_hud_from_small(&cur, hsmall);
                if (prev.valid) {
                    RpFlowResult fr;
                    rp_flow_measure_pair(&prev, &cur, mask, &fr);
                    rp_cal_add_flow(&cal, lastFrameT, t, &fr);
                    rp_hud_add(&hud, hsmall, fabs(fr.dx) + fabs(fr.dy));
                }
                else {
                    rp_hud_add(&hud, hsmall, 0.0);
                }
                prev = cur;
                lastFrameT = t;
                frames++;
            }
        }
        RpConfig start;
        rp_config_defaults(&start);
        RpCalFullResult r;
        rp_cal_full(&cal, &hud, &start, 30.0, 0.0, 0.0, &r);
        printf("rendered %.0f deg game (%d frames):\n%s\n", fov, frames, r.summary);
        CHECK(r.fit.ok);
        CHECK(r.fovOk);
        NEAR(r.fovDeg, fov, 6.0);
        // What reprojection actually uses is how fast the picture moves on
        // screen: focal length x turn speed. FOV and speed trade off against
        // each other in the fit, so check that product (within 5%).
        {
            double fTrue = 0.5 / tan(fov * RP_PI / 360.0), fEst = 0.5 / tan(r.fovDeg * RP_PI / 360.0);
            NEAR(fEst * r.fit.yawSpeedDeg, fTrue * 200.0, fTrue * 200.0 * 0.05);
            NEAR(fEst * r.fit.pitchSpeedDeg, fTrue * 110.0, fTrue * 110.0 * 0.15);
            printf("  screen speed: X %.1f%%, Y %.1f%% of true\n",
                   100.0 * fEst * r.fit.yawSpeedDeg / (fTrue * 200.0), 100.0 * fEst * r.fit.pitchSpeedDeg / (fTrue * 110.0));
        }
        CHECK(r.fit.invertY == 0);
        NEAR(r.fit.latencyOffsetMs, 0.0, 6.0);
        CHECK(r.hud.ok);
        CHECK(r.hud.elements >= 2 && r.hud.elements <= 4);
        CHECK(r.allowedPct <= 7.0f + 1e-3);
    }
    free(img);
    free(hsmall);
}

static void test_full_setup(void)
{
    static RpCalib cal;
    RpConfig truth;
    rp_config_defaults(&truth);
    truth.yawSpeedDeg = 240; truth.pitchSpeedDeg = 150; truth.deadzone = 0.10f; truth.curveExp = 1.5f;

    // Speeds/latency session (synthetic flows) plus band data consistent with a 90 deg FOV
    simulate_session(&cal, &truth, 90.0, 12, 0.0004, 1);
    double mE = 0.5 * (rp_band_mean_sq(0) + rp_band_mean_sq(2)), mC = rp_band_mean_sq(1);
    double fW = 0.5 / tan(45.0 * RP_PI / 180.0);
    double kEdge = (1 + mE / (fW * fW)) / (1 + mC / (fW * fW));
    add_perspective(&cal, 90.0, mE, mC);

    // HUD element near the top-left: cells x 4-8, y 3-5
    RpHudAccum* hud = calloc(1, sizeof(RpHudAccum));
    hud->framesUsed = 50;
    for (int y = 3; y < 6; y++) for (int x = 4; x < 9; x++) {
        hud->judged[y * RP_HUD_CX + x] = 30; hud->staticVotes[y * RP_HUD_CX + x] = 30;
    }
    // Expected limit: distance to the nearest edge minus one padding cell
    double expLeft = 100.0 * (4 - 1) / RP_HUD_CX, expTop = 100.0 * (3 - 1) / RP_HUD_CY;
    double expAllowed = expLeft < expTop ? expLeft : expTop;

    RpConfig prev;
    rp_config_defaults(&prev);
    prev.hfovDeg = 75.0f;   // user never set it right
    RpCalFullResult r;
    rp_cal_full(&cal, hud, &prev, 40.0, 0.0, 0.0, &r);
    printf("full setup:\n%s\n", r.summary);
    CHECK(r.fit.ok);
    CHECK(r.fovOk);
    NEAR(r.fovDeg, 90.0, 1.5);
    NEAR(r.fit.yawSpeedDeg, 240.0, 12.0);   // fitted with the detected FOV, not the wrong 75
    CHECK(r.hud.ok && r.hud.elements == 1);
    NEAR(r.allowedPct, expAllowed, 0.01);
    CHECK(r.neededPct > r.allowedPct);       // vigorous turning at 240 deg/s, 40 ms window
    CHECK(r.recommendGameFov > 90 && r.recommendGameFov <= 150);
    CHECK(!r.wideAuto);
    CHECK(strstr(r.summary, "set the game's FOV to") != NULL);
    // The recommended FOV really gives the needed border
    {
        RpConfig w; rp_config_defaults(&w);
        w.hfovDeg = (float)r.recommendGameFov; w.viewFovDeg = 90.0f;
        RpTransform t = rp_compute_transform(&w, 0, 0, 1, 1);
        CHECK((t.scale - 1) * 50.0 >= r.neededPct - 0.01);
    }

    RpConfig applied = prev;
    rp_cal_apply_full(&r, &applied);
    NEAR(applied.hfovDeg, 90.0, 1.5);
    NEAR(applied.baseFovDeg, 90.0, 1.5);
    NEAR(applied.hudMaxPct, r.allowedPct, 0.01);
    CHECK(applied.marginPct <= rp_az_max_pct(&applied) + 1e-4);
    CHECK(!rp_wide_fov_active(&applied));

    // Player follows the tip: raises the game's FOV, calibrates again -> wide FOV turns on by itself
    double newFov = r.recommendGameFov;
    double fW2 = 0.5 / tan(newFov * RP_PI / 360.0);
    double kEdge2 = (1 + mE / (fW2 * fW2)) / (1 + mC / (fW2 * fW2));
    simulate_session(&cal, &truth, newFov, 12, 0.0004, 1);
    add_perspective(&cal, newFov, mE, mC);
    (void)kEdge2;
    RpCalFullResult r2;
    rp_cal_full(&cal, hud, &applied, 40.0, 0.0, 0.0, &r2);
    printf("after raising FOV:\n%s\n", r2.summary);
    CHECK(r2.fit.ok && r2.fovOk && r2.wideAuto);
    NEAR(r2.fovDeg, newFov, 2.0);
    NEAR(r2.viewFovDeg, 90.0, 1.5);
    rp_cal_apply_full(&r2, &applied);
    CHECK(rp_wide_fov_active(&applied));
    NEAR(applied.viewFovDeg, 90.0, 1.5);
    NEAR(applied.baseFovDeg, 90.0, 1.5);     // usual view remembered
    CHECK(strstr(r2.summary, "Wide FOV ON") != NULL);

    // Back to the normal FOV -> wide FOV turns off again
    simulate_session(&cal, &truth, 90.0, 12, 0.0004, 1);
    add_perspective(&cal, 90.0, mE, mC);
    (void)kEdge;
    RpCalFullResult r3;
    rp_cal_full(&cal, hud, &applied, 40.0, 0.0, 0.0, &r3);
    rp_cal_apply_full(&r3, &applied);
    CHECK(!rp_wide_fov_active(&applied));

    // HUD touching the edge -> zoom off entirely, and auto zoom respects it
    {
        RpHudAccum* edge = calloc(1, sizeof(RpHudAccum));
        edge->framesUsed = 50;
        for (int y = 10; y < 13; y++) for (int x = 0; x < 3; x++) {
            edge->judged[y * RP_HUD_CX + x] = 30; edge->staticVotes[y * RP_HUD_CX + x] = 30;
        }
        RpCalFullResult re;
        rp_cal_full(&cal, edge, &prev, 40.0, 0.0, 0.0, &re);
        CHECK(re.allowedPct < 1.0f);
        CHECK(strstr(re.summary, "zoom is off") != NULL);
        CHECK(re.recommendGameFov > 0);
        RpConfig ce = prev;
        rp_cal_apply_full(&re, &ce);
        CHECK(rp_az_max_pct(&ce) < 1.0f);
        CHECK(ce.marginPct <= rp_az_max_pct(&ce) + 1e-4);
        static RpAutoZoom az;
        rp_az_reset(&az);
        for (int i = 0; i < 120 * 20; i++) rp_az_step(&az, &ce, (i % 240) < 120 ? 6.0 : 0.0, 0.0, 1.0 / 120);
        CHECK(ce.marginPct <= rp_az_max_pct(&ce) + 1e-4);
        free(edge);
    }

    // Black bars beside the video reduce the border needed
    RpCalFullResult r4;
    rp_cal_full(&cal, NULL, &prev, 40.0, 0.10, 0.0, &r4);
    CHECK(r4.neededPct < r.neededPct);
    CHECK(strstr(r4.summary, "HUD: not enough turning") != NULL);

    free(hud);
}

int main(void)
{
    test_flow();
    test_fit();
    test_fov_and_hud();
    test_full_setup();
    test_rendered_calibration();
    printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
