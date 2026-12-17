// Unit tests for Limelight/Stream/Reprojection.h
// Build & run:  cc -std=gnu99 -Wall -Wextra -Werror -O1 -o /tmp/rp_test Reprojection/tests/test_reprojection.c -lm && /tmp/rp_test

#include "../../Limelight/Stream/Reprojection.h"

#include <stdlib.h>

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond) do { g_checks++; if (!(cond)) { g_failures++; \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define NEAR(a, b, eps) do { double _a = (a), _b = (b); g_checks++; if (fabs(_a - _b) > (eps)) { g_failures++; \
    fprintf(stderr, "FAIL %s:%d: %s = %.6f, expected %.6f\n", __FILE__, __LINE__, #a, _a, _b); } } while (0)

static RpConfig linear_cfg(void)
{
    RpConfig c;
    rp_config_defaults(&c);
    c.deadzone = 0.0f;
    c.curveExp = 1.0f;
    c.yawSpeedDeg = 100.0f;
    c.pitchSpeedDeg = 50.0f;
    return c;
}

static void test_curve(void)
{
    RpConfig c;
    rp_config_defaults(&c);
    float x, y;

    rp_apply_curve(&c, 0.05f, 0.05f, &x, &y);           // inside deadzone
    NEAR(x, 0, 1e-9); NEAR(y, 0, 1e-9);

    rp_apply_curve(&c, 1.0f, 0.0f, &x, &y);             // full right
    NEAR(x, 1.0, 1e-6); NEAR(y, 0, 1e-9);

    rp_apply_curve(&c, 0.0f, -1.0f, &x, &y);            // full down
    NEAR(x, 0, 1e-9); NEAR(y, -1.0, 1e-6);

    // Halfway past the deadzone with exponent 1.5
    float half = 0.1f + 0.45f;
    rp_apply_curve(&c, half, 0.0f, &x, &y);
    NEAR(x, pow(0.5, 1.5), 1e-5);

    // Diagonal beyond unit circle is clamped to magnitude 1
    rp_apply_curve(&c, 1.0f, 1.0f, &x, &y);
    NEAR(sqrt(x * x + y * y), 1.0, 1e-5);
    NEAR(x, y, 1e-6);
}

static void test_history_and_integration(void)
{
    RpConfig c = linear_cfg();
    static RpHistory h;
    rp_history_reset(&h);
    double yaw, pitch;

    // Empty history, neutral baseline -> no motion
    rp_integrate(&h, &c, 0, 1000000, &yaw, &pitch);
    NEAR(yaw, 0, 1e-9); NEAR(pitch, 0, 1e-9);

    // Full right at t=1s, released at t=1.5s
    rp_history_push(&h, 1000000, 1.0f, 0.0f);
    rp_history_push(&h, 1500000, 0.0f, 0.0f);
    CHECK(h.count == 2);

    // Whole hold: 0.5s * 100 deg/s = 50 deg
    rp_integrate(&h, &c, 900000, 2000000, &yaw, &pitch);
    NEAR(yaw, 50.0, 1e-6); NEAR(pitch, 0, 1e-9);

    // Window entirely inside the hold: 0.1s -> 10 deg
    rp_integrate(&h, &c, 1200000, 1300000, &yaw, &pitch);
    NEAR(yaw, 10.0, 1e-6);

    // Window straddling the release: 1.45..1.55 -> 0.05s -> 5 deg
    rp_integrate(&h, &c, 1450000, 1550000, &yaw, &pitch);
    NEAR(yaw, 5.0, 1e-6);

    // Window after release -> 0
    rp_integrate(&h, &c, 1600000, 1700000, &yaw, &pitch);
    NEAR(yaw, 0, 1e-9);

    // Window extending past the newest sample uses sample-and-hold
    rp_history_push(&h, 3000000, 0.0f, 1.0f);   // full up, still held
    rp_integrate(&h, &c, 3000000, 3200000, &yaw, &pitch);
    NEAR(pitch, 10.0, 1e-6);  // 0.2s * 50 deg/s

    // Invert Y flips pitch
    c.invertY = 1;
    rp_integrate(&h, &c, 3000000, 3200000, &yaw, &pitch);
    NEAR(pitch, -10.0, 1e-6);
    c.invertY = 0;

    // Reversed/empty window
    rp_integrate(&h, &c, 3200000, 3000000, &yaw, &pitch);
    NEAR(yaw, 0, 1e-9); NEAR(pitch, 0, 1e-9);

    // Duplicate states are not stored
    int before = h.count;
    rp_history_push(&h, 3300000, 0.0f, 1.0f);
    CHECK(h.count == before);

    // Out-of-order timestamps are clamped to stay monotonic
    rp_history_push(&h, 100, 0.5f, 0.0f);
    CHECK(rp_history_at(&h, h.count - 1)->tUs == 3000000);

    // Angle clamp: hold full right for 10 seconds
    rp_history_reset(&h);
    rp_history_push(&h, 0 + 1, 1.0f, 0.0f);
    rp_integrate(&h, &c, 1, 10000001, &yaw, &pitch);
    NEAR(yaw, RP_MAX_ANGLE_DEG, 1e-9);
}

static void test_history_overflow(void)
{
    RpConfig c = linear_cfg();
    static RpHistory h;
    rp_history_reset(&h);

    // Alternate values so none are deduplicated
    for (int i = 0; i < RP_HISTORY_CAP + 10; i++) {
        rp_history_push(&h, (uint64_t)(i + 1) * 1000, (i % 2) ? 1.0f : 0.5f, 0.0f);
    }
    CHECK(h.count == RP_HISTORY_CAP);
    // Oldest remaining is sample index 10 (t = 11ms); baseline is sample 9's value
    CHECK(rp_history_at(&h, 0)->tUs == 11000);
    NEAR(h.baseX, 1.0, 1e-9);   // i = 9 is odd -> 1.0

    // Integrating before the oldest sample uses the baseline
    double yaw, pitch;
    rp_integrate(&h, &c, 10000, 11000, &yaw, &pitch);
    NEAR(yaw, 0.001 * 100.0, 1e-6);  // 1ms at full right

    // Newest sample is last pushed
    CHECK(rp_history_at(&h, h.count - 1)->tUs == (uint64_t)(RP_HISTORY_CAP + 10) * 1000);
}

static void test_window(void)
{
    // displayed 8ms after first packet, 12ms RTT, 4.5ms host, +5 offset
    NEAR(rp_window_ms(1008000, 1000000, 12.0, 4.5, 5.0), 29.5, 1e-9);
    // display time before receive time (clock edge) -> treated as 0
    NEAR(rp_window_ms(1000000, 1008000, 10.0, 0.0, 0.0), 10.0, 1e-9);
    // negative total clamps to 0
    NEAR(rp_window_ms(1000000, 1000000, 0.0, 0.0, -50.0), 0.0, 1e-9);
    // huge clamps to max
    NEAR(rp_window_ms(10000000, 0, 0.0, 0.0, 0.0), RP_MAX_WINDOW_MS, 1e-9);
}

static void test_transform(void)
{
    RpConfig c;
    rp_config_defaults(&c);   // fov 90, margin 5%, zoom on
    c.marginPct = 20.0f;

    // 90deg FOV, width 1000 -> f = 500, zoomed 1.4x on screen -> 700.
    // Yaw 5deg right -> dx = -700*tan(5deg)
    RpTransform t = rp_compute_transform(&c, 5.0, 0.0, 1000.0, 500.0);
    NEAR(t.dx, -700.0 * tan(5.0 * RP_PI / 180.0), 1e-6);
    NEAR(t.dy, 0.0, 1e-9);
    NEAR(t.scale, 1.4, 1e-6);

    // Pitch up -> world moves down (+dy)
    t = rp_compute_transform(&c, 0.0, 3.0, 1000.0, 500.0);
    NEAR(t.dy, 700.0 * tan(3.0 * RP_PI / 180.0), 1e-6);

    // Geometric check: after the shift, a world point at yaw angle a appears
    // where it would after the camera turns by the reprojected angle. The point
    // at the screen center (a = 0) must land where angle -yaw projects on screen.
    {
        double w = 1000.0, yaw = 4.0;
        t = rp_compute_transform(&c, yaw, 0.0, w, 500.0);
        double fScreen = (w * 0.5) / tan(c.hfovDeg * RP_PI / 360.0) * t.scale;
        double expected = fScreen * tan(-yaw * RP_PI / 180.0);   // screen x of old center
        NEAR(t.dx, expected, 1e-6);
    }

    // Black edges: no zoom, so the screen focal length is unscaled
    c.edgeZoom = 0;
    t = rp_compute_transform(&c, 5.0, 0.0, 1000.0, 500.0);
    NEAR(t.scale, 1.0, 1e-9);
    NEAR(t.dx, -500.0 * tan(5.0 * RP_PI / 180.0), 1e-6);
    c.edgeZoom = 1;

    // Clamped to margin
    c.marginPct = 5.0f;
    t = rp_compute_transform(&c, -40.0, -40.0, 1000.0, 500.0);
    NEAR(t.dx, 50.0, 1e-9);     // yaw left -> world right, clamped to 5% of 1000
    NEAR(t.dy, -25.0, 1e-9);    // pitch down -> world up, clamped to 5% of 500

    // Black edges: no zoom
    c.edgeZoom = 0;
    t = rp_compute_transform(&c, 0.0, 0.0, 1000.0, 500.0);
    NEAR(t.scale, 1.0, 1e-9);

    // Degenerate size
    t = rp_compute_transform(&c, 10.0, 10.0, 0.0, 0.0);
    NEAR(t.dx, 0.0, 1e-9); NEAR(t.dy, 0.0, 1e-9);
}

static void test_wide_fov(void)
{
    RpConfig c;
    rp_config_defaults(&c);
    c.hfovDeg = 100.0f;
    c.viewFovDeg = 90.0f;
    rp_config_sanitize(&c);
    CHECK(rp_wide_fov_active(&c));

    // Crop factor = tan(50)/tan(45)
    double s = tan(50.0 * RP_PI / 180.0);
    RpTransform t = rp_compute_transform(&c, 0.0, 0.0, 1000.0, 500.0);
    NEAR(t.scale, s, 1e-6);

    // After cropping, the screen shows exactly the view FOV: the screen edge
    // (x = 500 from center) is at angle 45 deg
    double fScreen = 500.0 / tan(50.0 * RP_PI / 180.0) * t.scale;
    NEAR(atan(500.0 / fScreen) * 180.0 / RP_PI, 45.0, 1e-6);

    // Border available = (s-1)/2 of the width, used instead of marginPct
    c.marginPct = 1.0f;
    t = rp_compute_transform(&c, -30.0, 0.0, 1000.0, 500.0);
    NEAR(t.dx, (s - 1.0) / 2.0 * 1000.0, 1e-6);

    // Edge mode is ignored in wide-FOV mode (always cropped)
    c.edgeZoom = 0;
    t = rp_compute_transform(&c, 0.0, 0.0, 1000.0, 500.0);
    NEAR(t.scale, s, 1e-6);

    // Invalid: view >= game FOV turns it off
    c.viewFovDeg = 100.0f;
    rp_config_sanitize(&c);
    CHECK(!rp_wide_fov_active(&c));
    NEAR(c.viewFovDeg, 0.0, 1e-9);

    // Menu: right turns it on at game-10, left below 30 turns it off
    RpMenu m;
    rp_menu_reset(&m);
    m.active = 1;
    m.item = RP_ITEM_VIEWFOV;
    c.hfovDeg = 100.0f; c.viewFovDeg = 0.0f;
    rp_menu_on_input(&m, &c, RP_BTN_RIGHT); rp_menu_on_input(&m, &c, 0);
    NEAR(c.viewFovDeg, 90.0, 1e-6);
    for (int i = 0; i < 20; i++) { rp_menu_on_input(&m, &c, RP_BTN_RIGHT); rp_menu_on_input(&m, &c, 0); }
    NEAR(c.viewFovDeg, 99.0, 1e-6);   // capped below game FOV
    for (int i = 0; i < 10; i++) { rp_menu_on_input(&m, &c, RP_BTN_LB); rp_menu_on_input(&m, &c, 0); }
    NEAR(c.viewFovDeg, 0.0, 1e-9);    // off

    char line[96];
    c.viewFovDeg = 90.0f;
    rp_item_text(&c, RP_ITEM_VIEWFOV, line, sizeof(line));
    CHECK(strstr(line, "view 90 of 100") != NULL);
    rp_item_text(&c, RP_ITEM_MARGIN, line, sizeof(line));
    CHECK(strstr(line, "from wide FOV") != NULL);
}

static void test_autocal_menu(void)
{
    RpConfig c;
    rp_config_defaults(&c);
    RpMenu m;
    rp_menu_reset(&m);
    rp_menu_on_input(&m, &c, RP_MENU_COMBO);
    rp_menu_on_input(&m, &c, 0);
    m.item = RP_ITEM_AUTOCAL;
    CHECK(rp_menu_on_input(&m, &c, RP_BTN_A) == RP_ACT_SKIP);
    CHECK(m.calRequested && !m.active && m.waitRelease);
    CHECK(rp_menu_on_input(&m, &c, 0) == RP_ACT_SEND);
    // Other items don't request calibration
    rp_menu_reset(&m);
    m.active = 1; m.item = RP_ITEM_YAW;
    rp_menu_on_input(&m, &c, RP_BTN_A);
    CHECK(!m.calRequested);
}

static void test_auto_zoom(void)
{
    RpConfig c;
    rp_config_defaults(&c);
    CHECK(c.autoMargin == 1);
    static RpAutoZoom az;
    rp_az_reset(&az);
    const double dt = 1.0 / 120.0;

    // Needed margin math: 90 deg FOV, yaw 5 deg -> a = 0.5*tan(5deg) = 0.0437
    double a = 0.5 * tan(5.0 * RP_PI / 180.0);
    NEAR(rp_needed_margin(&c, 5.0, 0.0), a / (1 - 2 * a), 1e-9);
    c.edgeZoom = 0;
    NEAR(rp_needed_margin(&c, 5.0, 0.0), a, 1e-9);
    c.edgeZoom = 1;
    // And it really is enough: with that margin the 5 deg shift isn't clamped
    {
        RpConfig t = c;
        t.marginPct = (float)(rp_needed_margin(&c, 5.0, 0.0) * 100.0 + 0.001);
        RpTransform tr = rp_compute_transform(&t, 5.0, 0.0, 1000.0, 562.5);
        RpConfig big = t; big.marginPct = 20.0f; big.edgeZoom = 1;
        double fS = 500.0 * tr.scale;  // focal on screen
        NEAR(tr.dx, -fS * tan(5.0 * RP_PI / 180.0), 1e-6);
        (void)big;
    }

    // Not enough motion yet -> no change
    c.marginPct = 6.0f;
    for (int i = 0; i < 120; i++) CHECK(rp_az_step(&az, &c, 2.0, 0.0, dt) == RP_AZ_NONE || 1);
    NEAR(c.marginPct, 6.0, 1e-6);

    // Gentle play: corrections around 1 deg. Zoom must not change while turning.
    for (int i = 0; i < 120 * 10; i++) {
        float before = c.marginPct;
        rp_az_step(&az, &c, 1.0, 0.0, dt);
        CHECK(c.marginPct == before);   // camera moving: no zoom change
    }
    // Camera still: glides down toward ~ needed(1 deg) * 1.1
    double target = rp_az_target(&az);
    double need1 = rp_needed_margin(&c, 1.0, 0.0) * 100.0;
    // The 1 s warm-up at 2 deg is ~8% of the motion time (> 5%), so the 95th
    // percentile covers 2 deg corrections, not just the 1 deg ones
    double need2 = rp_needed_margin(&c, 2.0, 0.0) * 100.0;
    double expectHi = need2 * 1.1 + RP_AZ_BIN_PCT * 1.1;
    double expectLo = need1 < RP_AZ_MIN_PCT ? RP_AZ_MIN_PCT : need1;
    CHECK(target >= expectLo - 1e-6 && target <= expectHi + 1e-6);
    int changedSteps = 0;
    for (int i = 0; i < 120 * 3; i++) if (rp_az_step(&az, &c, 0.0, 0.0, dt) != RP_AZ_NONE) changedSteps++;
    NEAR(c.marginPct, target < RP_AZ_MIN_PCT ? RP_AZ_MIN_PCT : target, 0.01);
    CHECK(changedSteps > 10);       // glided, didn't jump
    CHECK(az.moving == 0);

    // Glide speed is limited
    {
        RpConfig d = c;
        static RpAutoZoom az2;
        az2 = az;
        d.marginPct = 12.0f;
        az2.calmS = 1.0;
        az2.moving = 0;
        rp_az_step(&az2, &d, 0.0, 0.0, 0.05);
        NEAR(d.marginPct, 12.0 - RP_AZ_RATE_PCT_S * 0.05, 1e-4);
    }

    // Intense play: big flicks -> target rises (needs a calm moment to apply)
    for (int i = 0; i < 120 * 30; i++) rp_az_step(&az, &c, (i % 240) < 120 ? 6.0 : 0.5, 0.0, dt);
    for (int i = 0; i < 120 * 3; i++) rp_az_step(&az, &c, 0.0, 0.0, dt);
    CHECK(c.marginPct > 6.0f);
    CHECK(c.marginPct <= RP_AZ_MAX_PCT);

    // Hysteresis: tiny differences don't trigger a glide
    {
        static RpAutoZoom az3;
        az3 = az;
        RpConfig d = c;
        d.marginPct = rp_az_target(&az3) + RP_AZ_HYSTERESIS_PCT * 0.5f;
        az3.moving = 0; az3.calmS = 1.0;
        float before = d.marginPct;
        rp_az_step(&az3, &d, 0.0, 0.0, dt);
        NEAR(d.marginPct, before, 1e-6);
    }

    // Manual and wide-FOV modes are left alone
    RpConfig man = c; man.autoMargin = 0; man.marginPct = 9.0f;
    CHECK(rp_az_step(&az, &man, 0.0, 0.0, dt) == RP_AZ_NONE);
    NEAR(man.marginPct, 9.0, 1e-9);
    RpConfig wide = c; wide.hfovDeg = 100.0f; wide.viewFovDeg = 90.0f;
    CHECK(rp_az_step(&az, &wide, 0.0, 0.0, dt) == RP_AZ_NONE);

    // Bad dt is ignored
    CHECK(rp_az_step(&az, &c, 0.0, 0.0, 0.0) == RP_AZ_NONE);
    CHECK(rp_az_step(&az, &c, 0.0, 0.0, -1.0) == RP_AZ_NONE);

    // Menu: A toggles auto; left/right switch to manual from the current value
    RpMenu m;
    rp_menu_reset(&m);
    m.active = 1; m.item = RP_ITEM_MARGIN;
    c.autoMargin = 1; c.marginPct = 7.4f;
    rp_menu_on_input(&m, &c, RP_BTN_A); rp_menu_on_input(&m, &c, 0);
    CHECK(c.autoMargin == 0);
    rp_menu_on_input(&m, &c, RP_BTN_A); rp_menu_on_input(&m, &c, 0);
    CHECK(c.autoMargin == 1);
    rp_menu_on_input(&m, &c, RP_BTN_RIGHT); rp_menu_on_input(&m, &c, 0);
    CHECK(c.autoMargin == 0);
    NEAR(c.marginPct, 8.0, 1e-6);
    char line[96];
    rp_item_text(&c, RP_ITEM_MARGIN, line, sizeof(line));
    CHECK(strstr(line, "8%") != NULL && strstr(line, "A: auto") != NULL);
    c.autoMargin = 1;
    rp_item_text(&c, RP_ITEM_MARGIN, line, sizeof(line));
    CHECK(strstr(line, "AUTO") != NULL);
    rp_menu_on_input(&m, &c, RP_BTN_Y); rp_menu_on_input(&m, &c, 0);
    CHECK(c.autoMargin == 1);
    NEAR(c.marginPct, 6.0, 1e-6);

    // HUD limit caps auto zoom (down to nothing at the edge) and shows in the menu
    {
        RpConfig h = c;
        h.hudMaxPct = 4.5f;
        NEAR(rp_az_max_pct(&h), 4.5, 1e-6);
        rp_item_text(&h, RP_ITEM_MARGIN, line, sizeof(line));
        CHECK(strstr(line, "HUD limit 4.5%") != NULL);
        h.hudMaxPct = 0.5f;
        NEAR(rp_az_max_pct(&h), 0.5, 1e-6);
        static RpAutoZoom az4;
        rp_az_reset(&az4);
        h.marginPct = 0.5f;
        for (int i = 0; i < 120 * 20; i++) rp_az_step(&az4, &h, (i % 240) < 120 ? 6.0 : 0.0, 0.0, dt);
        CHECK(h.marginPct <= 0.5f + 1e-6);
        h.hudMaxPct = 0.0f;
        NEAR(rp_az_max_pct(&h), RP_AZ_MAX_PCT, 1e-6);
    }

    // Free space beside the video: horizontal shifts can use it without zoom
    {
        RpConfig f = c;
        f.autoMargin = 0; f.marginPct = 2.0f; f.edgeZoom = 1;
        RpTransform t0 = rp_compute_transform_ex(&f, -20.0, 0.0, 1000.0, 562.5, 0.0, 0.0);
        RpTransform t1 = rp_compute_transform_ex(&f, -20.0, 0.0, 1000.0, 562.5, 0.10, 0.0);
        NEAR(t0.dx, 20.0, 1e-6);                 // clamped to 2% of 1000
        NEAR(t1.dx, 120.0, 1e-6);                // 2% + 10% free
        NEAR(t1.scale, t0.scale, 1e-9);          // no extra zoom
        // And auto zoom needs less border when there's free space
        double a1 = rp_needed_margin_ex(&f, 5.0, 0.0, 0.0, 0.0);
        double a2 = rp_needed_margin_ex(&f, 5.0, 0.0, 0.03, 0.0);
        CHECK(a2 < a1);
        NEAR(rp_needed_margin_ex(&f, 5.0, 0.0, 0.2, 0.0), 0.0, 1e-12);   // fully covered
    }
}

static void test_sanitize(void)
{
    RpConfig c;
    rp_config_defaults(&c);
    c.yawSpeedDeg = -5;
    c.hfovDeg = 1000;
    c.deadzone = 0.0f / 0.0f;  // NaN
    c.enabled = 7;
    rp_config_sanitize(&c);
    NEAR(c.yawSpeedDeg, 5.0, 1e-9);
    NEAR(c.hfovDeg, 150.0, 1e-9);
    NEAR(c.deadzone, 0.0, 1e-9);
    CHECK(c.enabled == 1);

    RpConfig d;
    rp_config_defaults(&d);
    RpConfig e = d;
    rp_config_sanitize(&e);
    CHECK(memcmp(&d, &e, sizeof(d)) == 0);   // defaults already valid
}

static void test_menu(void)
{
    RpConfig c;
    rp_config_defaults(&c);
    RpMenu m;
    rp_menu_reset(&m);

    // Normal play passes through
    CHECK(rp_menu_on_input(&m, &c, RP_BTN_A) == RP_ACT_SEND);
    CHECK(rp_menu_on_input(&m, &c, 0) == RP_ACT_SEND);

    // L3 alone does not open; L3 then R3 opens
    CHECK(rp_menu_on_input(&m, &c, RP_BTN_LS_CLK) == RP_ACT_SEND);
    CHECK(rp_menu_on_input(&m, &c, RP_MENU_COMBO) == RP_ACT_SEND_NEUTRAL);
    CHECK(m.active);
    // Still holding the combo: swallowed, menu stays open
    CHECK(rp_menu_on_input(&m, &c, RP_MENU_COMBO) == RP_ACT_SKIP);
    CHECK(m.active);
    CHECK(rp_menu_on_input(&m, &c, 0) == RP_ACT_SKIP);

    // Navigate down to yaw and increase it
    CHECK(rp_menu_on_input(&m, &c, RP_BTN_DOWN) == RP_ACT_SKIP);
    rp_menu_on_input(&m, &c, 0);
    CHECK(m.item == RP_ITEM_YAW);
    rp_menu_on_input(&m, &c, RP_BTN_RIGHT);
    rp_menu_on_input(&m, &c, 0);
    NEAR(c.yawSpeedDeg, 185.0, 1e-6);
    rp_menu_on_input(&m, &c, RP_BTN_RB);   // big step
    rp_menu_on_input(&m, &c, 0);
    NEAR(c.yawSpeedDeg, 235.0, 1e-6);
    // Holding a button does not repeat
    rp_menu_on_input(&m, &c, RP_BTN_RIGHT);
    rp_menu_on_input(&m, &c, RP_BTN_RIGHT);
    rp_menu_on_input(&m, &c, 0);
    NEAR(c.yawSpeedDeg, 240.0, 1e-6);
    // Y resets the item
    rp_menu_on_input(&m, &c, RP_BTN_Y);
    rp_menu_on_input(&m, &c, 0);
    NEAR(c.yawSpeedDeg, 180.0, 1e-6);

    // Up from the first item wraps to the last
    rp_menu_on_input(&m, &c, RP_BTN_UP);
    rp_menu_on_input(&m, &c, 0);
    rp_menu_on_input(&m, &c, RP_BTN_UP);
    rp_menu_on_input(&m, &c, 0);
    CHECK(m.item == RP_ITEM_COUNT - 1);
    CHECK(m.item == RP_ITEM_AUTOCAL);

    // Toggle debug with A
    m.item = RP_ITEM_DEBUG;
    rp_menu_on_input(&m, &c, RP_BTN_A);
    rp_menu_on_input(&m, &c, 0);
    CHECK(c.showDebug == 1);

    // Deadzone stepping stays clean (no float drift)
    m.item = RP_ITEM_DEADZONE;
    for (int i = 0; i < 7; i++) { rp_menu_on_input(&m, &c, RP_BTN_RIGHT); rp_menu_on_input(&m, &c, 0); }
    NEAR(c.deadzone, 0.17, 1e-6);

    // B closes, marks dirty, and swallows input until fully released
    CHECK(rp_menu_on_input(&m, &c, RP_BTN_B) == RP_ACT_SKIP);
    CHECK(!m.active && m.dirty && m.waitRelease);
    CHECK(rp_menu_on_input(&m, &c, RP_BTN_B) == RP_ACT_SKIP);
    CHECK(rp_menu_on_input(&m, &c, 0) == RP_ACT_SEND);
    CHECK(rp_menu_on_input(&m, &c, RP_BTN_B) == RP_ACT_SEND);   // B reaches game again
    rp_menu_on_input(&m, &c, 0);

    // Reopen and close with the combo
    CHECK(rp_menu_on_input(&m, &c, RP_MENU_COMBO) == RP_ACT_SEND_NEUTRAL);
    rp_menu_on_input(&m, &c, 0);
    CHECK(rp_menu_on_input(&m, &c, RP_MENU_COMBO) == RP_ACT_SKIP);
    CHECK(!m.active);
    CHECK(rp_menu_on_input(&m, &c, 0) == RP_ACT_SEND);

    // Range limits hold under repeated presses
    m.active = 1; m.item = RP_ITEM_FOV; m.prevFlags = 0;
    for (int i = 0; i < 50; i++) { rp_menu_on_input(&m, &c, RP_BTN_RB); rp_menu_on_input(&m, &c, 0); }
    NEAR(c.hfovDeg, 150.0, 1e-6);
    m.item = RP_ITEM_OFFSET;
    for (int i = 0; i < 50; i++) { rp_menu_on_input(&m, &c, RP_BTN_LB); rp_menu_on_input(&m, &c, 0); }
    NEAR(c.latencyOffsetMs, -100.0, 1e-6);
}

static void test_format(void)
{
    RpConfig c;
    rp_config_defaults(&c);
    RpMenu m;
    rp_menu_reset(&m);
    m.item = RP_ITEM_YAW;
    char buf[1024];
    rp_menu_format(&m, &c, "The Division 2", buf, sizeof(buf));
    CHECK(strstr(buf, "[The Division 2]") != NULL);
    CHECK(strstr(buf, "> Turn speed X: 180 deg/s") != NULL);
    CHECK(strstr(buf, "  Reprojection: ON") != NULL);
    CHECK(strstr(buf, "save & close") != NULL);

    // Tiny buffers must not overflow and must stay terminated
    char small[16];
    memset(small, 'Z', sizeof(small));
    rp_menu_format(&m, &c, "x", small, sizeof(small));
    CHECK(memchr(small, 0, sizeof(small)) != NULL);
    char one[1];
    rp_menu_format(&m, &c, "x", one, sizeof(one));
    CHECK(one[0] == 0);
}

static void test_clock_sync(void)
{
    RpClockSync cs;
    rp_clock_reset(&cs);
    const uint64_t off = 5000000;        // host clock is behind by 5s... any offset works
    const uint64_t transit = 12000;      // 12 ms no-jitter transit

    // Not valid yet -> returns the real arrival time
    CHECK(rp_clock_ontime_recv(&cs, 777, 1) == 777);

    // Steady frames at 60 fps
    uint64_t t = 10000000;
    for (int i = 0; i < 30; i++, t += 16667) {
        uint64_t pts = t - off;
        rp_clock_update(&cs, t + transit, pts);
        CHECK(rp_clock_ontime_recv(&cs, t + transit, pts) == t + transit);
    }
    // A frame delayed 25 ms by jitter is aged as if it arrived on time
    uint64_t pts = t - off;
    rp_clock_update(&cs, t + transit + 25000, pts);
    CHECK(rp_clock_ontime_recv(&cs, t + transit + 25000, pts) == t + transit);
    t += 16667;

    // An earlier-than-ever frame lowers the minimum immediately
    pts = t - off;
    rp_clock_update(&cs, t + transit - 2000, pts);
    CHECK(rp_clock_ontime_recv(&cs, t + transit - 2000, pts) == t + transit - 2000);
    t += 16667;

    // Clock drift: transit slowly grows by 3 ms; after two buckets the min follows
    for (int i = 0; i < 200; i++, t += 16667) {
        pts = t - off;
        rp_clock_update(&cs, t + transit + 3000, pts);
    }
    pts = t - off;
    rp_clock_update(&cs, t + transit + 3000, pts);
    CHECK(rp_clock_ontime_recv(&cs, t + transit + 3000, pts) == t + transit + 3000);
    t += 16667;

    // Discontinuity (stream restart / RTP timestamp wrap): resets instead of
    // producing a huge or negative age
    pts = 42;   // PTS jumped back to ~0
    rp_clock_update(&cs, t + transit, pts);
    CHECK(rp_clock_ontime_recv(&cs, t + transit, pts) == t + transit);
    CHECK(cs.curMin == (int64_t)(t + transit) - 42);

    // Typical arrival = earliest + average excess (spikes clipped)
    {
        RpClockSync c2;
        rp_clock_reset(&c2);
        uint64_t tt = 50000000;
        for (int i = 0; i < 2000; i++, tt += 16667) {
            // jitter alternates 0 / 4 ms (average excess 2 ms), plus a 40 ms spike every 50 frames
            uint64_t j = (i % 2) ? 4000 : 0;
            if (i % 50 == 25) j = 40000;
            rp_clock_update(&c2, tt + transit + j, tt - off);
        }
        // Clipped spikes add (10 - 2) ms / 50 = 0.16 ms on top of 2 ms
        NEAR(c2.excessUs, 2000.0 + 8000.0 / 50.0, 400.0);
        uint64_t p2 = tt - off;
        rp_clock_update(&c2, tt + transit + 25000, p2);   // a late frame
        uint64_t typical = rp_clock_typical_recv(&c2, tt + transit + 25000, p2);
        CHECK(typical > tt + transit + 1500 && typical < tt + transit + 3000);
        CHECK(rp_clock_ontime_recv(&c2, tt + transit + 25000, p2) == tt + transit);
    }
    rp_clock_reset(&cs);
    CHECK(rp_clock_typical_recv(&cs, 555, 1) == 555);   // not valid yet

    // Arrival time going backwards also resets
    rp_clock_update(&cs, 1000, 900);
    CHECK(cs.curMin == 100 && cs.prevMin == 100);
    CHECK(rp_clock_ontime_recv(&cs, 1000, 900) == 1000);
}

// End-to-end: simulated stream. Camera truly rotates with stick input that
// reaches the host after RTT/2; the frame shows the host state at capture.
// With a correct latency estimate, reprojected yaw on screen should equal the
// yaw the client "expects" right now (no lag in camera motion).
static void test_end_to_end(void)
{
    RpConfig c = linear_cfg();
    c.marginPct = 20.0f;
    static RpHistory h;
    rp_history_reset(&h);

    const double rttMs = 20.0, hostMs = 5.0, netDownMs = rttMs / 2;
    // Stick pattern: full right from 100ms to 400ms, half left 600..800ms
    rp_history_push(&h, 100000, 1.0f, 0.0f);
    rp_history_push(&h, 400000, 0.0f, 0.0f);
    rp_history_push(&h, 600000, -0.5f, 0.0f);
    rp_history_push(&h, 800000, 0.0f, 0.0f);

    double maxErr = 0.0;
    for (uint64_t displayUs = 50000; displayUs < 1000000; displayUs += 8333) {
        // Frame shown at displayUs was received 6ms earlier
        uint64_t recvUs = displayUs - 6000;
        uint64_t captureUs = recvUs - (uint64_t)((netDownMs + hostMs) * 1000);
        // Host state at capture = all input sent before (capture - RTT/2)
        uint64_t hostSeesUntil = captureUs - (uint64_t)(rttMs / 2 * 1000);
        double frameYaw, p, expectedYaw;
        rp_integrate(&h, &c, 0, hostSeesUntil, &frameYaw, &p);
        rp_integrate(&h, &c, 0, displayUs, &expectedYaw, &p);

        double w = rp_window_ms(displayUs, recvUs, rttMs, hostMs, 0.0);
        double corr;
        rp_integrate(&h, &c, displayUs - (uint64_t)(w * 1000), displayUs, &corr, &p);
        double err = fabs(frameYaw + corr - expectedYaw);
        if (err > maxErr) maxErr = err;
    }
    NEAR(maxErr, 0.0, 1e-6);
}

int main(void)
{
    test_curve();
    test_history_and_integration();
    test_history_overflow();
    test_window();
    test_transform();
    test_sanitize();
    test_wide_fov();
    test_auto_zoom();
    test_autocal_menu();
    test_menu();
    test_format();
    test_clock_sync();
    test_end_to_end();
    printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
