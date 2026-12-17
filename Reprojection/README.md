# Moonlight RP — latency-hiding reprojection

A fork of Moonlight for iPhone/iPad that makes camera movement in streamed games
feel instant. It borrows the trick VR headsets use (reprojection): while the next
frame is still on its way from your PC, the phone shifts the current frame by how
far your right stick should have turned the camera since.

Works with your existing Apollo (or Sunshine) host. **No changes on the PC.**

## What it does and doesn't do

- ✅ Hides streaming lag for **camera turning** (right stick), which is where lag feels worst.
- ❌ Does not hide lag for shooting, jumping, menus or character movement.
- ⚠️ The HUD moves along with the world during fast turns, and close objects can
  wobble slightly (it's a flat 2D shift). By default the picture is zoomed in
  slightly (**auto zoom**, see below) so shifts never show black edges. Set "Edges: Black" in the menu if you'd rather
  keep the full picture, or use wide-FOV mode (below) to get the border without losing any view.

## Auto zoom (on by default)

How much border the shift needs depends on the game, your turn speed and your
Wi-Fi. Auto zoom learns it per game while you play. It tracks how big the
corrections actually get and keeps the zoom just big enough for 95% of them,
plus 10%:

- It **zooms in within seconds** when play or Wi-Fi gets rougher, and **zooms back
  out slowly** (over about a minute) when things calm down.
- The zoom **only changes while the camera is still**, as a slow glide, so the
  picture never "breathes" in the middle of a turn.
- The learned zoom is saved per game, so the next session starts from it.
- Range: 2–15% border (zoom 1.04x–1.30x).

**Manual option:** in the menu, select **Max shift** and press **A** to switch
between AUTO and manual. Pressing left/right also switches to manual, starting
from the current value. Y resets it to auto.

## Wide-FOV mode (bigger corrections, no lost view)

Zoom mode crops 6% off each side to make room for shifting. Wide-FOV mode
replaces that crop with real picture:

1. Raise the game's own FOV by about 10 degrees, for example from 90 to 100.
2. In the menu, set **Game FOV** to the new value (100). Then turn on **Wide FOV**,
   which starts at 10 degrees less than Game FOV (90).
3. The phone crops back to 90, so the screen looks the same as before. The extra
   5 degrees on each side is real picture that the shift can move into, about a 9.6%
   border instead of 6%. That's especially useful over the internet.

For full sharpness, stream at a resolution about 20% higher. The crop otherwise
enlarges the picture slightly, like zoom mode does. Apollo needs no changes for
this.

## How it works

For every screen refresh:

1. **Latency window.** Estimate how old the frame on screen is compared to your
   latest input:
   `window = network RTT + host encode time (reported by Apollo) + frame age + your offset`.
   Frame age is measured from when the frame *would* have arrived without Wi-Fi
   jitter. The phone syncs to the PC's capture timestamps, so a frame delayed by
   jitter still gets the right amount of correction.
2. **Predict.** Integrate your right stick over that window, using the game's
   turn speed, deadzone and response curve, to get the yaw/pitch the frame is missing.
3. **Shift.** Convert those angles to pixels with the game's field of view and move the
   video layer on the GPU (Core Animation, no extra decoding work). On a 120 Hz
   ProMotion screen the shift updates at 120 Hz even on a 60 fps stream, which
   fills in motion between video frames.

The math is in a portable header, `Limelight/Stream/Reprojection.h`, with no Apple
code in it, so the same file can be dropped into the Android client (Retroid Pocket 6)
or the PC client later.

## Testing

- `Reprojection/tests/test_reprojection.c`: unit tests (140 checks), including
  an exact end-to-end check that the reprojected camera matches the zero-latency camera.
- `Reprojection/tests/sim_latency.c`: a stream simulator. It models a player's
  stick (flicks, turns, tracking), a 60/120 fps game with its own input lag, Wi-Fi
  jitter and spikes, encode/decode time and a 120 Hz screen. It then measures the
  camera angle you see against the angle you'd see playing on the PC. It also
  runs a full auto-calibration from the simulated video and checks that the
  result performs as well as perfect settings.
- `Reprojection/tests/test_calib.c`: auto-calibration tests (160 checks).
  - **Motion measurement** on test images with HUD bars and boxes, diagonal
    textures and 8/10-bit frames: accurate to about 0.1 px.
  - **FOV detection** on rendered 3D camera views from 60° to 125°, with a HUD,
    crosshair and a large static character on screen: within about 3°.
  - **HUD detection** finds the minimap, ammo and objective text, ignores the
    crosshair and character, and never allows a zoom that would cut them off.
  - **The fit** recovers hidden turn speeds, curve, deadzone, inverted Y and
    latency, and rejects noise and too little motion.
  - **End-to-end on rendered 3D games** (80° and 105° FOV, HUD and character):
    pixels in, settings out. On-screen turn speed comes out at 97–99% of the
    truth, FOV within 3°, latency within 1 ms, and all 3 HUD elements are found.

All of these run on every push, and CI fails if anything regresses.

- `Reprojection/tests/sim_session.c`: a full **5-minute play session**, plus a
  **10-minute** version that adds calm play on busy Wi-Fi, a stretch of bad
  Wi-Fi, and a final intense fight. It starts
  untuned, auto-calibrates at 5–17 s, plays calm on good Wi-Fi, then mixed play
  as Wi-Fi gets busy, then intense fighting. The PC and phone clocks drift apart
  the whole time. It checks that auto zoom never changes during a turn, beats a
  fixed zoom of the same average size, and that lag hiding doesn't degrade
  over time.

"Camera lag hidden" is measured against an instant response from the game
(no streaming lag and no game lag).

**10-minute session, all defaults (auto-calibrate + auto zoom):**

| Phase | Lag hidden | Auto zoom chose |
|---|---|---|
| Calm, good Wi-Fi | ~94–95% | 1.08–1.10x |
| Mixed play, busy Wi-Fi | ~77% at first, then ~93–94% | up to 1.29x |
| Intense fighting, good Wi-Fi | ~95–96% | 1.22–1.29x |
| Calm, busy Wi-Fi | ~92–96% | 1.19–1.22x |
| Mixed play, BAD Wi-Fi (10 ms + 5 ms jitter, 10% spikes) | ~80–85% | 1.28–1.30x |
| Intense fighting again, good Wi-Fi (minutes 8–10) | ~94–96% | 1.25–1.30x |
| **Whole session** | **~89%** (fixed 6% zoom: ~66%) | avg 1.24x |

Nothing degrades over time. The last intense stretch hides as much lag as the
one at 5 minutes, the zoom never changed during a turn, and the latency
estimate stayed within about 1 ms of the truth the whole time.

**5-minute session, all defaults:**

| Phase | Lag hidden | Auto zoom chose |
|---|---|---|
| Calm, good Wi-Fi | ~95% | 1.08–1.10x |
| Mixed play, Wi-Fi turns busy (first 30 s) | ~77% | 1.19x |
| Mixed play, busy Wi-Fi (after adapting) | ~92% | 1.29x |
| Intense fighting, good Wi-Fi | ~96% | 1.24–1.30x |
| **Whole session** | **~90%** (fixed 6% zoom: ~70%) | avg 1.21x |

**Fixed 6% border (manual), 2-minute tests:**

| Scenario | Lag hidden |
|---|---|
| Home Wi-Fi, 60 fps stream, 120 Hz screen | ~86% |
| Home Wi-Fi, 120 fps stream | ~91% |
| Busy Wi-Fi (jitter + spikes) | ~72% |
| Over the internet (20 ms each way) | ~57%, or ~82% with a 12% border |
| Turn speed calibrated 30% off | ~81% |
| Auto-calibrated from 12 s of looking around | same as perfect settings |

Most of what's left comes from very fast flicks that exceed the max-shift limit,
and from the game itself only updating at its frame rate.

## Getting the app on your iPhone (no Mac needed)

1. Fork `moonlight-stream/moonlight-ios` on GitHub, then push this code to your fork
   (or let Claude push it for you).
2. Open the **Actions** tab. The **Build sideloadable IPA** workflow runs on every
   push, using GitHub's free macOS machines. When it's green, download the
   `MoonlightRP-ipa` artifact and unzip it to get `MoonlightRP.ipa`.
3. Install it with **SideStore**, **AltStore** or **Sideloadly** (on your Windows PC)
   using your Apple ID. It shows up as **Moonlight RP** next to the official app.
4. With a free Apple ID, sideloaded apps expire after 7 days. Refresh them in
   SideStore/AltStore before that, or use a paid developer account.

## Controls (in a stream, with a controller)

Press **L3 + R3** (both sticks in) to open the settings overlay. While it's
open, nothing reaches the game.

| Button | Action |
|---|---|
| D-pad up/down | Choose setting |
| D-pad left/right, A | Adjust / toggle |
| LB / RB | Adjust in big steps |
| Y | Reset this setting |
| B or L3+R3 | Save and close |

Settings are saved **per game**, using the app name Apollo reports.

| Setting | Default | What it is |
|---|---|---|
| Reprojection | ON | Master switch |
| Turn speed X / Y | 180 / 120 deg/s | How fast the game camera turns at full stick |
| Game FOV | 90° | The game's horizontal field of view (auto-calibrate detects it) |
| Deadzone | 0.10 | Game's stick deadzone |
| Response curve | 1.5 | 1 = linear, 2 = quadratic, etc. |
| Invert Y | OFF | Match the game's setting |
| Latency offset | +0 ms | Fine-tunes the window (adds the game's own input lag) |
| Max shift | AUTO | Largest correction per side. AUTO learns it per game (auto zoom); A switches to manual |
| Edges | Zoom | Zoom to hide edges, or show black edges |
| Wide FOV | OFF | Uses extra picture from a wider in-game FOV as the border (see below) |
| Debug stats | OFF | Shows RTT, encode time, window and correction live |
| Auto-calibrate | — | Press A, then look around for 12 s. Sets everything above it for you |

## Calibrating a game

### Automatic (recommended, about 15 seconds, sets everything)

1. Stand somewhere with lots of detail (not a blank wall or the sky).
2. Open the menu (L3+R3), select **Auto-calibrate** and press **A**.
3. For 12 seconds, **only turn the camera** with the right stick. Go left and right
   and up and down, slow and fast, with some stops. Don't walk or strafe.
4. A summary appears on screen and everything is saved for this game. Repeat if
   it says the fit was too weak.

From those 12 seconds it works out **everything**, with nothing to type in:

| | How |
|---|---|
| **Game FOV** | When the camera turns, the screen edges move faster than the center. How much faster reveals the FOV. |
| **Turn speeds, curve, deadzone, inverted Y** | Fitted so your stick input explains the measured picture motion. |
| **Latency** | The delay between your stick and the picture moving. |
| **Your HUD** | Detail that stays put while the world moves is HUD. Large static areas (your own character or weapon) and the crosshair are ignored. |
| **Zoom limit** | Auto zoom is capped so no HUD element gets cut off. If the HUD touches the screen edge, zoom is turned off. |
| **Your device** | Black bars beside the video (a stream narrower than your iPhone screen) are used for shifting, with no zoom needed. |
| **Best mode** | If your HUD doesn't leave enough room, it tells you the game FOV to set, e.g. *"set the game's FOV to 101 and calibrate again"*. When you do, **wide FOV switches on by itself**, cropping back to your usual view so nothing is cut off. Set the game back and it switches off again. |
| **Sharpness tip** | If the crop would soften the picture, it suggests a stream resolution. |

What it can't do is change settings inside the game. When something needs
changing there (the FOV), it tells you the exact number.

How it works: during those 12 seconds the phone runs a second hardware decoder
on the stream and measures, from the pixels, how the picture moves. Anything
that doesn't move with the camera (HUD, crosshair, your character) is detected
and left out, so it doesn't distort the measurement.

### Manual (about 5 minutes)

Each stream starts with a 4-second reminder of the L3+R3 shortcut. Turn on
**Debug stats** first.

1. **In the game:** turn off camera acceleration and motion blur if the game has
   those options. Stream at **120 fps** if you can, since reprojection updates once per stream frame.
2. **FOV:** set it to the game's FOV setting. If the game's slider is vertical FOV,
   horizontal FOV on a 16:9 screen is roughly: 60→91, 70→102, 80→112.
3. **Flick test for turn speed X:** stand still facing something with clear vertical
   edges. Flick the right stick fully right for about half a second, then let go.
   - The image **bounces back** a little after you let go → turn speed is **too high**.
   - The image **keeps drifting** after you let go → turn speed is **too low**.
   - The image **stops dead** when you let go → correct.
4. Repeat with up/down for **turn speed Y**.
5. **Curve and deadzone:** do the flick test at half tilt. If half-tilt bounces but full
   tilt is fine, raise the curve. If small movements do nothing, lower the deadzone.
6. **Latency offset:** if fast flicks still show a small bounce or drift after the
   speeds are right, adjust the offset in 2 ms steps. Games with high input lag of
   their own usually want +10 to +30 ms.

## Files changed vs upstream Moonlight

- `Limelight/Stream/Reprojection.h` — new, portable core (math + settings menu)
- `Limelight/Stream/ReprojectionCalib.h` — new, portable auto-calibration (motion measurement + fit)
- `Limelight/Stream/ReprojectionBridge.h` — new, glue API
- `Limelight/Stream/VideoDecoderRenderer.m` — per-refresh shift, overlay, profile storage
- `Limelight/Input/ControllerSupport.m` — feeds stick input, menu input gating
- `Limelight/Input/StreamView.m` — undoes the zoom for touch/mouse positions
- `Limelight/Limelight-Info.plist` — app name "Moonlight RP"
- `.github/workflows/build-ipa.yml` — tests + unsigned IPA build (replaces upstream CI)
- `Reprojection/tests/test_reprojection.c` — unit tests
- `Reprojection/tests/test_calib.c` — auto-calibration tests
- `Reprojection/tests/sim_latency.c` — latency simulator / regression test

No new files were added to the Xcode project. The new headers are header-only and
included by relative path.

## Ideas for later

- **Host frame stamping (Apollo fork):** have the PC tag each frame with the exact
  last input the game had seen. Auto-calibration already measures the average
  latency from the video. Stamping would also remove frame-to-frame variation, but
  it needs a custom Apollo on the PC and a protocol change on both ends.
- **Continuous calibration:** keep measuring motion in the background during normal
  play and nudge the settings over time.
- **HUD masks:** keep the HUD still while the world shifts.
- **Android/RP6 port:** reuse `Reprojection.h` in moonlight-android with a
  `TextureView`/`SurfaceView` transform.

## License

GPLv3, same as Moonlight.
