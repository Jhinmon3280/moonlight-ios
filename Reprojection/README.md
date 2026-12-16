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
  wobble slightly (it's a flat 2D shift). By default the picture is zoomed 12% so
  shifts never show black edges. Set "Edges: Black" in the menu if you'd rather keep the full picture.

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

- `Reprojection/tests/test_reprojection.c`: unit tests (120 checks), including
  an exact end-to-end check that the reprojected camera matches the zero-latency camera.
- `Reprojection/tests/sim_latency.c`: a stream simulator. It models a player's
  stick (flicks, turns, tracking), a 60/120 fps game with its own input lag, Wi-Fi
  jitter and spikes, encode/decode time and a 120 Hz screen. It then measures the
  camera angle you see against the angle you'd see playing on the PC. Both run on
  every push, and CI fails if lag hiding gets worse.

Simulated camera-lag error removed with the shipped settings (default 6% max shift):

| Scenario | Removed |
|---|---|
| Home Wi-Fi, 60 fps stream, 120 Hz screen | ~85% |
| Home Wi-Fi, 120 fps stream | ~80% |
| Busy Wi-Fi (jitter + spikes) | ~79% |
| Over the internet (20 ms each way) | ~64%, or ~90% with max shift 12% |
| Turn speed calibrated 10% off | ~83% |
| Turn speed calibrated 30% off | ~76% |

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
| Game FOV | 90° | The game's horizontal field of view |
| Deadzone | 0.10 | Game's stick deadzone |
| Response curve | 1.5 | 1 = linear, 2 = quadratic, etc. |
| Invert Y | OFF | Match the game's setting |
| Latency offset | +0 ms | Fine-tunes the window (adds the game's own input lag) |
| Max shift | 6% | Largest correction allowed, per side (raise it for streaming over the internet) |
| Edges | Zoom | Zoom to hide edges, or show black edges |
| Debug stats | OFF | Shows RTT, encode time, window and correction live |

## Calibrating a game (about 5 minutes)

Do this once per game. Each stream starts with a 4-second reminder of the
L3+R3 shortcut. Turn on **Debug stats** first.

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
- `Limelight/Stream/ReprojectionBridge.h` — new, glue API
- `Limelight/Stream/VideoDecoderRenderer.m` — per-refresh shift, overlay, profile storage
- `Limelight/Input/ControllerSupport.m` — feeds stick input, menu input gating
- `Limelight/Input/StreamView.m` — undoes the zoom for touch/mouse positions
- `Limelight/Limelight-Info.plist` — app name "Moonlight RP"
- `.github/workflows/build-ipa.yml` — tests + unsigned IPA build (replaces upstream CI)
- `Reprojection/tests/test_reprojection.c` — unit tests
- `Reprojection/tests/sim_latency.c` — latency simulator / regression test

No new files were added to the Xcode project. The new headers are header-only and
included by relative path.

## Ideas for later

- **Auto-calibration:** spin the camera and measure screen motion with optical flow
  to work out turn speed and FOV automatically.
- **Host frame stamping (Apollo fork):** tag each frame with the last input
  the game had seen, replacing the RTT estimate with an exact value.
- **HUD masks:** keep the HUD still while the world shifts.
- **Android/RP6 port:** reuse `Reprojection.h` in moonlight-android with a
  `TextureView`/`SurfaceView` transform.

## License

GPLv3, same as Moonlight.
