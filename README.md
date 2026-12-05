# realview_wide — a wider Real View

Stock Real View shows the centre 1420 × 799 of a 1920 × 814 sensor window: about 39° × 22°.
The front cameras are 5 MP parts (2592 × 1944); the firmware just programs a small window.
This mod has one setting, **Real View**:

| mode | what you see | field of view | size on the display |
|---|---|---|---|
| `off` | nothing: the double tap no longer opens Real View (it still closes it) | — | — |
| `stock` | DJI's view | ~39° × 22° | full |
| `wide` | the sensor's full-width readout, minus the strip at the left edge the ISP crops away | ~54° × 43° | full (928 × 720 of the 1280 × 720 frame) |
| `full` | the whole full-width readout | ~65° × 43° | smaller (852 × 542) |

The angles are measured against the raw sensor frames (±2°). The picture is centred in both
wide modes and has no flickering edge. The vertical field stops at 43° because the camera
pipeline accepts only 814 lines per frame: 1628 of the sensor's 1944 rows with 2× binning.

Experimental. **`wide` and `full` need a session with SELinux permissive** (`tg start --permissive`, or the
app's *Leave SELinux permissive*): the mod loads code into two DJI processes with `ptrace`, and
the goggles' policy gives our domain no `ptrace`. Under enforcing the setting is logged and
Real View stays stock. `off` and `stock` work under enforcing.

## How it works

```
setting changes / UI starts      rvw.c (in dji_glasses) starts bin/realview_wide
bin/realview_wide (main.c)
  ├─ dji_camera3: restart it, inject realview_wide.so ~600 ms after it starts,
  │    camfov_arm(camera.conf)       camera.c: sensor mode + tables, before the sensor probe
  ├─ dji_media_server: inject realview_wide.so once,
  │    rvw_display_arm(display.conf) display.c: crop the Real View plane in hardware
  └─ stays: re-applies when DJI restarts either process, stock again when the
     setting says so, on SIGTERM, or when the UI runs without the mod
```

- **The sensor (camera.c).** The camera service fixes the MIPI receiver geometry inside
  `sensor_hi556_probe`, about a second after it starts, so the camera is restarted and the
  library injected within that second. It rewrites the sensor mode's register list to the
  2×2-binned full-width readout (1296 × 814 of a 2592 × 1628 window) and the frame length to
  match; the 1296 real columns arrive padded into the stock 1920 × 814 frame. Every patch checks
  the bytes it replaces first; the program refuses any build other than 10.00.67.17.
- **Why a display crop (display.c).** The ISP expects 1920 pixels per line and fills the rest of
  each 1296-pixel line from its own line memory, which changes from frame to frame: a flickering
  band on the right. The display layer can crop a plane in hardware
  (`duss_hal_display_plane_crop_set`) and shows the crop pixel for pixel. Cropping to the real
  image hides the padding. The plane cannot scale (the kernel refuses), which is why `full` is
  smaller.
- **Centring (display.c).** The sink places each frame by its full size
  (`duss_hal_display_plane_blending_set`), so a crop would sit at the frame's left edge. The
  sink's blending call is hooked too and its x/y moved by half of what the crop takes away.
- **`full`** additionally makes the liveview output 1280 × 542 (the frame's own aspect, with the
  matching stream configs and port records): the ISP then keeps the whole frame instead of its
  crop starting at x ≈ 236, and the real image is the left 852 × 542.
- **`off` (rvw.c).** The double tap reaches `UserInputManager::handleUserInput`
  (`libapp_util.so`), which calls `VstManager::triggerNormalVstToggleRequest` or
  `VirtualLvManager::triggerVirtualToggleRequestByIMU` through the library's GOT. The preload
  points both slots at a filter that drops the call while the mode is `off` and Real View is
  closed. This runs inside `dji_glasses` only: no ptrace, no camera restart.

Nothing is written outside the mod's run folder. A camera restart (the setting back to `stock`)
or a power cycle undoes everything; nothing here touches a partition.

## What can go wrong

- Changing the mode restarts the camera: Real View goes black; leave and re-enter it.
- If the camera dies after the injection or the window is missed four times, the program puts
  the stock camera back; three failures within two minutes end it. A camera that ends within a
  minute of getting the mode, twice in two minutes, also ends it (stock). Its log is
  `run/realview_wide/realview_wide.log` (the camera and display halves log there too).
- If DJI restarts the camera (its power scripts do), the crop is switched off at once and the
  mode re-applied to the new process.

## Files

| file | what |
|---|---|
| `rvw.c` | preload in `dji_glasses`: starts the program at UI start and on a setting change; the double-tap filter |
| `camera.c` | injected into `dji_camera3`: sensor tables, register list, port records, stream configs (plus diagnostic options for research) |
| `display.c` | injected into `dji_media_server`: the Real View plane crop and its position |
| `main.c` | the program: modes, restarts, injection, watching |
| `inject.c` | minimal aarch64 ptrace injector: remote `dlopen` + one call |
