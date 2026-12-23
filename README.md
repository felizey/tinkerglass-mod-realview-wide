# realview_wide — a wider Real View

Stock Real View shows the centre 1420 × 799 of a 1920 × 814 sensor window: about 39° × 22°.
The front cameras are 5 MP parts (2592 × 1944); the firmware just programs a small window.
The setting **Real View (wide is always PiP)**:

| mode | what you see | field of view | size on the display |
|---|---|---|---|
| `stock` | DJI's view | ~39° × 22° | full |
| `wide` | the sensor's full-width readout, minus the strip at the left edge the ISP crops away | ~54° × 43° | full height (1392 × 1080 of DJI's 1920 × 1080) |

The angles are measured against the raw sensor frames (±2°). The picture is centred and has
no flickering edge. The vertical field stops at 43° because the camera pipeline accepts only 814
lines per frame: 1628 of the sensor's 1944 rows with 2× binning.

The setting **Full view if DJI's PiP is on** works with either mode:

| option | the view | small, in the top left corner |
|---|---|---|
| `cameras` | the front cameras (DJI's layout) | the drone's picture with its OSD |
| `drone` | the drone's picture with its OSD | the front cameras |

It applies the next time Real View opens as PiP. It does not turn PiP on: with `stock` you choose
PiP or 3D in DJI's own menu, with `wide` it is always PiP.

DJI's Real View is either *PiP* or *3D* (one camera per eye, without the drone's picture). The
wide picture has another scale than DJI's 3D calibration expects, so depth and size would be
wrong: while `wide` is on, Real View always opens as PiP. Your own choice stays saved and counts
again with `stock`.

An earlier `full` mode (the whole readout, ~65° × 43°, shown smaller) is gone for now: the
camera did not survive it in PiP. A saved `full` reads as `stock`.

Alpha. The mod loads code into two DJI processes with `ptrace`, which the goggles' policy
allows only because tinkerglass sessions run SELinux permissive.

To stop the double tap from opening Real View, use core.display's setting (Settings > Display >
*Double tap opens Real View*); it works with both modes.

## How it works

```
setting changes / UI starts      rvw.c (in dji_glasses) starts bin/realview_wide;
                                 view_type.c keeps Real View on PiP while wide is on
bin/realview_wide (main.c)
  ├─ dji_camera3: restart it, inject realview_wide.so ~600 ms after it starts,
  │    camfov_arm(camera.conf)       camera.c: sensor mode + tables, before the sensor probe
  ├─ dji_media_server: inject realview_wide.so,
  │    rvw_display_arm(display.conf) display.c: crop, place or swap the Real View picture
  └─ stays: re-applies when DJI restarts either process, stock again when the
     setting says so, on SIGTERM, or when the UI runs without the mod
```

- **The sensor (camera.c).** The camera service fixes the MIPI receiver geometry inside
  `sensor_hi556_probe`, about a second after it starts, so the camera is restarted and the
  library injected within that second. It rewrites the sensor mode's register list to the
  2×2-binned full-width readout (1296 × 814 of a 2592 × 1628 window) and the frame length to
  match; the 1296 real columns arrive padded into the stock 1920 × 814 frame. The row offsets
  above the window (`0x0024`, `0x002a`) must be the binned mode's (start − 14 and − 5), not the
  full-resolution ones: otherwise single frames start one row late, which swaps the Bayer pattern
  and tints the picture purple. Every patch checks the bytes it replaces first; the program
  refuses any build other than 10.00.67.17.
- **Both cameras stay on (camera.c).** For PiP DJI switches to the left camera alone, and that
  pipeline feeds the ISP straight from the sensor. The short lines have to be padded in memory
  first, so nothing would come out: the patched camera keeps both on, as it does for 3D.
- **When the camera restarts (rvw.c, main.c).** DJI's media server crashes when the camera goes
  away under an open Real View or while it is connecting to a new camera. So a setting changed
  with Real View open waits until it closes, and a camera younger than 8 s is left alone first.
- **Why a display crop (display.c).** The ISP expects 1920 pixels per line and fills the rest of
  each 1296-pixel line from its own line memory, which changes from frame to frame: a flickering
  band on the right. The display layer can crop a plane in hardware
  (`duss_hal_display_plane_crop_set`) and shows the crop pixel for pixel. Cropping to the real
  image hides the padding. The plane cannot scale (the kernel refuses).
- **Centring (display.c).** The sink places each frame by its full size
  (`duss_hal_display_plane_blending_set`), so a crop would sit at the frame's left edge. The
  sink's blending call is hooked too and its x/y moved by half of what the crop takes away.
- **Leaving everything else alone.** The drone's picture and other mods use the same display
  plane, and the drone's picture the same sink class. The hooks therefore act on one object only:
  a sink that took the video plane and has no render smoother, which is Real View's. They start
  when it takes the plane, and crop and position are put back before it gives the plane up.
- **The swap (display.c).** The camera picture is scaled down by DJI's own scaler (GDC), whose
  output size is set when the view opens, and its plane goes above the one with the drone's
  picture. DJI's projector draws that picture small into an RGB frame; the swap copies it whole
  with the 2D engine instead, as the NV12 video it is. DJI's RGB is video range (16–235) shown as
  full range: black turns grey and white dull, which shows at full size. The display converts an
  NV12 plane correctly.
- **Why at UI start, not when Real View opens.** The camera service runs from boot, not only
  while Real View is open, and probes the sensor once when it starts; a restart when Real View
  opens would leave that view black until it is reopened. The display hooks
  have to see the sink take its plane. With both settings at DJI's nothing starts; otherwise the
  program then only waits (below).
- **Waiting, not polling (main.c, display.c).** While nothing happens the mod does no periodic
  work. The program has one thread per init state property (`init.svc.dji_camera3`,
  `init.svc.dji_media_server`, `init.svc.dji_glasses`, from `contract.json`) asleep until init
  changes it, and looks at the processes only then; a camera restart is seen as init starts it,
  ahead of its sensor probe. Timed wakes remain only while something is pending: a crop file not
  yet written (every second), a media server not yet armed (every second), a UI without the mod
  (until its 15 s grace ends). The display half in `dji_media_server` waits on `display.conf`
  with inotify (once a second only until DJI's libraries are hooked, or where inotify is refused).
  The modded UI is tgd's child, not an init service: its own restarts are not seen through the
  property, but tgd stops the program at every session end, and a new UI starts a new instance.
- **Frame sizes (display.c).** PiP has 1920 × 1080 frames, 3D 1280 × 720 per eye, the swapped
  view 640 × 360. The crop is given for 1280 × 720 and scaled to whatever frame the plane gets.

Nothing is written outside the mod's run folder. A camera restart (the setting back to `stock`)
or a power cycle undoes everything; nothing here touches a partition.

## What can go wrong

- Changing the mode restarts the camera: Real View opened within the next ten seconds or so
  stays black until the camera is back.
- Stopping or starting the session (`tg stop`, `tg start`) while Real View is open restarts the
  camera under it. DJI's media server may crash then; init starts it again within seconds.
- If the camera dies after the injection or the window is missed four times, the program puts
  the stock camera back; three failures within two minutes end it. A camera that ends within a
  minute of getting the mode, twice in two minutes, also ends it (stock). Its log is
  `run/realview_wide/realview_wide.log` (the camera and display halves log there too).
- If DJI restarts the camera (its power scripts do), the crop is switched off at once and the
  mode re-applied to the new process.
- If `display.conf` cannot be written, the crop is retried every second; five failures in a row
  put the stock camera back.
- If a mode change is still on its way while a newer one starts, the older request is ignored.
- On `tg stop` (SIGTERM) the program switches the crop off and asks init to restart the camera
  first; an injection in progress is cut short, so this fits in the 3 s tgd allows.

## Files

| file | what |
|---|---|
| `rvw.c` | preload in `dji_glasses`: starts the program at UI start and on a setting change |
| `camera.c` | injected into `dji_camera3`: sensor tables, register list, port records, stream configs (plus diagnostic options for research) |
| `display.c` | injected into `dji_media_server`: the Real View picture's crop, position and the swap |
| `view_type.c` | in `dji_glasses`: Real View opens as PiP while `wide` is on; tells `rvw.c` when it is closed |
| `main.c` | the program: modes, restarts, injection, watching |
| `inject.c` | minimal aarch64 ptrace injector: remote `dlopen` + one call |
| `contract.json` | the program's run-dir file names, the processes it watches, the tested build |

## Display regression test

On Linux, set `TINKERGLASS_DIR` to a Tinkerglass checkout, then run:

```sh
cc -Wall -Wextra -Werror -I"$TINKERGLASS_DIR/device/sdk" -I gen \
  test/display_gate.c -ldl -pthread -o /tmp/realview-display-gate
/tmp/realview-display-gate
```
