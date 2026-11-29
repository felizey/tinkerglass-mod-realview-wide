# camfov — wide front view

Real View shows the centre **1446 × 814** of a **1920 × 814** frame from each front camera: about
39° horizontally, and the 1920 sensor window is itself the narrow part. The sensors are 5 MP parts
(2592 × 1944): the firmware simply programs a small window and the receiver is told to expect it.

This mod takes the camera service over and starts it with the sensor in its **full-width
16:9 window (2592 × 1444, about 64° horizontally at the stock pixel rate, ~30 fps)**.

Experimental. The stock camera comes back when the mod stops; nothing is written to disk.

## How it works

`dji_camera3` fixes the MIPI receiver geometry **once**, inside `sensor_hi556_probe`, about a
second after it starts. No stream start calls that function again, so a patch applied to a running
service is always too late — which is why this cannot be a plain preload mod either: it has to own
the process from `exec`.

```
More → Wide front view
  └─ camfov (bin/camfov, the supervisor)
       ├─ setprop ctl.stop dji_camera3          (what DJI's own power scripts do)
       ├─ wait until the stock process is gone  (it holds the sensor)
       └─ exec /system/bin/dji_camera3 -d cs -m coroutine -g -p …
            LD_PRELOAD=camfov.so:libdcam_hook.so
              └─ constructor (before main, before the probe)
                   ├─ dlopen(libsensor_hi556.so) → patch it, gated on the exact bytes
                   └─ fopen/open of /system/etc/stream_group/*_hi556.conf → rewritten
```

`camfov.so` fixes two of the three layers that have to agree:

| layer | who owns it | how camfov fixes it |
|---|---|---|
| sensor mode (register table) | `libsensor_hi556.so` `.data.rel.ro` | patched right after the service dlopens the library: window, output size, crop, and the y offsets that move with the window |
| frame timing (llp/fll) | `_hi556_update_frame_timing`, inlined into `_hi556_set_mode` | the two `ldrh` that read the caller's mode struct become `mov` immediates (llp 2816, fll 2068: 29.9 fps at the stock pixel clock, and a frame longer than the readout — at 59.94 fps the driver writes 1134 frame lines for a 1444-line frame, which the receiver rejects) |
| MIPI receiver geometry | `hi556_plat_config_mipi_rx`, from the runtime mode struct | the two `ldrh` that read width/height become `mov` immediates, and the frame-rate read becomes 29 970 |
| VI/ISP stream format | `res = 1920, 814` in `/system/etc/stream_group/*_hi556.conf` | those lines served from a memfd with the wide geometry (`serve_configs`) |

Every patch checks the bytes it replaces first, and the program refuses to start on a firmware other
than the one it was written for. Anything unexpected leaves the camera stock (narrow, working).

The display path is untouched: the ISP still produces the 1280 × 720 live view, it is just cropped
from a wider frame.

## Using it

- Start it from **More → Wide front view**, or `./tg dev open camfov`. It runs until it is stopped
  (a second start replaces the first), the stock UI goes away, or the goggles restart.
- `geometry` in the mod's settings: `2592x1444` is the mod; `1920x1444` keeps the stock width and
  is a diagnostic — if the receiver complains about *that* one it is the height check, if only the
  full-width one fails it is the width check.
- Log: `$TG_RUN_DIR/camfov.log` (supervisor) and `$TG_RUN_DIR/patched.log` (inside the camera
  process: which patches applied, which stream configs were served).

## Status (0.1.0, first on-device run)

The two sensor-side layers are in place and verified with an I²C read-back: the sensor really is
in the 2592 × 1444 window, and the MIPI receiver is programmed for it (no `REDUNDANT_PIXEL_ERR`,
no `REDUNDANT_LINE_ERR` — the errors the earlier experiments died on). **No frame reaches the
VI/ISP yet**: `FrameMonitor: sensor[0] frame count does not increase` and
`vdev<bout0>: poll timeout`, with the stream-config rewrite on or off. So: the takeover, the
patches and the receiver agreement work; the live view does not.

Known leads, in order: the readout registers the public HI556 register set changes and DJI's mode
table does not (`0x0024`/`0x002a` move with `y_addr_start`, `0x0070`/`0x0074`/`0x0804` differ too),
then the port-info tables (`libdcam_cam_info_e3t_zv902.so`, still 1920 × 814), then reading the
receiver's own counters over UIO to see whether it counts any input.

`serve_configs=false` turns the ISP-config rewrite off, so the sensor and receiver can be tested
on their own (the ISP then keeps its stock 1920 × 814 buffers).

## What can go wrong

- The camera process crashing is visible as **no Real View** until the supervisor restarts it; if it
  dies three times in a row the supervisor gives up and starts the stock service again.
- A wrong frame geometry shows up as `COMBO_RX_ERR` / `REDUNDANT_PIXEL_ERR` /
  `REDUNDANT_LINE_ERR` in `cam.log` and then `FrameMonitor: frame count does not increase`.
- If the wide frame is smaller or larger than the optics cover, the extra field is black or the
  corners darken (the sensor is calibrated for the stock window only).
- Nothing here survives a `tg uninstall`, and nothing here can brick anything: it is memory in one
  process, which the stock camera replaces the next time it starts.

## Files

| file | what |
|---|---|
| `camfov.c` | the preloaded library: sensor-library and stream-config patches |
| `supervisor.c` | the program: takes the camera service over, restarts it, hands it back |
