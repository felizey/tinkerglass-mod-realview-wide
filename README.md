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
| VI/ISP stream format | `res = 1920, 814` in `/system/etc/stream_group/*_hi556.conf` | those lines served from a memfd with the wide geometry (`serve_configs`), and optionally the liveview YUV streams' size (`liveview_height`) |
| **ISP crop** | the ISP itself, from the VI's frame geometry | **not patchable from here** — see Status |

Every patch checks the bytes it replaces first, and the program refuses to start on a firmware other
than the one it was written for. Anything unexpected leaves the camera stock (narrow, working).

The display path is untouched: the ISP still produces the 1280 × 720 live view, it is just cropped
from a wider frame — and, as measured, that crop is exactly what sets the visible field.

## Using it

- Start it from **More → Wide front view**, or `./tg dev open camfov`. It runs until it is stopped
  (a second start replaces the first), the stock UI goes away, or the goggles restart.
- `geometry` in the mod's settings: `stock` leaves the sensor alone and only rewrites the stream
  configs (the safe A/B); `1920x1080` is a 1080-line readout at the stock 59.94 fps timing (the
  window has to sit at the top of the array: the readout must end before the driver's 1134-line
  frame); `2592x1444` is the full sensor width, which needs the 30 fps timing; `1920x814` is the
  stock window with `crop_fhd_enable` cleared and `1920x1444` the vertical diagnostic.
- `fov_ctrl`: serve the camera's default property tree (`dji_default_camera_dual_hi556_us.json`) with
  this value in every `fov_ctrl` node; `-1` leaves it alone. Proven *not* to be what the service
  applies (see Status) — it stays as the diagnostic that showed so.
- `liveview_height`: rewrite the liveview YUV streams from 1280 × 720 to 1280 × this. Only inside
  `reprocess_lv*`/`reprocess_yuv` sections. 542 is the sensor frame's own aspect — it aborts the
  camera (see Status).
- Log: `$TG_RUN_DIR/camfov.log` (supervisor) and `$TG_RUN_DIR/patched.log` (inside the camera
  process: which patches applied, which stream configs were served).

## Status (measured on fw 10.00.67.17)

The takeover works and every patch in the table above is verified applied inside the running
`dji_camera3` (patches are gated on their bytes; `patched.log` says which ones went in). What the
measurements then showed is that the sensor mode is **not** where the field of view is decided.

| question | measurement |
|---|---|
| does a patched sensor mode reach the sensor? | Yes. In `1920x1080` mode the HI556's own registers read back the requested window (`0x0026` = 432/54, `0x002c` = 1133, `0x0a14` = 1080) with the driver's timing (`0x0006` = 1134, `0x0008` = 2564). |
| does the wide frame reach the ISP? | **No.** The ISP output buffer is `1920 × 1080` (from the stream config) but only the top ~814 rows carry image, the rest is stale memory: the VI hands over the 814 lines its own mode declares. The dump file names stay `1920x814` whatever the config says. |
| what limits the visible field? | The ISP's **input crop**: it keeps a **1420 × 799 centre crop** of the 1920 × 814 frame (x = 250, y = 7) and scales that to 1280 × 720. Measured identically in the stock and in the 1080-line mode (NCC 0.98 against the raw frame), i.e. the crop follows the *frame the VI reports*, not the sensor's real readout. |
| is the width lost in the sensor? | No. 1420/1920 = 0.74 is the whole difference between the ~39° Real View and the ~53° the frame already carries. |

Consequently the wide view is a *crop* problem, and the crop is set from the VI frame geometry
(1920 × 814), which comes from the kernel's built-in camera driver — no kernel modules are shipped
on this build, so userspace cannot restate it. Two attempts to work around it are closed:

- patching the cam-info plugin's port tables (`patch_port_info`) applies (4 tables rewritten, the
  three right-hand ones read 0) and changes nothing: the crop and the dump names stay stock;
- asking the liveview YUV streams for the sensor frame's own aspect (`liveview_height=542`) makes
  `dji_camera3` **abort** (`signal 6`) after ~15 s, three times, then the supervisor restores the
  stock service — the liveview size is validated against the port info.

So this mod currently proves the mechanism, not the wider view. The remaining lever is the crop
parameter itself, which lives behind the ISP/VI configuration (ISP parameter blobs or the kernel
driver's mode table), not behind anything `/system` presents as a file.

Useful by-products that do work: the `stock` geometry (sensor untouched, only stream configs
rewritten) is a safe way to try config ideas, and the dump recipe in the repo docs shows the
1420 × 799 crop next to the full frame the pipeline carries.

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
