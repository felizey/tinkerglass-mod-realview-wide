# camfov — wide front view

Real View shows the centre **1420 × 799** of a **1920 × 814** frame from each front camera: about
39° horizontally, and the 1920 sensor window is itself the narrow part. The sensors are 5 MP parts
(2592 × 1944): the firmware simply programs a small window and the receiver is told to expect it.

This mod takes the camera service over and starts it with the sensor in its **full-width 16:9
window** (2592 × 1444, about 64° horizontally at the stock pixel rate, ~30 fps), or — better for
a 720p live view — the **2×2-binned 1296 × 722** mode, which downscales in the sensor.

Experimental. The stock camera comes back when the mod stops; nothing is written to disk.

## How it works

`dji_camera3` fixes the frame geometry in **data**, not in code: a 0x50-byte sensor mode
struct in `librcam.so` (pixel clock, llp/fll, readout mode), a 0xb0-byte output-info entry in
`libsensor_hi556.so` (the width/height the MIPI receiver *and* librcam's readout info read),
the sensor's own register table, and the ISP stream configs. Round 1–3 patched the code that
reads those tables and changed the sensor registers behind them, so the sensor was wide while
the framework and the VI still described 1920 × 814.

This mod makes the whole set agree instead. It takes the camera service over and starts it
with a preload that, before the first probe/stream:

```
More → Wide front view
  └─ camfov (bin/camfov, the supervisor)
       ├─ setprop ctl.stop dji_camera3          (what DJI's own power scripts do)
       ├─ wait until the stock process is gone  (it holds the sensor)
       └─ exec /system/bin/dji_camera3 -d cs -m coroutine -g -p …
            LD_PRELOAD=camfov.so:libdcam_hook.so
              └─ data patches (all byte-gated, nothing written to disk)
                   ├─ librcam.so: llp/fll in the two 0x50-byte mode structs
                   ├─ libsensor_hi556.so: the output-info width/height pairs
                   ├─ libsensor_hi556.so: the sensor mode register words
                   └─ stream_group/*_hi556.conf served from a memfd
```

| layer | owner | what camfov changes |
|---|---|---|
| frame timing | `librcam.so` 0x50-byte mode structs (+0x48 pclk, +0x4c llp, +0x4e fll) | llp 2816 / fll 2068 (~30 fps); pclk stays 174200 kHz |
| width/height the VI is told | `libsensor_hi556.so` `readout_output_info_table` (+0x6c/+0x6e, +0x74/+0x76) | 2592 × 1444, or 1296 × 722 |
| what the sensor reads | `libsensor_hi556.so` mode table (32-bit named register list) | the wide or 2×2-binned window and output size |
| ISP buffers | `stream_group/*_hi556.conf` `res`/`fps` | the same geometry and 29.97 fps for the RAW streams |
| ISP port metadata | `libdcam_cam_info_e3t_zv902.so` liveview port structs | every populated port descriptor |

Every patch checks the bytes it replaces first and the program refuses to start on a firmware
other than the one it was written for. Anything unexpected leaves the camera stock.

The display path is untouched: the ISP still produces the 1280 × 720 live view, now from the
full-width frame, so the visible field grows instead of being the centre 1420 × 799 crop.

### Two ways to get there

- `2592x1444` — the full sensor width in 16:9. The ISP crops the wide frame to the liveview
  aspect and scales it; ~64° horizontally, four times the pixel rate of the live view.
- `1296x722` — the **earliest downscale**: the sensor's own 2×2 binning. Same field of view,
  a quarter of the pixels over MIPI and through the ISP, and the ISP only scales 1296 × 722 to
  1280 × 720. This is the better target for a 720p live view; it is newer and needs tuning.

## Status (fw 10.00.67.17)

Two paths, both memory-only:

- **Liveview at the frame's own aspect (works).** Sensor untouched; the liveview output and its
  port records go to 1280 × 542, so the ISP keeps the 1920-wide sensor window instead of a
  1420 × 799 centre crop: about 48° instead of 39° horizontally, letterboxed. A bench camera
  starts that stream and processes frames without the abort the earlier attempt hit.
- **Full sensor width (blocked at the VI).** 2592 × 1444 and the 2×2-binned 1296 × 722 are
  patched into the sensor tables, the receiver and the stream configs, and reach the receiver,
  but the VI format request is built from the framework's own copy of the port geometry (1920 ×
  814) before the camera library is called. 2592 × 1444 then fails as `REDUNDANT_LINE_ERR`;
  binned 1296 × 722 is rejected by the VI with `EINVAL`.

Separately, a camera started from the menu runs in `dji_services`, which may not ioctl
`/dev/media0`; only the stock camera's `start_dji_camera` domain can, and only init may
transition into it. Every run so far is therefore a permissive-window bench with no display:
the geometry is measured in `cam.log`, not seen.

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
| `camfov.c` | the preloaded library: sensor-library, port-record and stream-config patches |
| `supervisor.c` | the program: takes the camera service over, restarts it, hands it back |
