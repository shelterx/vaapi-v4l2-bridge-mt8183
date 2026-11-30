# H.264 hardware encode on MT8183: what it can and cannot do

Short version: the encoder works well. Its quality is competitive with software
x264 at the same bitrate and it costs almost no CPU. What limits it is the
SoC's rating - 1080p30 - and, for Chromium specifically, a Mesa buffer-usage
gap that has nothing to do with the bridge.

Measured on a 4 GB MT8183 (Cortex-A73/A53, Mali-G72) with kernel 7.3.5.

## What works

10 s of 1080p60 from BigBuckBunny, PSNR against the source:

| encoder | bitrate | size | PSNR | wall | CPU |
|---|---|---|---|---|---|
| **MT8183 VENC** | 6 Mbps | 7567 KiB | **47.4 dB** | **14.1 s** | **13.4 s** |
| x264 veryfast | 6 Mbps (capped) | 6386 KiB | 46.7 dB | 17.0 s | 91.1 s |

Better quality at the same bitrate, faster wall clock, **6.8x less CPU**. The
rate control is real: asking for 2 / 6 / 12 Mbps gives 2.4 / 4.9 / 6.5 Mbps with
49 / 57 / 59 dB on an easy six-second section.

## The one thing that has to be right: the frame rate

This cost a full investigation, so it is written down properly.

The encoder divides its bitrate budget by the frame rate. The kernel driver's
default is 30 fps (1001/30000), and **the bridge originally never set it**, so a
60 fps stream was encoded as if it had 30 fps. The same `-b:v 6M` request then
produced **0.6 Mbps instead of 6 Mbps** - a tenth of the bits, and a very blocky
picture. That is what "the hardware encoder looks bad" turned out to be.

The fix is one ioctl, `VIDIOC_S_PARM`, filled in from the client's
`VAEncMiscParameterTypeFrameRate` (see `enc_apply_controls` in
`src/v4l2stateless_h264enc.c`):

| frame rate set? | size (10 s) | PSNR |
|---|---|---|
| no (driver assumes 30) | 762 KiB | 30.5 dB |
| yes, 60 fps | 7749 KiB | 47.4 dB |

A V4L2-only encoder needs the same call - `tools/v4l2_venc_stdin.c` shows the
bare-device version. `V4L2SL_ENC_RESET_EVERY` remains as an A/B knob for the old
"a fresh session starts at a lower QP" behaviour, but its default is now 0:
with rate control working, restarting the session throws that state away
(restarting every 15 pictures gives 2020 KiB / 37.1 dB instead of
7749 KiB / 47.4 dB).

Bitrate, GOP size, profile and level reach the firmware. `rc_frame`, `rc_mb` and
`h264_max_qp` are stored in the driver and never forwarded
(`mtk_venc_set_param()` copies a fixed field set into `venc_enc_param`), so QP
bounds are not tunable - but with rate control working they are not needed.

## Limitation 1: the SoC's encoder is rated 1080p30

Not a defect: MediaTek specifies MT8183 H.264 encode at 1920x1080 **up to
30 fps**, and the kernel agrees - `MTK_VENC_HD_MAX_W/H` = 1920x1088, an H.264
level ceiling of 4.2, a 40 Mbps bitrate ceiling, default framerate 30000/1001,
no 4K capability bit.

Measured with realtime input (`ffmpeg -re`), 8 s, `-b:v 20M`:

| mode | result |
|---|---|
| 1920x1080 @ 60 | 43 fps, speed 0.72x - above the 30 fps rating, short of 60 |
| 1280x720 @ 60 | 64 fps, speed 1.06x - holds |
| 1920x1080 @ 30 | 32 fps, speed 1.06x - holds |

Usable modes are 720p60 and 1080p30. For real 1080p60, x264 does 84 fps on this
CPU at ultrafast - at 76 ms of CPU per frame instead of 2 ms.

## Limitation 2: Chromium cannot feed it

Chromium reaches the encoder:

    H.264-enc config uses /dev/video5 (VA profile 13 rt=0x1)
    opened /dev/video5 (MT8183 video encoder)
    [ERROR] media/video/video_encode_accelerator_adapter.cc:317
      Unable to create a mappable shared image.
    [OpenH264] ...                        <- falls back to software

On Linux the adapter requests its input frames with
`gfx::BufferUsage::VEA_READ_CAMERA_AND_CPU_READ_WRITE`, which only Ozone/GBM can
create. That request goes to gbm, i.e. to Mesa's panfrost driver, which offers
no NV12 for that usage - the same family as the
`Cannot create bo with format=(Y_UV, 420, ...) usage=Scanout|...` message
Chromium prints at startup. The VA driver is not involved: the allocation fails
before a frame is submitted. No flag, feature or Mesa fix for it was found.

Also worth knowing: VA-API encode on Linux is off unless
`--enable-features=AcceleratedVideoEncoder` is passed.

## Other limits, by design

- **8-bit 4:2:0 only** - the encoder takes NV12M/NV21M/YUV420M/YVU420M.
- **No B-frames and no per-slice control** - the encoder is stateful and the
  firmware decides both. B-frames would only buy compression if latency were
  free, which it is not for streaming.
- **H.264 only** on this path.
- **Level capped at 4.2** (a V4L2 menu limit on this SoC).

## What would have to change for more

- **4K or 1080p60**: different silicon. The driver exposes 4K for MT8192/MT8195
  through a capability bit MT8183 does not have.
- **QP bounds / VBR**: forward `rc_frame`/`rc_mb`/`h264_max_qp` into
  `venc_enc_param` and give the 32-bit VSI config QP fields. Upstream work here
  (the 2024 "h264 extend vsi" series) only adds `max_qp`/`min_qp` to the 34-bit
  config, which MT8183 does not use. With CBR working this is a refinement, not
  a fix.
- **Chromium**: Mesa accepting NV12 with `VEA_READ_CAMERA_AND_CPU_READ_WRITE`,
  or Chromium using `GPU_READ_CPU_READ_WRITE` on Linux as it does on
  Windows/macOS/Android.

## When to use it

- **Use the hardware encoder** for 720p60 or 1080p30 - streaming, screen
  capture, anything CPU-sensitive. At equal bitrate it beats x264 veryfast in
  both quality and speed, for 7x less CPU.
- **Use software x264** only when you need 1080p60 or more than 8-bit.

Detailed measurements and kernel source references are in `H264-ENCODE.md`. The
code is `src/v4l2stateless_h264enc.c`; `tests/test_h264enc_session.c` pins the
session and queue behaviour without the VPU, and `tools/v4l2_venc_stdin.c`
encodes a raw NV12 stream through the device with no libva at all - useful for
comparing the VA layer against the bare device.
