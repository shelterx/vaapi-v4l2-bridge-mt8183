# H.264 hardware encode on MT8183: what it can and cannot do

Short version: the encoder works, costs almost no CPU, and is limited by its
firmware to a fixed quality, roughly 1080p30 / 720p60. Nothing in the bridge is
holding it back; the two real blockers live in MediaTek's firmware interface and
in Mesa.

Measured on a 4 GB MT8183 (Cortex-A73/A53, Mali-G72) with kernel 7.3.5.

## What works

| | result |
|---|---|
| ffmpeg round trip (`h264_vaapi`) | 600 frames of 1080p60 in 14.4 s, stream decodes cleanly |
| CPU cost | ~2 ms per 1080p frame (software x264: 76-327 ms) |
| Session reuse | one `STREAMON` for the whole stream; 19 s CPU vs 53 s when rebuilt per frame |
| Chromium | finds the encoder, creates `EncSlice` configs, opens the node |

So as a *valid* H.264 encoder it is fine, and as a way to avoid burning four
cores it is excellent.

## Limitation 1: quality is fixed, bitrate is ignored

The encoder picks its own quantiser and nothing we send changes it. All of these
produce **byte-identical output**:

    -b:v 200k   vs   -b:v 6M   vs   -b:v 20M
    V4L2_CID_MPEG_VIDEO_H264_MAX_QP = 26   vs   51
    (bitrate set per picture, or once before STREAMON - same result)

From the kernel source:

- The V4L2 controls store `bitrate`, `rc_frame`, `rc_mb` and `h264_max_qp` in
  `ctx->enc_params`, but `mtk_venc_set_param()` forwards only profile, level,
  size, framerate, intra period, GOP size and **bitrate**.
- The bitrate reaches the firmware's VSI config at `STREAMON`, and the firmware
  ignores it. Runtime changes go through `VENC_SET_PARAM_ADJUST_BITRATE`, which
  does not even update the VSI config.
- QP bounds exist only in `venc_h264_vpu_config_ext`, which is selected by
  `uses_34bit`. MT8183 sets `uses_ext` but not `uses_34bit`, so it uses the
  plain config struct - which has no QP fields at all.

What that means in practice: quality is whatever the firmware decides, so the
picture looks blocky at anything below roughly 1 MB per 10 s of 1080p60.

**The one dial that works** is restarting the session, because a fresh
`STREAMON` begins at a lower QP. `V4L2SL_ENC_RESET_EVERY=N` does that every N
pictures:

| N | size (10 s) | PSNR vs source | wall |
|---|---|---|---|
| 0 (never) | 762 KiB | 30.5 dB | 14.1 s |
| 30 | 947 KiB | 34.9 dB | 14.3 s |
| **15 (default)** | 1218 KiB | 36.6 dB | 14.6 s |
| 10 | 1493 KiB | 37.1 dB | 14.9 s |
| 1 (per picture) | 9187 KiB | 38.8 dB | 19.5 s |

Under `N=1` the encoder is forced into all-intra coding, which is what the
first "good looking" sample encodes accidentally did.

## Limitation 2: the SoC's encoder is specified at 1080p30

MediaTek specifies MT8183 H.264 encode at 1920x1080 **up to 30 fps**, 
and the kernel agrees - the encoder exposes
`MTK_VENC_HD_MAX_W/H` = 1920x1088, an H.264 level ceiling of 4.2, a 40 Mbps
bitrate ceiling and a default framerate of 30000/1001, with no 4K capability
bit. Everything measured here sits at or above the rating.

Realtime input (`ffmpeg -re`), 8-10 s, `-b:v 20M`:

| mode | result |
|---|---|
| 1920x1080 @ 60 | 42 fps, **speed 0.69x** - above the 30 fps rating, short of 60 |
| 1280x720 @ 60 | 64 fps, speed 1.06x - holds |
| 1920x1080 @ 30 | 32 fps, speed 1.06x - holds |

All three produced ~2.5 Mbps regardless of the requested 20 Mbps (limitation 1).

For comparison, software x264 `ultrafast` does 84 fps at 1080p60 on this CPU -
faster *and* better looking than the hardware at 1080p60. The hardware's value
is the CPU it leaves free, which matters when something else needs those cores.

So the usable modes are 720p60 (64 fps) and 1080p30 (32 fps) - the latter being
exactly what the hardware is rated for, and 720p60 fitting because it is fewer
pixels per frame. Wanting 1080p60 is wanting something this encoder does not
have.

## Limitation 3: Chromium cannot feed it

Chromium does reach the encoder:

    H.264-enc config uses /dev/video5 (VA profile 13 rt=0x1)
    opened /dev/video5 (MT8183 video encoder)
    [ERROR] media/video/video_encode_accelerator_adapter.cc:317
      Unable to create a mappable shared image.
    [OpenH264] ...                        <- falls back to software

On Linux the input frames are requested with
`gfx::BufferUsage::VEA_READ_CAMERA_AND_CPU_READ_WRITE` (the source comments
that only Ozone/GBM can create it). That request goes to gbm, i.e. to Mesa's
panfrost driver, which does not offer NV12 for that usage -- the same family as
the `Cannot create bo with format=(Y_UV, 420, ...) usage=Scanout|...` message
Chromium prints at startup. The VA driver is not involved: the allocation fails
before a frame is submitted.

Also note the feature gate: VA-API encode on Linux is off unless
`--enable-features=AcceleratedVideoEncoder` is passed.

## Other limits, by design

- **8-bit 4:2:0 only.** The encoder's OUTPUT formats are NV12M/NV21M/YUV420M/
  YVU420M. No 10-bit, no 4:2:2, so HDR and high-bitrate chroma are out.
- **No B-frames**, and no per-slice control: the encoder is stateful, the
  firmware decides slicing.
- **H.264 only** for this path (VP8 encode exists in the driver but is a
  different, older firmware interface).
- **Level capped at 4.2** (a V4L2 menu limit on this SoC, matching the
  1080p30-class rating).
- **The driver assumes 30 fps** unless `VIDIOC_S_PARM` is set, and the bridge
  does not set it. Harmless today - rate control is inert and no frames are
  skipped (600 in, 600 out) - but the correct thing to fix if it ever works,
  since a 60 fps feed would otherwise be budgeted as 30.

## What would have to change for more

Neither is the bridge's job; both are recorded so nobody re-derives them.

- **Rate control**: forward `rc_frame`/`rc_mb`/`h264_max_qp` into
  `venc_enc_param`, and give the 32-bit VSI config QP fields (a firmware ABI
  change, not a driver tweak) -- or use the vendor MediaTek driver, which
  exposes VBR/CQ and frame-level rate control. Upstream work in this area (the
  2024 "h264 extend vsi" series) only adds `max_qp`/`min_qp` to the 34-bit
  config, which MT8183 does not use, so there is no userspace route to it.
- **Chromium**: either Mesa accepts NV12 with
  `VEA_READ_CAMERA_AND_CPU_READ_WRITE` in panfrost's gbm usage table, or
  Chromium uses `GPU_READ_CPU_READ_WRITE` on Linux as it already does on
  Windows/macOS/Android. Searching turned up no flag, feature or upstream fix
  that avoids it, so it is a real external blocker rather than our bug.

## When to use it

- **Use the hardware encoder** for 720p60 or 1080p30 capture, streaming to a
  local client, or anything where the CPU matters more than the picture.
  `V4L2SL_ENC_RESET_EVERY=15` (default) is a good starting point; drop it to 10
  if you want more quality and can afford ~1.5 MB per 10 s.
- **Use software x264** when quality or 1080p60 matters. It is faster than the
  hardware at 1080p60 and roughly 20 dB better at a comparable size.

The code is `src/v4l2stateless_h264enc.c` and `tests/test_h264enc_session.c` 
(which pins the session and queue behaviour without needing the VPU).
