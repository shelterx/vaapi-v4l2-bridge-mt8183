// SPDX-License-Identifier: MIT
/*
 * H.264 hardware encode through the MTK stateful m2m encoder.
 *
 * The encoder is stateful: queue one raw NV12M frame on OUTPUT, dequeue the
 * bitstream on CAPTURE. SPS/PPS, slicing and rate control live in the
 * kernel/firmware, so a VA encode picture maps to little more than a handful
 * of V4L2 controls - the opposite of the stateless decode path.
 *
 * Minimal by design:
 *   - H.264 only, one frame in flight, no B-frames, no per-slice control;
 *   - the m2m queue is built and torn down per picture. That is a few ms of
 *     setup per frame and the first thing to optimise if this ever runs at
 *     frame rate; v4l2stateless_jpeg.c keeps its queue in ctx->jpeg_q and
 *     would be the model for that.
 */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/videodev2.h>

#include "v4l2stateless.h"

#define ENC_NBUFS 2
#define MAX_PLANES 4

static int enc_xioctl(int fd, unsigned long req, void *arg)
{
    int r;

    do {
        r = ioctl(fd, req, arg);
    } while (r == -1 && errno == EINTR);
    return r;
}

static struct v4l2sl_buffer *enc_buffer_by_id(struct v4l2sl_context *ctx,
                                              VABufferID id)
{
    struct v4l2sl_buffer *b = ctx->buffers;

    while (b) {
        if (b->buffer_id == id)
            return b;
        b = b->next;
    }
    return NULL;
}

/* Borrowed NV12 view of the source surface. Same rules as the JPEG encoder:
 * memfd mapping when the surface is bound to V4L2, else the CPU buffer.
 * A surface a client rendered through its exported bo is the exception:
 * the bridge cannot see those GL writes, so refresh the memfd snapshot
 * from the bo first — encoding the creation-time memfd (zeros) is the
 * solid-green picture Sunshine saw. MEMFD/CPU writers own their backing. */
static const uint8_t *enc_surface_nv12(struct v4l2sl_surface *s,
                                       uint32_t *stride, uint32_t *alh)
{
    if (s->gbm_bo && s->last_writer != V4L2SL_WRITER_MEMFD &&
        s->last_writer != V4L2SL_WRITER_CPU) {
        if (v4l2sl_gbm_refresh_memfd(s) < 0)
            fprintf(stderr,
                    "v4l2stateless: h264enc: bo->memfd refresh failed\n");
    }
    if (s->memfd_fd >= 0 && s->stride && s->aligned_h) {
        size_t sz = v4l2sl_capture_plane_size(
            s->cap_fourcc ? s->cap_fourcc : V4L2_PIX_FMT_NV12, s->stride,
            s->aligned_h);
        uint8_t *p = v4l2sl_surface_map_memfd(s, sz);

        if (!p)
            return NULL;
        *stride = s->stride;
        *alh = s->aligned_h;
        return p;
    }
    if (s->cpu_ptr) {
        *stride = s->cpu_stride ? s->cpu_stride : s->width;
        *alh = s->height;
        return s->cpu_ptr;
    }
    return NULL;
}

/* level_idc (H.264 syntax, e.g. 42 for 4.2) -> the V4L2 enum the driver takes.
 * MT8183 caps at 4.2, so anything above it is clamped. */
static uint32_t enc_level(uint8_t level_idc)
{
    switch (level_idc) {
    case 30: return V4L2_MPEG_VIDEO_H264_LEVEL_3_0;
    case 31: return V4L2_MPEG_VIDEO_H264_LEVEL_3_1;
    case 32: return V4L2_MPEG_VIDEO_H264_LEVEL_3_2;
    case 40: return V4L2_MPEG_VIDEO_H264_LEVEL_4_0;
    case 41: return V4L2_MPEG_VIDEO_H264_LEVEL_4_1;
    default: return V4L2_MPEG_VIDEO_H264_LEVEL_4_2;
    }
}

/* VAProfile -> V4L2 profile. The client's VAProfile is the authority: the
 * H.264 sequence buffer carries level_idc but no profile idc. */
static uint32_t enc_profile(uint32_t profile)
{
    switch (profile) {
    case VAProfileH264ConstrainedBaseline:
        return V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE;
    case VAProfileH264Main:
        return V4L2_MPEG_VIDEO_H264_PROFILE_MAIN;
    case VAProfileH264High:
        return V4L2_MPEG_VIDEO_H264_PROFILE_HIGH;
    default:
        return V4L2_MPEG_VIDEO_H264_PROFILE_MAIN;
    }
}

static int enc_ctrl(int fd, unsigned id, int val)
{
    struct v4l2_control c = { .id = id, .value = val };

    if (enc_xioctl(fd, VIDIOC_S_CTRL, &c) < 0) {
        fprintf(stderr, "v4l2stateless: h264enc ctrl 0x%x=%d: %s\n", id, val,
                strerror(errno));
        return -1;
    }
    if (getenv("V4L2SL_DEBUG")) {
        struct v4l2_control rb = { .id = id };

        if (enc_xioctl(fd, VIDIOC_G_CTRL, &rb) == 0 && rb.value != val)
            fprintf(stderr,
                    "v4l2stateless: h264enc ctrl 0x%x set %d reads %d\n", id,
                    val, (int)rb.value);
    }
    return 0;
}

/* 1 if the buffer carries a coded slice (NAL 1 or 5). The MTK encoder hands
 * the parameter sets back in their own capture buffer, so a client that stops
 * at the first DQBUF gets SPS/PPS and no picture - which is exactly what
 * ffmpeg reported as "missing picture in access unit". */
static int enc_has_slice(const uint8_t *p, int n)
{
    for (int i = 0; i + 4 < n; i++) {
        if (p[i] || p[i + 1] || p[i + 2] != 1)
            continue;
        if ((p[i + 3] & 0x1f) == 1 || (p[i + 3] & 0x1f) == 5)
            return 1;
    }
    return 0;
}

/* Setup died before the session was persisted: nothing owns the fd or the
 * mappings yet, so release them here. They used to leak on every failure. */
static void enc_discard_setup(int fd, void *maps[2][ENC_NBUFS][MAX_PLANES],
                              size_t lens[2][ENC_NBUFS][MAX_PLANES],
                              int n_out, int n_cap)
{
    for (int i = 0; i < n_out && i < ENC_NBUFS; i++)
        for (unsigned pl = 0; pl < MAX_PLANES; pl++)
            if (maps[0][i][pl] && maps[0][i][pl] != MAP_FAILED)
                munmap(maps[0][i][pl], lens[0][i][pl]);
    for (int i = 0; i < n_cap && i < ENC_NBUFS; i++)
        if (maps[1][i][0] && maps[1][i][0] != MAP_FAILED)
            munmap(maps[1][i][0], lens[1][i][0]);
    if (fd >= 0)
        close(fd);
}

/* Applied on setup and again for every picture: with a persistent session the
 * client's per-frame rate-control updates (ffmpeg sends one per frame) have to
 * reach the encoder, or it keeps coding at whatever the first frame left it
 * with. */
static void enc_apply_controls(struct v4l2sl_context *ctx, int fd,
                               uint32_t bitrate, uint32_t gop,
                               uint32_t profile, int level_idc,
                               uint32_t fps_num, uint32_t fps_den)
{
    struct v4l2sl_enc_session *e = &ctx->enc;

    /*
     * The frame rate is not a cosmetic detail: the encoder's rate control
     * divides its bitrate budget by it. Without VIDIOC_S_PARM the driver
     * assumes 30 fps (1001/30000), and the same 6 Mbps request then produced
     * 0.6 Mbps of output - a tenth of the bits, and the blocky picture that
     * came with it. Setting it took the same encode to 7.3 MB / ~6 Mbps.
     */
    if (fps_num && fps_den && (e->c_fps_num != fps_num || e->c_fps_den != fps_den)) {
        struct v4l2_streamparm parm = { 0 };

        parm.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        parm.parm.output.timeperframe.numerator = fps_den;
        parm.parm.output.timeperframe.denominator = fps_num;
        if (enc_xioctl(fd, VIDIOC_S_PARM, &parm) == 0) {
            e->c_fps_num = fps_num;
            e->c_fps_den = fps_den;
        }
    }

    /* Unchanged values are not rewritten: a persistent session would otherwise
     * issue seven S_CTRLs per picture, and each one also makes the driver send
     * an ADJUST_* message to the firmware for that frame. */
    if (e->c_profile != profile) {
        enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_PROFILE, (int)profile);
        e->c_profile = profile;
    }
    /* Frame-level rate control has to be switched on explicitly: without it
     * the encoder keeps its default QP and the bitrate request quietly does
     * nothing. */
    enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 1);
    enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
             V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
    if (bitrate && e->c_bitrate != bitrate) {
        enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_BITRATE, (int)bitrate);
        e->c_bitrate = bitrate;
    }
    enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_MAX_QP, 40);
    /* Join the parameter sets to the first frame (and to every IDR after it)
     * instead of letting them appear once per session. The driver's default is
     * SEPARATE, and with it a decoder that starts later - or a client that
     * re-connects - has no SPS/PPS until the next STREAMON. */
    if (e->c_hdr_mode != 1) {
        enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_HEADER_MODE,
                 V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
        e->c_hdr_mode = 1;
    }
    if (e->c_gop != gop) {
        enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_GOP_SIZE, (int)gop);
        enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, (int)gop);
        e->c_gop = gop;
    }
    if (level_idc && e->c_level != (uint32_t)level_idc) {
        enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
                 (int)enc_level((uint8_t)level_idc));
        e->c_level = (uint32_t)level_idc;
    }
}

void v4l2sl_h264_enc_teardown(struct v4l2sl_context *ctx)
{
    struct v4l2sl_enc_session *e = &ctx->enc;

    if (!e->valid)
        return;
    if (e->fd >= 0) {
        enum v4l2_buf_type t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;

        enc_xioctl(e->fd, VIDIOC_STREAMOFF, &t);
        t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        enc_xioctl(e->fd, VIDIOC_STREAMOFF, &t);
        for (int i = 0; i < e->n_out; i++)
            for (unsigned pl = 0; pl < 4; pl++)
                if (e->ol[i][pl] && e->om[i][pl])
                    munmap(e->om[i][pl], e->ol[i][pl]);
        for (int i = 0; i < e->n_cap; i++)
            if (e->cl[i] && e->cm[i])
                munmap(e->cm[i], e->cl[i]);
        close(e->fd);
    }
    memset(e, 0, sizeof(*e));
    e->fd = -1;
}

/* Walk the NAL start codes in a coded buffer: return the type of the first
 * slice NAL (1 or 5), and optionally cache the SPS/PPS NAL units. The kernel's
 * PREPEND_HEADER is one-shot and mainline has no REPEAT_SEQ_HEADER control, so
 * re-emitting the parameter sets before every IDR is userspace work - exactly
 * what Android's v4l2_codec2 HAL does when the driver lacks the capability. */
static int enc_scan_nals(const uint8_t *buf, size_t len, uint8_t *hdr,
                         size_t *hdr_len, size_t hdr_cap)
{
    size_t i = 0;
    int first_slice = 0;

    while (i + 4 < len) {
        if (buf[i] || buf[i + 1] || buf[i + 2] != 1) {
            i++;
            continue;
        }
        size_t nal = i + 3;
        int type = buf[nal] & 0x1f;
        size_t next = nal + 1;

        while (next + 3 < len &&
               !(buf[next] == 0 && buf[next + 1] == 0 && buf[next + 2] == 1))
            next++;
        size_t end = (next + 3 < len) ? next : len;

        if ((type == 7 || type == 8) && hdr && hdr_len &&
            (*hdr_len + 3 + (end - nal)) <= hdr_cap) {
            hdr[(*hdr_len)++] = 0;
            hdr[(*hdr_len)++] = 0;
            hdr[(*hdr_len)++] = 1;
            memcpy(hdr + *hdr_len, buf + nal, end - nal);
            *hdr_len += end - nal;
        }
        if ((type == 1 || type == 5) && !first_slice)
            first_slice = type;
        i = end;
    }
    return first_slice;
}

static int enc_first_nal_type(const uint8_t *buf, size_t len)
{
    for (size_t i = 0; i + 4 < len; i++)
        if (!buf[i] && !buf[i + 1] && buf[i + 2] == 1)
            return buf[i + 3] & 0x1f;
    return 0;
}

/* Drop filler-data NALs (type 12) from the assembled packet, in place.
 *
 * The MTK firmware pads pictures for CBR with a filler NAL that is a bare
 * 0xff run and carries no rbsp_trailing_bits. That is invalid per spec:
 * ffmpeg's decoder skips filler without syntax checks, but strict CBS
 * consumers reject the whole packet over it (Sunshine's SPS read-back
 * failed with "rbsp_stop_one_bit: bitstream ended" / "Failed to read unit
 * 2 (type 12)" on exactly this). Filler carries no picture data and every
 * decoder ignores it, so removing the NAL is lossless for playback and
 * saves the padding bytes on the wire.
 *
 * Walks start codes the same way enc_scan_nals does; kept NALs are
 * compacted down (out <= i always, so the memmove never overlaps forward). */
static uint32_t enc_strip_filler(uint8_t *buf, uint32_t len)
{
    uint32_t out = 0, i = 0;

    while (i + 4 < len) {
        uint32_t nal, next, end;
        int type;

        if (buf[i] || buf[i + 1] || buf[i + 2] != 1) {
            i++;
            continue;
        }
        nal = i + 3;
        type = buf[nal] & 0x1f;
        next = nal + 1;
        while (next + 3 < len &&
               !(buf[next] == 0 && buf[next + 1] == 0 && buf[next + 2] == 1))
            next++;
        end = (next + 3 < len) ? next : len;

        if (type != 12) {
            if (out != i)
                memmove(buf + out, buf + i, end - i);
            out += end - i;
        }
        i = end;
    }
    return out;
}

/* ---- SPS VUI full-range patch ----
 *
 * The MTK encoder emits no color signaling in the SPS VUI, so clients default
 * to limited range and crush the shadows of a full-range source (Sunshine
 * sends JPEG-range NV12). The firmware ignores S_FMT colorspace and exposes no
 * VUI control, so the fix is to patch the SPS itself: set
 * video_signal_type_present_flag=1 and video_full_range_flag=1. The signal-type
 * block is bit-spliced into the SPS and everything after the insertion point
 * is preserved bit-for-bit, so only the VUI differs and the picture is
 * untouched (verified by decode round-trip). Fail-safe: an SPS that cannot be
 * parsed, or that uses scaling lists / HRD / has no VUI, is left untouched. */

#define ENC_SPS_MAX_BITS 4096

typedef struct { uint8_t *b; size_t n, pos; int err; } enc_sps_br;

static int enc_sps_u1(enc_sps_br *r)
{
    if (r->pos >= r->n) { r->err = 1; return 0; }
    return r->b[r->pos++];
}

static unsigned enc_sps_u(enc_sps_br *r, int k)
{
    unsigned v = 0;
    for (int i = 0; i < k; i++) v = (v << 1) | (unsigned)enc_sps_u1(r);
    return v;
}

static unsigned enc_sps_ue(enc_sps_br *r)
{
    int z = 0;
    while (!enc_sps_u1(r)) {
        if (++z > 64 || r->err) { r->err = 1; return 0; }
    }
    if (r->err) return 0;
    unsigned v = enc_sps_u(r, z);
    return z ? ((1u << z) - 1u) + v : 0u;
}

static int enc_sps_se(enc_sps_br *r)
{
    unsigned u = enc_sps_ue(r);
    if (r->err) return 0;
    return (u & 1) ? -(int)((u + 1) / 2) : (int)(u / 2);
}

/* De-emulate an RBSP payload into a 0/1 bit array (MSB first). */
static int enc_rbsp_to_bits(const uint8_t *p, size_t n, uint8_t *bits, size_t *nbits)
{
    uint8_t rbsp[512];
    size_t rn = 0, zc = 0;

    if (n > sizeof(rbsp)) return 0;
    for (size_t i = 0; i < n; i++) {
        uint8_t b = p[i];
        if (zc >= 2 && b == 3) continue;
        rbsp[rn++] = b;
        zc = (b == 0) ? zc + 1 : 0;
    }
    if (rn * 8 > ENC_SPS_MAX_BITS) return 0;
    for (size_t i = 0; i < rn; i++)
        for (int bit = 0; bit < 8; bit++)
            bits[i * 8 + bit] = (rbsp[i] >> (7 - bit)) & 1;
    *nbits = rn * 8;
    return 1;
}

/* Parse the SPS to locate video_signal_type_present_flag and the syntax end.
 * Returns 1 on success; *patch is 1 when the flag was present-but-zero. */
static int enc_parse_sps(enc_sps_br *r, size_t *sig_pos, int *sig_val,
                         size_t *syntax_end, int *patch)
{
    unsigned profile_idc = enc_sps_u(r, 8);
    (void)enc_sps_u(r, 6); (void)enc_sps_u(r, 2);
    (void)enc_sps_u(r, 8);
    (void)enc_sps_ue(r);
    if (profile_idc == 100 || profile_idc == 110 || profile_idc == 128 ||
        profile_idc == 138 || profile_idc == 144) {
        unsigned chroma = enc_sps_ue(r);
        if (r->err) return 0;
        if (chroma == 3) (void)enc_sps_u1(r);
        (void)enc_sps_ue(r); (void)enc_sps_ue(r);
        (void)enc_sps_u1(r);
        if (enc_sps_u1(r)) return 0;      /* scaling lists: unsupported, bail */
    }
    (void)enc_sps_ue(r);
    unsigned poc = enc_sps_ue(r);
    if (r->err) return 0;
    if (poc == 0) {
        (void)enc_sps_ue(r);
    } else if (poc == 1) {
        (void)enc_sps_u1(r); (void)enc_sps_se(r); (void)enc_sps_se(r);
        unsigned n = enc_sps_ue(r);
        if (r->err) return 0;
        for (unsigned i = 0; i <= n; i++) (void)enc_sps_se(r);
    }
    (void)enc_sps_ue(r);
    (void)enc_sps_u1(r);
    (void)enc_sps_ue(r);
    (void)enc_sps_ue(r);
    unsigned mb_only = enc_sps_u1(r);
    if (r->err) return 0;
    if (!mb_only) (void)enc_sps_u1(r);
    (void)enc_sps_u1(r);
    if (enc_sps_u1(r)) {
        for (int i = 0; i < 4; i++) (void)enc_sps_ue(r);
        if (r->err) return 0;
    }
    if (!enc_sps_u1(r)) return 0;         /* no VUI: nothing to patch */
    if (enc_sps_u1(r)) {                  /* aspect_ratio_info_present */
        unsigned idc = enc_sps_u(r, 8);
        if (r->err) return 0;
        if (idc == 255) { (void)enc_sps_u(r, 16); (void)enc_sps_u(r, 16); }
    }
    if (enc_sps_u1(r)) (void)enc_sps_u1(r);   /* overscan_info_present */
    *sig_pos = r->pos;
    *sig_val = enc_sps_u1(r);
    if (r->err) return 0;
    *patch = (*sig_val == 0);
    if (*sig_val == 1) {
        (void)enc_sps_u(r, 3); (void)enc_sps_u1(r);
        if (enc_sps_u1(r)) {
            (void)enc_sps_u(r, 5); (void)enc_sps_u(r, 5); (void)enc_sps_u(r, 5);
        }
    }
    if (enc_sps_u1(r)) { (void)enc_sps_ue(r); (void)enc_sps_ue(r); if (r->err) return 0; }
    if (enc_sps_u1(r)) {
        (void)enc_sps_u(r, 32); (void)enc_sps_u(r, 32); (void)enc_sps_u1(r);
        if (r->err) return 0;
    }
    unsigned nal_hrd = enc_sps_u1(r), vcl_hrd = enc_sps_u1(r);
    if (r->err) return 0;
    if (nal_hrd || vcl_hrd) return 0;     /* HRD: unsupported, bail */
    (void)enc_sps_u1(r);                  /* pic_struct_present */
    if (enc_sps_u1(r)) {
        (void)enc_sps_u1(r);
        for (int i = 0; i < 6; i++) (void)enc_sps_ue(r);
        if (r->err) return 0;
    }
    *syntax_end = r->pos;
    return 1;
}

/* Emulation-prevent an RBSP byte buffer into out; returns the output length. */
static size_t enc_rbsp_emit(const uint8_t *rbsp, size_t rn, uint8_t *out)
{
    size_t on = 0;
    int zc = 0;
    for (size_t i = 0; i < rn; i++) {
        uint8_t b = rbsp[i];
        if (zc >= 2 && b <= 3) out[on++] = 3;
        out[on++] = b;
        zc = (b == 0) ? zc + 1 : 0;
    }
    return on;
}

/* Patch one SPS payload (bytes after the NAL header). Returns the new length,
 * or 0 to leave it untouched. dst needs room for the (slightly larger) result. */
static size_t enc_patch_sps_payload(const uint8_t *payload, size_t plen,
                                    uint8_t *dst, size_t dcap)
{
    uint8_t bits[ENC_SPS_MAX_BITS];
    size_t nbits = 0, sig_pos = 0, syntax_end = 0;
    int sig_val = 0, patch = 0;
    enc_sps_br r = { .b = bits, .n = 0, .pos = 0, .err = 0 };

    if (!enc_rbsp_to_bits(payload, plen, bits, &nbits)) return 0;
    r.n = nbits;
    if (!enc_parse_sps(&r, &sig_pos, &sig_val, &syntax_end, &patch)) return 0;
    if (!patch) return 0;

    uint8_t nb[ENC_SPS_MAX_BITS];
    size_t nn = 0;
    for (size_t i = 0; i < sig_pos; i++) nb[nn++] = bits[i];
    nb[nn++] = 1;                              /* video_signal_type_present_flag */
    nb[nn++] = 1; nb[nn++] = 0; nb[nn++] = 1;  /* video_format = 5 (unspecified) */
    nb[nn++] = 1;                              /* video_full_range_flag = 1 */
    nb[nn++] = 0;                              /* colour_description_present_flag */
    for (size_t i = sig_pos + 1; i < syntax_end; i++) nb[nn++] = bits[i];
    nb[nn++] = 1;                              /* rbsp_trailing_bits */
    while (nn % 8) nb[nn++] = 0;

    size_t rbn = nn / 8;
    uint8_t rbsp[512];
    if (rbn > sizeof(rbsp)) return 0;
    for (size_t i = 0; i < rbn; i++) {
        uint8_t b = 0;
        for (int bit = 0; bit < 8; bit++) b = (b << 1) | nb[i * 8 + bit];
        rbsp[i] = b;
    }
    if (rbn + rbn / 2 + 4 > dcap) return 0;
    return enc_rbsp_emit(rbsp, rbn, dst);
}

/* Patch every SPS NAL in an assembled packet, in place. Returns the new length;
 * leaves the packet untouched if anything is unparseable or there is no room. */
static uint32_t enc_patch_sps(uint8_t *buf, uint32_t len, uint32_t cap)
{
    uint32_t i = 0;

    while (i + 4 < len) {
        uint32_t nal, next, end;
        int type;

        if (buf[i] || buf[i + 1] || buf[i + 2] != 1) { i++; continue; }
        nal = i + 3;
        type = buf[nal] & 0x1f;
        next = nal + 1;
        while (next + 3 < len &&
               !(buf[next] == 0 && buf[next + 1] == 0 && buf[next + 2] == 1))
            next++;
        end = (next + 3 < len) ? next : len;

        if (type == 7) {
            uint8_t newpay[1024];
            uint32_t oldpl = end - (nal + 1);
            size_t npl = enc_patch_sps_payload(buf + nal + 1, oldpl,
                                               newpay, sizeof(newpay));
            if (npl) {
                /* The patched payload may be shorter or longer than the
                 * original; memmove handles either direction, so move the
                 * tail to its new position unconditionally. */
                int64_t delta = (int64_t)npl - (int64_t)oldpl;
                int64_t new_len = (int64_t)len + delta;
                int64_t new_end = (int64_t)end + delta;

                if (new_len >= 0 && (uint64_t)new_len <= cap) {
                    memmove(buf + new_end, buf + end, len - end);
                    memcpy(buf + nal + 1, newpay, npl);
                    len = (uint32_t)new_len;
                    end = (uint32_t)new_end;
                }
            }
        }
        i = end;
    }
    return len;
}

VAStatus v4l2sl_h264_enc_encode(struct v4l2sl_context *ctx,
                                struct v4l2sl_buffer **buffers, int num_buffers)
{
    struct v4l2sl_driver_data *dd = ctx->driver_data;
    VAEncPictureParameterBufferH264 *pic = NULL;
    VAEncSequenceParameterBufferH264 *seq = NULL;
    uint32_t bitrate = 0, intra_period = 0;
    uint32_t fps_num = 0, fps_den = 0;
    struct v4l2sl_surface *src = ctx->current_surface;
    struct v4l2sl_buffer *coded;
    VACodedBufferSegment *seg;
    const uint8_t *nv12;
    uint32_t src_stride = 0, src_alh = 0;
    struct v4l2_format cfmt, ofmt;
    struct v4l2_requestbuffers req;
    struct v4l2_buffer buf;
    struct v4l2_plane planes[MAX_PLANES];
    void *maps[2][ENC_NBUFS][MAX_PLANES];        /* [queue][index][plane] */
    size_t lens[2][ENC_NBUFS][MAX_PLANES];
    unsigned nplanes_out = 0;
    int fd = -1, i, n_out = 0, n_cap = 0, capplane = -1;
    unsigned w, h, stride, y_size, uv_size;
    VAStatus st = VA_STATUS_ERROR_OPERATION_FAILED;
    int reuse = 0;

    memset(maps, 0, sizeof(maps));
    memset(lens, 0, sizeof(lens));

    for (i = 0; i < num_buffers; i++) {
        VAEncMiscParameterBuffer *m;

        if (!buffers[i] || !buffers[i]->data)
            continue;
        switch (buffers[i]->type) {
        case VAEncPictureParameterBufferType:
            pic = buffers[i]->data;
            break;
        case VAEncSequenceParameterBufferType:
            seq = buffers[i]->data;
            break;
        case VAEncMiscParameterBufferType:
            m = buffers[i]->data;
            if (m->type == VAEncMiscParameterTypeFrameRate) {
                VAEncMiscParameterFrameRate *fr =
                    (VAEncMiscParameterFrameRate *)m->data;

                fps_num = fr->framerate & 0xffff;
                fps_den = (fr->framerate >> 16) & 0xffff;
                if (!fps_num || !fps_den) {
                    fps_num = 0;
                    fps_den = 0;
                }
            }
            if (m->type == VAEncMiscParameterTypeRateControl) {
                VAEncMiscParameterRateControl *rc =
                    (VAEncMiscParameterRateControl *)m->data;

                if (rc->bits_per_second)
                    bitrate = rc->bits_per_second;
            }
            break;
        default:
            break;
        }
    }
    if (!pic || !src) {
        fprintf(stderr,
                "v4l2stateless: h264enc needs pic+surface (pic=%p src=%p "
                "nbuf=%d)\n", (void *)pic, (void *)src, num_buffers);
        return VA_STATUS_ERROR_INVALID_PARAMETER;
    }
    /* Sequence params are optional: a client may send them once, or not at all
     * (ffmpeg sends picture + rate control per frame). The profile comes from
     * the config, the rest has a sane default. */
    /* Remember what the client asked for; it may send it only once, and the
     * controls are re-applied every picture. */
    if (bitrate) {
        ctx->enc_bitrate = bitrate;
    } else if (ctx->enc_bitrate) {
        bitrate = ctx->enc_bitrate;
    } else {
        bitrate = 2000000;
    }
    if (seq && seq->intra_period)
        ctx->enc_gop = seq->intra_period;
    /* Needed by the session-cache check below, not just by setup: reading it
     * there before assignment made the check always fail. */
    intra_period = ctx->enc_gop ? ctx->enc_gop : 30;

    coded = enc_buffer_by_id(ctx, pic->coded_buf);
    if (!coded || !coded->data) {
        fprintf(stderr, "v4l2stateless: h264enc coded_buf %u not found\n",
                pic->coded_buf);
        return VA_STATUS_ERROR_INVALID_BUFFER;
    }
    seg = coded->data;

    nv12 = enc_surface_nv12(src, &src_stride, &src_alh);
    if (!nv12) {
        fprintf(stderr, "v4l2stateless: h264enc: no NV12 source\n");
        return VA_STATUS_ERROR_INVALID_SURFACE;
    }

    w = src->width;
    h = src->height;
    if (!dd->dev_h264_enc[0]) {
        fprintf(stderr, "v4l2stateless: h264enc: no encoder node\n");
        return VA_STATUS_ERROR_OPERATION_FAILED;
    }
    /*
     * V4L2SL_ENC_RESET_EVERY=N restarts the session every N pictures.
     *
     * Kept as an A/B knob, but the default is now 0: with the frame rate
     * reaching the encoder (see enc_apply_controls) its rate control works, and
     * restarting the session throws that state away. Measured on 10 s of
     * 1080p60 at -b:v 6M: one session gives 7749 KiB / 47.4 dB, restarting
     * every 15 pictures gives 2020 KiB / 37.1 dB. Before the frame rate was
     * fixed the ordering was the other way round, because a fresh session
     * started at a lower QP.
     */
    {
        const char *r = getenv("V4L2SL_ENC_RESET_EVERY");
        /* Default 15: measured +6 dB over never, for half a second per 10 s.
         * Set 0 to keep one session (fastest), 1 for one picture per session
         * (best quality, ~2.8x the CPU). */
        int every = (r && r[0]) ? atoi(r) : 0;

        if (every > 0 && ctx->enc.valid && (int)ctx->enc.frames >= every)
            v4l2sl_h264_enc_teardown(ctx);
    }
    {
        struct v4l2sl_enc_session *e = &ctx->enc;
        int cached = e->valid && e->w == w && e->h == h &&
                     e->bitrate == bitrate && e->gop == intra_period &&
                     e->profile == enc_profile((uint32_t)ctx->profile);

        if (cached) {
            reuse = 1;
            fd = e->fd;
            n_out = e->n_out;
            n_cap = e->n_cap;
            nplanes_out = e->planes;
            stride = e->stride;
            y_size = e->y_size;
            uv_size = e->uv_size;
            for (i = 0; i < n_out; i++)
                for (unsigned pl = 0; pl < 4; pl++) {
                    maps[0][i][pl] = e->om[i][pl];
                    lens[0][i][pl] = e->ol[i][pl];
                }
            for (i = 0; i < n_cap; i++) {
                maps[1][i][0] = e->cm[i];
                lens[1][i][0] = e->cl[i];
            }
            goto have_session;
        }
        v4l2sl_h264_enc_teardown(ctx);
        fd = open(dd->dev_h264_enc, O_RDWR | O_CLOEXEC);
        if (fd < 0) {
            fprintf(stderr, "v4l2stateless: h264enc open %s: %s\n",
                    dd->dev_h264_enc, strerror(errno));
            return VA_STATUS_ERROR_OPERATION_FAILED;
        }
    }

    memset(&cfmt, 0, sizeof(cfmt));
    cfmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    cfmt.fmt.pix_mp.width = w;
    cfmt.fmt.pix_mp.height = h;
    cfmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_H264;
    cfmt.fmt.pix_mp.num_planes = 1;
    /* The coded queue needs a proposed size, or the driver keeps zero and vb2
     * refuses REQBUFS (see H264-ENCODE.md). */
    cfmt.fmt.pix_mp.plane_fmt[0].sizeimage = w * h / 2;
    if (enc_xioctl(fd, VIDIOC_S_FMT, &cfmt) < 0) {
        fprintf(stderr, "v4l2stateless: h264enc S_FMT capture: %s\n",
                strerror(errno));
        goto fail;
    }

    memset(&ofmt, 0, sizeof(ofmt));
    ofmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    ofmt.fmt.pix_mp.width = w;
    ofmt.fmt.pix_mp.height = h;
    ofmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12M;
    ofmt.fmt.pix_mp.num_planes = 2;
    if (enc_xioctl(fd, VIDIOC_S_FMT, &ofmt) < 0) {
        fprintf(stderr, "v4l2stateless: h264enc S_FMT output: %s\n",
                strerror(errno));
        goto fail;
    }

    enc_apply_controls(ctx, fd, bitrate, intra_period,
                       enc_profile((uint32_t)ctx->profile),
                       seq ? (int)seq->level_idc : 0, fps_num, fps_den);
    if (getenv("V4L2SL_DEBUG"))
        fprintf(stderr,
                "v4l2stateless: h264enc %ux%u profile=%u bitrate=%u gop=%u "
                "maxqp=40\n", w, h, (unsigned)enc_profile((uint32_t)ctx->profile),
                bitrate, intra_period);

    /* Capture first: it is what the encoder produces into. */
    memset(&req, 0, sizeof(req));
    req.count = ENC_NBUFS;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_MMAP;
    if (enc_xioctl(fd, VIDIOC_REQBUFS, &req) < 0) {
        fprintf(stderr, "v4l2stateless: h264enc REQBUFS cap: %s\n",
                strerror(errno));
        goto fail;
    }
    /* req.count is the driver's, not ours: clamp before it indexes the
     * ENC_NBUFS-sized mapping tables. */
    n_cap = (int)req.count > ENC_NBUFS ? ENC_NBUFS : (int)req.count;

    req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    if (enc_xioctl(fd, VIDIOC_REQBUFS, &req) < 0) {
        fprintf(stderr, "v4l2stateless: h264enc REQBUFS out: %s\n",
                strerror(errno));
        goto fail;
    }
    n_out = (int)req.count > ENC_NBUFS ? ENC_NBUFS : (int)req.count;

    /* Re-read: the driver finalises plane count/sizes once both formats are
     * known, and queueing with the pre-negotiation lengths is EINVAL. */
    enc_xioctl(fd, VIDIOC_G_FMT, &ofmt);
    nplanes_out = ofmt.fmt.pix_mp.num_planes ? ofmt.fmt.pix_mp.num_planes : 2;
    stride = ofmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    y_size = ofmt.fmt.pix_mp.plane_fmt[0].sizeimage;
    uv_size = ofmt.fmt.pix_mp.plane_fmt[1].sizeimage;

    for (i = 0; i < n_out; i++) {
        memset(&buf, 0, sizeof(buf));
        memset(planes, 0, sizeof(planes));
        buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = (unsigned)i;
        buf.length = nplanes_out;
        buf.m.planes = planes;
        if (enc_xioctl(fd, VIDIOC_QUERYBUF, &buf) < 0)
            goto fail;
        for (unsigned pl = 0; pl < nplanes_out; pl++) {
            lens[0][i][pl] = planes[pl].length;
            maps[0][i][pl] = mmap(NULL, planes[pl].length,
                                  PROT_READ | PROT_WRITE, MAP_SHARED, fd,
                                  planes[pl].m.mem_offset);
            if (maps[0][i][pl] == MAP_FAILED)
                goto fail;
        }
    }
    for (i = 0; i < n_cap; i++) {
        memset(&buf, 0, sizeof(buf));
        memset(planes, 0, sizeof(planes));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = (unsigned)i;
        buf.length = 1;
        buf.m.planes = planes;
        if (enc_xioctl(fd, VIDIOC_QUERYBUF, &buf) < 0)
            goto fail;
        lens[1][i][0] = planes[0].length;
        maps[1][i][0] = mmap(NULL, planes[0].length, PROT_READ | PROT_WRITE,
                             MAP_SHARED, fd, planes[0].m.mem_offset);
        if (maps[1][i][0] == MAP_FAILED)
            goto fail;
    }

    /* Persist: the formats, mappings and fd live as long as the context. */
    {
        struct v4l2sl_enc_session *e = &ctx->enc;

        e->fd = fd;
        e->w = w;
        e->h = h;
        e->planes = nplanes_out;
        e->stride = stride;
        e->y_size = y_size;
        e->uv_size = uv_size;
        e->bitrate = bitrate;
        e->gop = intra_period;
        e->profile = enc_profile((uint32_t)ctx->profile);
        e->n_out = n_out;
        e->n_cap = n_cap;
        for (i = 0; i < n_out; i++)
            for (unsigned pl = 0; pl < 4; pl++) {
                e->om[i][pl] = maps[0][i][pl];
                e->ol[i][pl] = lens[0][i][pl];
            }
        for (i = 0; i < n_cap; i++) {
            e->cm[i] = maps[1][i][0];
            e->cl[i] = lens[1][i][0];
        }
        e->valid = 1;
        e->frames = 0;
    }

have_session:
    enc_apply_controls(ctx, fd, bitrate, intra_period,
                       enc_profile((uint32_t)ctx->profile),
                       seq ? (int)seq->level_idc : 0, fps_num, fps_den);

    /* Fill the source frame. */
    {
        uint8_t *dst = maps[0][0][0];
        uint8_t *dst_uv = nplanes_out > 1 ? maps[0][0][1] : NULL;

        for (unsigned y = 0; y < h; y++)
            memcpy(dst + (size_t)y * stride, nv12 + (size_t)y * src_stride,
                   w);
        if (dst_uv)
            for (unsigned y = 0; y < h / 2; y++)
                memcpy(dst_uv + (size_t)y * stride,
                       nv12 + (size_t)src_stride * src_alh +
                           (size_t)y * src_stride, w);
        else
            for (unsigned y = 0; y < h / 2; y++)
                memcpy(dst + (size_t)(h + y) * stride,
                       nv12 + (size_t)src_stride * src_alh +
                           (size_t)y * src_stride, w);
    }

    /* Fresh session: queue every coded buffer, then start streaming. A reused
     * session is already streaming and its coded buffers are all queued (each
     * one is handed back as soon as its bytes are copied out, below). */
    if (!reuse)
    for (i = 0; i < n_cap; i++) {
        memset(&buf, 0, sizeof(buf));
        memset(planes, 0, sizeof(planes));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = (unsigned)i;
        buf.length = 1;
        buf.m.planes = planes;
        planes[0].bytesused = (unsigned)lens[1][i][0];
        planes[0].length = (unsigned)lens[1][i][0];
        if (enc_xioctl(fd, VIDIOC_QBUF, &buf) < 0)
            goto fail;
    }
    if (!reuse) {
        enum v4l2_buf_type t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

        if (enc_xioctl(fd, VIDIOC_STREAMON, &t) < 0)
            goto fail;
        t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        if (enc_xioctl(fd, VIDIOC_STREAMON, &t) < 0)
            goto fail;
    }

    memset(&buf, 0, sizeof(buf));
    memset(planes, 0, sizeof(planes));
    buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = 0;
    buf.length = nplanes_out;
    buf.m.planes = planes;
    planes[0].bytesused = y_size;
    planes[0].length = (unsigned)lens[0][0][0];
    if (nplanes_out > 1) {
        planes[1].bytesused = uv_size;
        planes[1].length = (unsigned)lens[0][0][1];
    }
    if (enc_xioctl(fd, VIDIOC_QBUF, &buf) < 0) {
        fprintf(stderr, "v4l2stateless: h264enc QBUF source: %s\n",
                strerror(errno));
        goto fail;
    }

    {
        struct pollfd pfd = { .fd = fd, .events = POLLIN };

        if (v4l2sl_poll_intr(&pfd, 1, 1000) <= 0) {
            fprintf(stderr, "v4l2stateless: h264enc timeout\n");
            goto fail;
        }
    }

    {
        uint32_t cap = coded->size;
        uint32_t total = 0;
        int tries, got_slice = 0;

        if (sizeof(*seg) < cap)
            cap -= (uint32_t)sizeof(*seg);
        for (tries = 0; tries < 8; tries++) {
            struct pollfd pfd = { .fd = fd, .events = POLLIN };
            int used;

            if (v4l2sl_poll_intr(&pfd, 1, 1000) <= 0) {
                fprintf(stderr, "v4l2stateless: h264enc timeout\n");
                break;
            }
            memset(&buf, 0, sizeof(buf));
            memset(planes, 0, sizeof(planes));
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.length = 1;
            buf.m.planes = planes;
            if (enc_xioctl(fd, VIDIOC_DQBUF, &buf) < 0) {
                fprintf(stderr, "v4l2stateless: h264enc DQBUF: %s\n",
                        strerror(errno));
                break;
            }
            capplane = (int)buf.index;
            used = (int)planes[0].bytesused;
            if (v4l2sl_debug)
                fprintf(stderr, "v4l2stateless: h264enc cap idx=%d used=%d\n",
                        capplane, used);
            if (used > 0) {
                uint32_t room = cap - total;
                uint32_t n = (uint32_t)used < room ? (uint32_t)used : room;

                memcpy(seg->buf + total, maps[1][capplane][0], n);
                total += n;
            }
            got_slice = used > 0 && enc_has_slice(maps[1][capplane][0], used);
            /* The bytes are copied out, so the buffer goes straight back to
             * the encoder. Without this a reused session runs dry, or QBUFs a
             * buffer that is still queued (vb2: EINVAL). If it held only the
             * parameter sets, the slice follows in a second buffer. */
            memset(&buf, 0, sizeof(buf));
            memset(planes, 0, sizeof(planes));
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = (unsigned)capplane;
            buf.length = 1;
            buf.m.planes = planes;
            planes[0].bytesused = (unsigned)lens[1][capplane][0];
            planes[0].length = (unsigned)lens[1][capplane][0];
            if (enc_xioctl(fd, VIDIOC_QBUF, &buf) < 0)
                goto fail;
            if (got_slice)
                break;
        }
        if (!total)
            goto fail;
        /* The firmware's CBR filler is not spec-conformant (see
         * enc_strip_filler); drop it before anything else looks at the
         * packet, so the SPS cache below never sees it either. */
        total = enc_strip_filler(seg->buf, total);
        if (!total)
            goto fail;
        /* Signal full range in the SPS so clients do not crush the shadows of a
         * full-range source (enc_patch_sps). This runs before
         * the parameter-set cache below, so the cached SPS is patched too and
         * every IDR carries the corrected VUI. */
        total = enc_patch_sps(seg->buf, total, cap);
        /* Re-emit the parameter sets before every IDR. Without this only the
         * first frame of a session carries SPS/PPS, so anything that starts
         * decoding at a later IDR - a reconnecting streaming client - cannot
         * initialise. Nothing here changes the picture; it is a few dozen
         * bytes per keyframe. */
        {
            struct v4l2sl_enc_session *e = &ctx->enc;
            int first = enc_first_nal_type(seg->buf, total);
            int slice = enc_scan_nals(seg->buf, total, NULL, NULL, 0);

            if (!e->hdr_len) {
                size_t hl = 0;

                (void)enc_scan_nals(seg->buf, total, e->hdr, &hl,
                                    sizeof(e->hdr));
                e->hdr_len = hl;
            } else if (slice == 5 && first != 7 && first != 8 &&
                       total + e->hdr_len <= cap) {
                memmove(seg->buf + e->hdr_len, seg->buf, total);
                memcpy(seg->buf, e->hdr, e->hdr_len);
                total += (uint32_t)e->hdr_len;
            }
        }
        seg->size = total;
        seg->bit_offset = 0;
        seg->status = 0;
        seg->next = NULL;
        ctx->enc.frames++;
    }

    /* Take the source frame back: it is DONE once the encoder consumed it, and
     * QBUF on a buffer never dequeued is EINVAL, so a persistent session could
     * not queue its next picture without this. */
    memset(&buf, 0, sizeof(buf));
    memset(planes, 0, sizeof(planes));
    buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.length = nplanes_out;
    buf.m.planes = planes;
    if (enc_xioctl(fd, VIDIOC_DQBUF, &buf) < 0) {
        fprintf(stderr, "v4l2stateless: h264enc DQBUF source: %s\n",
                strerror(errno));
        goto fail;
    }
    return VA_STATUS_SUCCESS;

fail:
    /* Any failure can leave buffers in a state the next picture does not
     * expect: drop the session so it rebuilds from a clean device instead of
     * failing the same way for ever. */
    if (ctx->enc.valid)
        v4l2sl_h264_enc_teardown(ctx);
    else
        enc_discard_setup(fd, maps, lens, n_out, n_cap);
    return st;
}
