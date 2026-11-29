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
 * memfd mapping when the surface is bound to V4L2, else the CPU buffer. */
static const uint8_t *enc_surface_nv12(struct v4l2sl_surface *s,
                                       uint32_t *stride, uint32_t *alh)
{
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

VAStatus v4l2sl_h264_enc_encode(struct v4l2sl_context *ctx,
                                struct v4l2sl_buffer **buffers, int num_buffers)
{
    struct v4l2sl_driver_data *dd = ctx->driver_data;
    VAEncPictureParameterBufferH264 *pic = NULL;
    VAEncSequenceParameterBufferH264 *seq = NULL;
    uint32_t bitrate = 0, intra_period = 0;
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
    {
        struct v4l2sl_enc_session *e = &ctx->enc;
        int cached = e->valid && e->w == w && e->h == h &&
                     e->bitrate == bitrate && e->gop == intra_period &&
                     e->profile == enc_profile((uint32_t)ctx->profile);

        if (cached) {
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
        goto out;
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
        goto out;
    }

    /* The sequence buffer carries no profile idc; the profile lives in the
     * config (VAProfileH264*), which is what the client asked for. */
    enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
             (int)enc_profile((uint32_t)ctx->profile));
    /* Frame-level rate control has to be switched on explicitly: without it
     * the encoder keeps its default QP and the bitrate request quietly does
     * nothing (blocky output however much bandwidth the caller asks for). */
    enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 1);
    enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
             V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
    if (bitrate)
        enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_BITRATE, (int)bitrate);
    /* Bound the worst case: the driver default max QP is permissive enough to
     * produce visible blocking on motion at a sane bitrate. */
    enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_MAX_QP, 40);
    intra_period = ctx->enc_gop ? ctx->enc_gop : 30;
    enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_GOP_SIZE, (int)intra_period);
    enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, (int)intra_period);
    if (seq && seq->level_idc)
        enc_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
                 (int)enc_level(seq->level_idc));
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
        goto out;
    }
    n_cap = (int)req.count;

    req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    if (enc_xioctl(fd, VIDIOC_REQBUFS, &req) < 0) {
        fprintf(stderr, "v4l2stateless: h264enc REQBUFS out: %s\n",
                strerror(errno));
        goto out;
    }
    n_out = (int)req.count;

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
            goto out;
        for (unsigned pl = 0; pl < nplanes_out; pl++) {
            lens[0][i][pl] = planes[pl].length;
            maps[0][i][pl] = mmap(NULL, planes[pl].length,
                                  PROT_READ | PROT_WRITE, MAP_SHARED, fd,
                                  planes[pl].m.mem_offset);
            if (maps[0][i][pl] == MAP_FAILED)
                goto out;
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
            goto out;
        lens[1][i][0] = planes[0].length;
        maps[1][i][0] = mmap(NULL, planes[0].length, PROT_READ | PROT_WRITE,
                             MAP_SHARED, fd, planes[0].m.mem_offset);
        if (maps[1][i][0] == MAP_FAILED)
            goto out;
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
    }

have_session:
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

    /* Queue capture buffers before STREAMON, then the source frame. */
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
            goto out;
    }
    {
        enum v4l2_buf_type t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

        if (enc_xioctl(fd, VIDIOC_STREAMON, &t) < 0)
            goto out;
        t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        if (enc_xioctl(fd, VIDIOC_STREAMON, &t) < 0)
            goto out;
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
        goto streamoff;
    }

    {
        struct pollfd pfd = { .fd = fd, .events = POLLIN };

        if (poll(&pfd, 1, 1000) <= 0) {
            fprintf(stderr, "v4l2stateless: h264enc timeout\n");
            goto streamoff;
        }
    }

    {
        uint32_t cap = coded->size;
        uint32_t total = 0;
        int tries;

        if (sizeof(*seg) < cap)
            cap -= (uint32_t)sizeof(*seg);
        for (tries = 0; tries < 8; tries++) {
            struct pollfd pfd = { .fd = fd, .events = POLLIN };
            int used;

            if (poll(&pfd, 1, 1000) <= 0) {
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
            if (used > 0) {
                uint32_t room = cap - total;
                uint32_t n = (uint32_t)used < room ? (uint32_t)used : room;

                memcpy(seg->buf + total, maps[1][capplane][0], n);
                total += n;
            }
            if (used > 0 && enc_has_slice(maps[1][capplane][0], used))
                break;
            /* Parameter sets only: give the buffer back and wait for the
             * slice, which the encoder emits into a second buffer. */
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
                break;
        }
        seg->size = total;
        seg->bit_offset = 0;
        seg->status = 0;
        seg->next = NULL;
        st = total ? VA_STATUS_SUCCESS : VA_STATUS_ERROR_OPERATION_FAILED;
    }

streamoff:
out:
    return st;
}
