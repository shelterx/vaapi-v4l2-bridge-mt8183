// SPDX-License-Identifier: MIT
/*
 * v4l2_venc_stdin — encode a raw NV12 stream piped on stdin through the
 * MediaTek m2m encoder, with no libva and no VA-API layer involved.
 *
 * Exists to answer one question: how much does the bridge's VA front end cost
 * compared with driving the same device with the same parameters? Same
 * firmware, same controls, minimal glue.
 *
 * usage: ffmpeg -i clip.mp4 -pix_fmt nv12 -f rawvideo - \
 *          | v4l2_venc_stdin W H FPS BITRATE GOP > out.h264
 */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/videodev2.h>

#define NBUFS 2
#define MAX_PLANES 2

static void *out_map[NBUFS][MAX_PLANES];
static size_t out_len[NBUFS][MAX_PLANES];
static void *cap_map[NBUFS];
static size_t cap_len[NBUFS];

static int xioc(int fd, unsigned long req, void *arg)
{
    int r;

    do {
        r = ioctl(fd, req, arg);
    } while (r == -1 && errno == EINTR);
    return r;
}

static int has_fmt(int fd, enum v4l2_buf_type type, uint32_t fourcc)
{
    struct v4l2_fmtdesc f = { .type = type };

    for (f.index = 0; xioc(fd, VIDIOC_ENUM_FMT, &f) == 0; f.index++)
        if (f.pixelformat == fourcc)
            return 1;
    return 0;
}

static int find_encoder(void)
{
    for (int n = 0; n < 16; n++) {
        char path[32];
        struct v4l2_capability cap;
        int fd;

        snprintf(path, sizeof(path), "/dev/video%d", n);
        fd = open(path, O_RDWR | O_CLOEXEC);
        if (fd < 0)
            continue;
        if (xioc(fd, VIDIOC_QUERYCAP, &cap) == 0 &&
            (cap.capabilities & V4L2_CAP_VIDEO_M2M_MPLANE) &&
            has_fmt(fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
                    V4L2_PIX_FMT_H264) &&
            has_fmt(fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
                    V4L2_PIX_FMT_NV12M)) {
            fprintf(stderr, "encoder: %s (%s)\n", path, cap.driver);
            return fd;
        }
        close(fd);
    }
    return -1;
}

static int ctrl(int fd, unsigned id, int val)
{
    struct v4l2_control c = { .id = id, .value = val };

    if (xioc(fd, VIDIOC_S_CTRL, &c) < 0) {
        fprintf(stderr, "ctrl 0x%x=%d: %s\n", id, val, strerror(errno));
        return -1;
    }
    return 0;
}

int main(int argc, char **argv)
{
    unsigned w = argc > 1 ? (unsigned)atoi(argv[1]) : 1920;
    unsigned h = argc > 2 ? (unsigned)atoi(argv[2]) : 1080;
    unsigned fps = argc > 3 ? (unsigned)atoi(argv[3]) : 60;
    unsigned bitrate = argc > 4 ? (unsigned)atoi(argv[4]) : 6000000;
    unsigned gop = argc > 5 ? (unsigned)atoi(argv[5]) : 60;
    struct v4l2_format cfmt = { 0 }, ofmt = { 0 };
    struct v4l2_requestbuffers req = { 0 };
    struct v4l2_buffer buf;
    struct v4l2_plane planes[8];
    struct v4l2_streamparm parm = { 0 };
    uint8_t *frame;
    size_t frame_len = (size_t)w * h * 3 / 2;
    unsigned stride, y_size, uv_size, nplanes;
    int fd, n_out, n_cap, frames = 0;

    fd = find_encoder();
    if (fd < 0) {
        fprintf(stderr, "no H.264 m2m encoder\n");
        return 1;
    }

    cfmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    cfmt.fmt.pix_mp.width = w;
    cfmt.fmt.pix_mp.height = h;
    cfmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_H264;
    cfmt.fmt.pix_mp.num_planes = 1;
    cfmt.fmt.pix_mp.plane_fmt[0].sizeimage = w * h / 2;
    if (xioc(fd, VIDIOC_S_FMT, &cfmt) < 0) {
        fprintf(stderr, "S_FMT capture: %s\n", strerror(errno));
        return 1;
    }
    ofmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    ofmt.fmt.pix_mp.width = w;
    ofmt.fmt.pix_mp.height = h;
    ofmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12M;
    ofmt.fmt.pix_mp.num_planes = 2;
    if (xioc(fd, VIDIOC_S_FMT, &ofmt) < 0) {
        fprintf(stderr, "S_FMT output: %s\n", strerror(errno));
        return 1;
    }

    ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_PROFILE, V4L2_MPEG_VIDEO_H264_PROFILE_HIGH);
    ctrl(fd, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 1);
    ctrl(fd, V4L2_CID_MPEG_VIDEO_BITRATE_MODE, V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
    ctrl(fd, V4L2_CID_MPEG_VIDEO_BITRATE, (int)bitrate);
    ctrl(fd, V4L2_CID_MPEG_VIDEO_GOP_SIZE, (int)gop);
    ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, (int)gop);
    ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_MAX_QP, 40);
    ctrl(fd, V4L2_CID_MPEG_VIDEO_HEADER_MODE,
         V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);

    /* Frame rate, the same way any V4L2 client sets it. */
    parm.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    parm.parm.output.timeperframe.numerator = 1;
    parm.parm.output.timeperframe.denominator = fps;
    (void)xioc(fd, VIDIOC_S_PARM, &parm);

    req.count = NBUFS;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioc(fd, VIDIOC_REQBUFS, &req) < 0) {
        fprintf(stderr, "REQBUFS cap: %s\n", strerror(errno));
        return 1;
    }
    n_cap = (int)req.count;
    req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    if (xioc(fd, VIDIOC_REQBUFS, &req) < 0) {
        fprintf(stderr, "REQBUFS out: %s\n", strerror(errno));
        return 1;
    }
    n_out = (int)req.count;

    xioc(fd, VIDIOC_G_FMT, &ofmt);
    nplanes = ofmt.fmt.pix_mp.num_planes ? ofmt.fmt.pix_mp.num_planes : 2;
    stride = ofmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    y_size = ofmt.fmt.pix_mp.plane_fmt[0].sizeimage;
    uv_size = ofmt.fmt.pix_mp.plane_fmt[1].sizeimage;

    for (int i = 0; i < n_out; i++) {
        memset(&buf, 0, sizeof(buf));
        memset(planes, 0, sizeof(planes));
        buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = (unsigned)i;
        buf.length = nplanes;
        buf.m.planes = planes;
        if (xioc(fd, VIDIOC_QUERYBUF, &buf) < 0)
            return 1;
        for (unsigned pl = 0; pl < nplanes; pl++) {
            out_len[i][pl] = planes[pl].length;
            out_map[i][pl] = mmap(NULL, planes[pl].length,
                                  PROT_READ | PROT_WRITE, MAP_SHARED, fd,
                                  planes[pl].m.mem_offset);
            if (out_map[i][pl] == MAP_FAILED)
                return 1;
        }
    }
    for (int i = 0; i < n_cap; i++) {
        memset(&buf, 0, sizeof(buf));
        memset(planes, 0, sizeof(planes));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = (unsigned)i;
        buf.length = 1;
        buf.m.planes = planes;
        if (xioc(fd, VIDIOC_QUERYBUF, &buf) < 0)
            return 1;
        cap_len[i] = planes[0].length;
        cap_map[i] = mmap(NULL, planes[0].length, PROT_READ | PROT_WRITE,
                          MAP_SHARED, fd, planes[0].m.mem_offset);
        if (cap_map[i] == MAP_FAILED)
            return 1;
    }

    for (int i = 0; i < n_cap; i++) {
        memset(&buf, 0, sizeof(buf));
        memset(planes, 0, sizeof(planes));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = (unsigned)i;
        buf.length = 1;
        buf.m.planes = planes;
        planes[0].bytesused = (unsigned)cap_len[i];
        planes[0].length = (unsigned)cap_len[i];
        if (xioc(fd, VIDIOC_QBUF, &buf) < 0)
            return 1;
    }
    {
        enum v4l2_buf_type t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

        if (xioc(fd, VIDIOC_STREAMON, &t) < 0)
            return 1;
        t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        if (xioc(fd, VIDIOC_STREAMON, &t) < 0)
            return 1;
    }

    frame = malloc(frame_len);
    if (!frame)
        return 1;

    while (fread(frame, 1, frame_len, stdin) == frame_len) {
        int slot = frames % n_out;
        uint8_t *dst = out_map[slot][0];
        uint8_t *dst_uv = nplanes > 1 ? out_map[slot][1] : NULL;

        for (unsigned y = 0; y < h; y++)
            memcpy(dst + (size_t)y * stride, frame + (size_t)y * w, w);
        if (dst_uv) {
            for (unsigned y = 0; y < h / 2; y++)
                memcpy(dst_uv + (size_t)y * stride,
                       frame + (size_t)w * h + (size_t)y * w, w);
        } else {
            for (unsigned y = 0; y < h / 2; y++)
                memcpy(dst + (size_t)(h + y) * stride,
                       frame + (size_t)w * h + (size_t)y * w, w);
        }

        memset(&buf, 0, sizeof(buf));
        memset(planes, 0, sizeof(planes));
        buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = (unsigned)slot;
        buf.length = nplanes;
        buf.m.planes = planes;
        planes[0].bytesused = y_size;
        planes[0].length = (unsigned)out_len[slot][0];
        if (nplanes > 1) {
            planes[1].bytesused = uv_size;
            planes[1].length = (unsigned)out_len[slot][1];
        }
        if (xioc(fd, VIDIOC_QBUF, &buf) < 0) {
            fprintf(stderr, "QBUF source: %s\n", strerror(errno));
            break;
        }

        {
            struct pollfd pfd = { .fd = fd, .events = POLLIN };
            unsigned idx, used;
            uint32_t flags;

            if (poll(&pfd, 1, 2000) <= 0) {
                fprintf(stderr, "timeout\n");
                break;
            }
            memset(&buf, 0, sizeof(buf));
            memset(planes, 0, sizeof(planes));
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.length = 1;
            buf.m.planes = planes;
            if (xioc(fd, VIDIOC_DQBUF, &buf) < 0) {
                fprintf(stderr, "DQBUF capture: %s\n", strerror(errno));
                break;
            }
            idx = buf.index;
            used = planes[0].bytesused;
            flags = buf.flags;
            (void)flags;
            if (used)
                fwrite(cap_map[idx], 1, used, stdout);

            memset(&buf, 0, sizeof(buf));
            memset(planes, 0, sizeof(planes));
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = idx;
            buf.length = 1;
            buf.m.planes = planes;
            planes[0].bytesused = (unsigned)cap_len[idx];
            planes[0].length = (unsigned)cap_len[idx];
            xioc(fd, VIDIOC_QBUF, &buf);
        }
        {
            /* Give the source buffer back once the encoder is done with it. */
            memset(&buf, 0, sizeof(buf));
            memset(planes, 0, sizeof(planes));
            buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.length = nplanes;
            buf.m.planes = planes;
            xioc(fd, VIDIOC_DQBUF, &buf);
        }
        frames++;
    }

    fprintf(stderr, "encoded %d frames\n", frames);
    fflush(stdout);
    free(frame);
    close(fd);
    return frames ? 0 : 1;
}
