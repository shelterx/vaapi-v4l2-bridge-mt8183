// SPDX-License-Identifier: MIT
/*
 * v4l2_venc_probe — is the hardware H.264 encoder usable, and what does it
 * need? A stateful m2m encoder takes raw NV12 on OUTPUT and returns a
 * bitstream on CAPTURE, which is the mirror image of the stateless decoders
 * the bridge already drives.
 *
 * The node number moves between boots, so the encoder is identified by
 * capability: an M2M_MPLANE device whose CAPTURE side enumerates a coded
 * format (H.264) and whose OUTPUT side enumerates raw frames.
 *
 * usage: v4l2_venc_probe [width height frames out.h264]
 */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/videodev2.h>

static int xioctl(int fd, unsigned long req, void *arg)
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

    for (f.index = 0; xioctl(fd, VIDIOC_ENUM_FMT, &f) == 0; f.index++)
        if (f.pixelformat == fourcc)
            return 1;
    return 0;
}

/* 1 if this node is a stateful H.264 encoder. */
static int is_h264_encoder(int fd, char *driver_out, size_t len)
{
    struct v4l2_capability cap;

    if (xioctl(fd, VIDIOC_QUERYCAP, &cap) < 0)
        return 0;
    if (!(cap.capabilities & V4L2_CAP_VIDEO_M2M_MPLANE))
        return 0;
    if (!has_fmt(fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, V4L2_PIX_FMT_H264))
        return 0;
    /* MTK encoders are mplane-only: they enumerate NV12M, never NV12. */
    if (!has_fmt(fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, V4L2_PIX_FMT_NV12M))
        return 0;
    snprintf(driver_out, len, "%s", (const char *)cap.driver);
    return 1;
}

static int find_encoder(char *path, size_t len, char *driver, size_t dlen)
{
    for (int n = 0; n < 16; n++) {
        char p[32];
        int fd;

        snprintf(p, sizeof(p), "/dev/video%d", n);
        fd = open(p, O_RDWR | O_NONBLOCK);
        if (fd < 0)
            continue;
        if (is_h264_encoder(fd, driver, dlen)) {
            snprintf(path, len, "%s", p);
            return fd;
        }
        close(fd);
    }
    return -1;
}

static int s_fmt(int fd, enum v4l2_buf_type type, uint32_t fourcc,
                 unsigned w, unsigned h, unsigned planes, unsigned sizeimage,
                 struct v4l2_format *out)
{
    struct v4l2_format f = { 0 };

    f.type = type;
    f.fmt.pix_mp.width = w;
    f.fmt.pix_mp.height = h;
    f.fmt.pix_mp.pixelformat = fourcc;
    f.fmt.pix_mp.field = V4L2_FIELD_NONE;
    f.fmt.pix_mp.num_planes = planes;
    /* A coded queue needs a proposed size: the driver keeps zero and vb2 then
     * refuses REQBUFS on a zero-length plane (this is what v4l2-ctl passes). */
    for (unsigned i = 0; i < planes; i++)
        f.fmt.pix_mp.plane_fmt[i].sizeimage = sizeimage;
    if (xioctl(fd, VIDIOC_S_FMT, &f) < 0) {
        fprintf(stderr, "S_FMT %.4s failed: %s\n", (char *)&fourcc,
                strerror(errno));
        return -1;
    }
    if (out)
        *out = f;
    printf("  %s %.4s -> %ux%u stride=%u sizeimage=%u planes=%u\n",
           type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE ? "output " : "capture",
           (char *)&fourcc, f.fmt.pix_mp.width, f.fmt.pix_mp.height,
           f.fmt.pix_mp.plane_fmt[0].bytesperline,
           f.fmt.pix_mp.plane_fmt[0].sizeimage, f.fmt.pix_mp.num_planes);
    return 0;
}

static int set_ctrl(int fd, unsigned id, int val)
{
    struct v4l2_control c = { .id = id, .value = val };

    if (xioctl(fd, VIDIOC_S_CTRL, &c) < 0) {
        printf("  ctrl 0x%x = %d not accepted: %s\n", id, val,
               strerror(errno));
        return -1;
    }
    return 0;
}

#define MAX_PLANES 2
static void *bufs[2][4][MAX_PLANES];   /* [queue][index][plane] */
static size_t buf_lens[2][4][MAX_PLANES];

static int reqbufs_and_map(int fd, enum v4l2_buf_type type, int idx, int count,
                           unsigned planes_n)
{
    struct v4l2_requestbuffers rb = { 0 };

    rb.count = count;
    rb.type = type;
    rb.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd, VIDIOC_REQBUFS, &rb) < 0) {
        fprintf(stderr, "REQBUFS %.4s failed: %s\n",
                type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE ? "out" : "cap",
                strerror(errno));
        return -1;
    }
    printf("  %s queue: %u buffers\n",
           idx == 0 ? "output" : "capture", rb.count);
    for (unsigned i = 0; i < rb.count; i++) {
        struct v4l2_buffer b = { 0 };
        struct v4l2_plane planes[VIDEO_MAX_PLANES] = { { 0 } };

        b.type = type;
        b.memory = V4L2_MEMORY_MMAP;
        b.index = i;
        b.length = planes_n;
        b.m.planes = planes;
        if (xioctl(fd, VIDIOC_QUERYBUF, &b) < 0) {
            fprintf(stderr, "QUERYBUF failed: %s\n", strerror(errno));
            return -1;
        }
        for (unsigned pl = 0; pl < b.length && pl < MAX_PLANES; pl++) {
            buf_lens[idx][i][pl] = planes[pl].length;
            bufs[idx][i][pl] = mmap(NULL, planes[pl].length,
                                    PROT_READ | PROT_WRITE, MAP_SHARED, fd,
                                    planes[pl].m.mem_offset);
            if (bufs[idx][i][pl] == MAP_FAILED) {
                fprintf(stderr, "mmap plane %u failed: %s\n", pl,
                        strerror(errno));
                return -1;
            }
        }
    }
    return (int)rb.count;
}

static int qbuf(int fd, int q, unsigned index, unsigned used0,
                unsigned used1)
{
    struct v4l2_buffer b = { 0 };
    struct v4l2_plane planes[VIDEO_MAX_PLANES] = { { 0 } };

    b.type = q ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
               : V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    b.memory = V4L2_MEMORY_MMAP;
    b.index = index;
    b.m.planes = planes;
    b.length = used1 ? 2 : 1;
    /* length is the mapped buffer's, bytesused what we actually filled:
     * bytesused > length is EINVAL, which is what sizeimage used to give. */
    planes[0].bytesused = used0 ? used0 : (unsigned)buf_lens[q][index][0];
    planes[0].length = (unsigned)buf_lens[q][index][0];
    if (used1) {
        planes[1].bytesused = used1;
        planes[1].length = (unsigned)buf_lens[q][index][1];
    }
    if (xioctl(fd, VIDIOC_QBUF, &b) < 0) {
        fprintf(stderr, "QBUF %.4s[%u] failed: %s\n",
                q ? "cap" : "out", index, strerror(errno));
        return -1;
    }
    return 0;
}

static int dqbuf(int fd, enum v4l2_buf_type type, unsigned planes_n,
                 unsigned *index, unsigned *bytesused, uint32_t *flags)
{
    struct v4l2_buffer b = { 0 };
    struct v4l2_plane planes[VIDEO_MAX_PLANES] = { { 0 } };

    b.type = type;
    b.memory = V4L2_MEMORY_MMAP;
    b.length = planes_n;
    b.m.planes = planes;
    if (xioctl(fd, VIDIOC_DQBUF, &b) < 0)
        return -1;
    *index = b.index;
    *bytesused = planes[0].bytesused;
    *flags = b.flags;
    return 0;
}

static int stream(int fd, enum v4l2_buf_type type, int on)
{
    if (xioctl(fd, on ? VIDIOC_STREAMON : VIDIOC_STREAMOFF, &type) < 0) {
        fprintf(stderr, "STREAM%s %.4s failed: %s\n", on ? "ON" : "OFF",
                type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE ? "out" : "cap",
                strerror(errno));
        return -1;
    }
    return 0;
}

/* Flat NV12 gradient so the encoder has something with detail to code. */
static void fill_nv12(uint8_t *y_plane, uint8_t *uv_plane, unsigned w,
                      unsigned h, unsigned stride, int frame)
{
    for (unsigned y = 0; y < h; y++) {
        uint8_t *row = y_plane + (size_t)y * stride;

        for (unsigned x = 0; x < w; x++)
            row[x] = (uint8_t)(x + y + frame * 7);
    }
    for (unsigned y = 0; y < h / 2; y++)
        for (unsigned x = 0; x < w; x += 2) {
            uv_plane[(size_t)y * stride + x] = 128;
            uv_plane[(size_t)y * stride + x + 1] = 64;
        }
}

int main(int argc, char **argv)
{
    unsigned w = argc > 1 ? (unsigned)atoi(argv[1]) : 1280;
    unsigned h = argc > 2 ? (unsigned)atoi(argv[2]) : 720;
    int frames = argc > 3 ? atoi(argv[3]) : 3;
    const char *out = argc > 4 ? argv[4] : "/tmp/venc.h264";
    char path[64] = { 0 }, driver[64] = { 0 };
    struct v4l2_format fout = { 0 }, fcap = { 0 };
    int fd, nout, ncap;
    FILE *fp;
    size_t written = 0;

    fd = find_encoder(path, sizeof(path), driver, sizeof(driver));
    if (fd < 0) {
        fprintf(stderr, "no H.264 m2m encoder found (no coded CAPTURE + raw "
                        "OUTPUT node)\n");
        return 1;
    }
    printf("encoder: %s (%s)\n", path, driver);

    /* The scan opens nodes O_NONBLOCK; the encoder wants blocking I/O for
     * REQBUFS/STREAMON (v4l2-ctl opens blocking and its sequence works). */
    {
        int fl = fcntl(fd, F_GETFL, 0);

        if (fl >= 0)
            fcntl(fd, F_SETFL, fl & ~O_NONBLOCK);
    }

    printf("controls:\n");
    set_ctrl(fd, V4L2_CID_MPEG_VIDEO_BITRATE, 2000000);
    set_ctrl(fd, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
             V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
    set_ctrl(fd, V4L2_CID_MPEG_VIDEO_GOP_SIZE, 30);
    set_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
             V4L2_MPEG_VIDEO_H264_PROFILE_MAIN);
    set_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
             V4L2_MPEG_VIDEO_H264_LEVEL_4_0);
    set_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, 30);

    if (s_fmt(fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, V4L2_PIX_FMT_H264, w, h,
              1, w * h / 2, &fcap) < 0 ||
        s_fmt(fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, V4L2_PIX_FMT_NV12M, w, h,
              2, 0, &fout) < 0)
        return 1;

    /* Re-read the OUTPUT format once both sides exist: the driver finalises
     * plane count/sizes only then (jpeg.c does the same), and queueing with
     * stale lengths is what made the first QBUF fail with EINVAL. */
    if (xioctl(fd, VIDIOC_G_FMT, &fout) == 0)
        printf("  output after S_FMT: planes=%u sizeimage=%u\n",
               fout.fmt.pix_mp.num_planes,
               fout.fmt.pix_mp.plane_fmt[0].sizeimage);
    if (xioctl(fd, VIDIOC_G_FMT, &fcap) == 0)
        printf("  capture after S_FMT: sizeimage=%u planes=%u\n",
               fcap.fmt.pix_mp.plane_fmt[0].sizeimage,
               fcap.fmt.pix_mp.num_planes);

    ncap = reqbufs_and_map(fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, 1, 2,
                           fcap.fmt.pix_mp.num_planes);
    nout = reqbufs_and_map(fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, 0, 2,
                           fout.fmt.pix_mp.num_planes);
    if (nout <= 0 || ncap <= 0)
        return 1;

    /* Capture buffers are queued before STREAMON: vb2 refuses a queue whose
     * buffers arrive after streaming started, and the encoder has nothing to
     * produce into otherwise. */
    for (int i = 0; i < ncap; i++)
        if (qbuf(fd, 1, (unsigned)i, (unsigned)buf_lens[1][i][0], 0) < 0)
            return 1;

    if (stream(fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, 1) < 0)
        return 1;
    if (stream(fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, 1) < 0)
        return 1;

    fp = fopen(out, "wb");
    if (!fp) {
        perror("open out");
        return 1;
    }

    for (int n = 0; n < frames; n++) {
        unsigned idx, used, flags;
        struct pollfd pfd = { .fd = fd, .events = POLLIN };

        unsigned y_size = fout.fmt.pix_mp.plane_fmt[0].sizeimage;

        fill_nv12(bufs[0][n % nout][0], bufs[0][n % nout][1], w, h,
                  fout.fmt.pix_mp.plane_fmt[0].bytesperline, n);
        if (qbuf(fd, 0, (unsigned)(n % nout), y_size,
                 (unsigned)buf_lens[0][n % nout][1]) < 0)
            break;

        if (poll(&pfd, 1, 3000) <= 0) {
            fprintf(stderr, "frame %d: timeout waiting for a bitstream\n", n);
            break;
        }
        if (dqbuf(fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, 1, &idx, &used,
                  &flags) < 0) {
            fprintf(stderr, "frame %d: DQBUF capture failed: %s\n", n,
                    strerror(errno));
            break;
        }
        printf("frame %d: %u bytes%s%s\n", n, used,
               (flags & V4L2_BUF_FLAG_KEYFRAME) ? " (keyframe)" : "",
               (flags & V4L2_BUF_FLAG_ERROR) ? " (ERROR)" : "");
        if (used > 0) {
            fwrite(bufs[1][idx][0], 1, used, fp);
            written += used;
        }
        qbuf(fd, 1, idx, (unsigned)buf_lens[1][idx][0], 0);

        /* The encoder hands the source buffer back once it has consumed it.
         * Leaving it queued makes the next use of that index EINVAL, which is
         * what the "QBUF out[0] failed" on the third frame was. */
        struct pollfd pf2 = { .fd = fd, .events = POLLOUT };

        if (poll(&pf2, 1, 500) > 0) {
            unsigned oidx, oused, oflags;

            if (dqbuf(fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, 2, &oidx,
                      &oused, &oflags) < 0)
                fprintf(stderr, "frame %d: recycle source failed: %s\n", n,
                        strerror(errno));
        }
    }

    fclose(fp);
    printf("wrote %zu bytes to %s\n", written, out);
    stream(fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, 0);
    stream(fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, 0);
    close(fd);
    return written ? 0 : 1;
}
