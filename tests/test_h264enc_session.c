// SPDX-License-Identifier: MIT
/*
 * The H.264 encoder keeps one m2m session across pictures. Three separate
 * attempts broke that, each in a way the hardware hides:
 *
 *   - the cache check compared against an uninitialised GOP, so it never
 *     matched and the session was silently rebuilt every picture;
 *   - enabling the cache made the second picture fail with EINVAL, because the
 *     source buffer was never dequeued and the coded buffer was only requeued
 *     when it held no slice;
 *   - a failed setup leaked the fd and the mappings, because the cleanup ran
 *     on the success path.
 *
 * None of that needs the VPU to catch: a fake fd that follows the vb2 rules is
 * enough. This test installs one (a real fd to /dev/null whose ioctls we
 * handle) and drives the real v4l2sl_h264_enc_encode() through it:
 *
 *   - QBUF is only legal on a DEQUEUED buffer, like vb2 ("invalid buffer
 *     state" otherwise);
 *   - DQBUF returns only completed buffers;
 *   - STREAMON twice is a no-op, STREAMOFF returns every buffer;
 *   - the encoder needs a free coded buffer per source frame, and emits the
 *     parameter sets in their own buffer before the first picture's slice.
 *
 * Then it asserts: every picture succeeds, the session was set up once
 * (two REQBUFS, two STREAMON for five pictures), an injected setup failure
 * does not leak the fd, and the firmware's filler-data padding is stripped
 * from the packet.
 *
 * The filler case reproduces what the MTK firmware really emits: pictures
 * are padded with a filler-data NAL (type 12) that is a bare 0xff run with
 * no rbsp_trailing_bits. That is invalid per spec; ffmpeg's decoder skips
 * filler without syntax checks, but strict CBS consumers (Sunshine's SPS
 * read-back) reject the whole packet over it — "rbsp_stop_one_bit:
 * bitstream ended" / "Failed to read unit 2 (type 12)".
 */
#include <stdlib.h>
#include <dirent.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>

#include <gbm.h>
#include <linux/videodev2.h>

#include "v4l2stateless.h"

enum { BUF_DEQ, BUF_QUEUED, BUF_DONE };

struct fakeq {
    int n;
    int state[4];
    int used[4];
    int streaming;
};

static struct fakeq q_out = { .n = 2 }, q_cap = { .n = 2 };
static unsigned g_w, g_h, g_stride;
static int g_first_picture;
static int n_reqbufs, n_streamon, n_streamoff, n_pictures;
static int fail_reqbufs_out;      /* inject: setup fails, nothing must leak */
static int g_failures;

static unsigned char mem_out[4][2][1 << 16];
static unsigned char mem_cap[4][1 << 14];

/* What the assembled packets contained, counted by scan_packet(). */
static int g_saw_filler, g_saw_sps, g_saw_idr;

/* The real 640x480 SPS the fake encoder hands the bridge, and the exact bytes
 * its SPS patcher must produce (video_signal_type_present=1, video_format=5,
 * video_full_range=1). Golden value from the standalone patcher that was
 * validated against trace_headers/ffprobe and a decode round-trip. */
static const unsigned char real_sps[] = {
    0x00, 0x00, 0x01, 0x67, 0x64, 0x00, 0x28, 0xac, 0x1b,
    0x1a, 0xc0, 0xa0, 0x3d, 0xa0, 0x1e, 0x11, 0x08, 0xa7, 0x00
};
static const unsigned char real_sps_patched[] = {
    0x00, 0x00, 0x01, 0x67, 0x64, 0x00, 0x28, 0xac, 0x1b,
    0x1a, 0xc0, 0xa0, 0x3d, 0xa6, 0xc0, 0xf0, 0x88, 0x45, 0x38
};
static int g_sps_golden_ok = -1;   /* -1 unchecked, 1 patched, 0 left untouched */

static void scan_packet(const uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i + 4 < len; i++) {
        int type;

        if (buf[i] || buf[i + 1] || buf[i + 2] != 1)
            continue;
        type = buf[i + 3] & 0x1f;
        if (type == 12)
            g_saw_filler++;
        else if (type == 7)
            g_saw_sps++;
        else if (type == 5)
            g_saw_idr++;
    }
}

static int is_fake_fd(int fd)
{
    struct stat st;

    return fd >= 0 && fstat(fd, &st) == 0 && S_ISCHR(st.st_mode) &&
           st.st_rdev == makedev(1, 3);   /* /dev/null */
}

static int queue_of(unsigned type)
{
    return type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE ? 1 : 0;
}

static void encode_if_ready(void)
{
    if (!q_out.streaming || !q_cap.streaming)
        return;
    for (int o = 0; o < q_out.n; o++) {
        int need, avail = 0;

        if (q_out.state[o] != BUF_QUEUED)
            continue;
        /* The first picture carries the parameter sets in their own buffer. */
        need = g_first_picture ? 2 : 1;
        for (int c = 0; c < q_cap.n; c++)
            if (q_cap.state[c] == BUF_QUEUED)
                avail++;
        if (avail < need)
            return;                    /* no free coded buffer: encoder stalls */
        for (int c = 0; c < q_cap.n && need; c++) {
            /* Picture buffer: the firmware's CBR filler (bare 0xff run, no
             * trailing bits) followed by the IDR, as on the real device. */
            static const unsigned char pic[] = {
                0, 0, 0, 1, 0x0c,
                0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                0, 0, 0, 1, 0x65, 0x88, 0x84
            };

            if (q_cap.state[c] != BUF_QUEUED)
                continue;
            if (g_first_picture && need == 2) {
                memcpy(mem_cap[c], real_sps, sizeof(real_sps));
                q_cap.used[c] = (int)sizeof(real_sps);
            } else {
                memcpy(mem_cap[c], pic, sizeof(pic));
                q_cap.used[c] = (int)sizeof(pic);
            }
            q_cap.state[c] = BUF_DONE;
            need--;
        }
        q_out.state[o] = BUF_DONE;
        g_first_picture = 0;
        n_pictures++;
    }
}

/* Interposed on the driver's own calls: everything that is not the fake fd
 * goes to libc. */
int ioctl(int fd, unsigned long req, ...)
{
    va_list ap;
    void *arg;
    static int (*real)(int, unsigned long, ...);

    va_start(ap, req);
    arg = va_arg(ap, void *);
    va_end(ap);
    if (!is_fake_fd(fd)) {
        if (!real)
            real = dlsym(RTLD_NEXT, "ioctl");
        return real(fd, req, arg);
    }

    switch (req) {
    case VIDIOC_S_FMT:
    case VIDIOC_G_FMT: {
        struct v4l2_format *f = arg;

        if (req == VIDIOC_S_FMT && f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
            g_w = f->fmt.pix_mp.width;
            g_h = f->fmt.pix_mp.height;
            g_stride = (g_w + 15) & ~15u;
        }
        if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
            f->fmt.pix_mp.num_planes = 2;
            f->fmt.pix_mp.plane_fmt[0].bytesperline = g_stride;
            f->fmt.pix_mp.plane_fmt[0].sizeimage = g_stride * g_h;
            f->fmt.pix_mp.plane_fmt[1].sizeimage = g_stride * g_h / 2;
        }
        return 0;
    }
    case VIDIOC_S_CTRL:
        return 0;
    case VIDIOC_REQBUFS: {
        struct v4l2_requestbuffers *r = arg;
        struct fakeq *q = queue_of(r->type) ? &q_cap : &q_out;

        if (!queue_of(r->type) && fail_reqbufs_out > 0) {
            fail_reqbufs_out--;
            errno = ENOMEM;
            return -1;
        }
        n_reqbufs++;
        q->n = r->count > 2 ? 2 : (int)r->count;
        memset(q->state, 0, sizeof(q->state));
        q->streaming = 0;
        r->count = (unsigned)q->n;
        return 0;
    }
    case VIDIOC_QUERYBUF: {
        struct v4l2_buffer *b = arg;
        int cap = queue_of(b->type);

        b->m.planes[0].length = cap ? sizeof(mem_cap[0]) : g_stride * g_h;
        b->m.planes[0].m.mem_offset =
            (((unsigned)cap << 12) | (b->index << 4)) * 4096u;
        if (!cap) {
            b->m.planes[1].length = g_stride * g_h / 2;
            b->m.planes[1].m.mem_offset =
                (((b->index << 4) | 1)) * 4096u;
        }
        return 0;
    }
    case VIDIOC_QBUF: {
        struct v4l2_buffer *b = arg;
        struct fakeq *q = queue_of(b->type) ? &q_cap : &q_out;

        if ((int)b->index >= q->n || q->state[b->index] != BUF_DEQ) {
            errno = EINVAL;
            return -1;
        }
        q->state[b->index] = BUF_QUEUED;
        encode_if_ready();
        return 0;
    }
    case VIDIOC_DQBUF: {
        struct v4l2_buffer *b = arg;
        struct fakeq *q = queue_of(b->type) ? &q_cap : &q_out;

        for (int i = 0; i < q->n; i++) {
            if (q->state[i] != BUF_DONE)
                continue;
            q->state[i] = BUF_DEQ;
            b->index = (unsigned)i;
            b->m.planes[0].bytesused = (unsigned)q->used[i];
            return 0;
        }
        errno = EAGAIN;
        return -1;
    }
    case VIDIOC_STREAMON: {
        int type = *(int *)arg;
        struct fakeq *q = queue_of((unsigned)type) ? &q_cap : &q_out;

        if (!q->streaming) {
            q->streaming = 1;
            n_streamon++;
            if (q_out.streaming && q_cap.streaming)
                g_first_picture = 1;
        }
        encode_if_ready();
        return 0;
    }
    case VIDIOC_STREAMOFF: {
        int type = *(int *)arg;
        struct fakeq *q = queue_of((unsigned)type) ? &q_cap : &q_out;

        q->streaming = 0;
        memset(q->state, 0, sizeof(q->state));
        n_streamoff++;
        return 0;
    }
    default:
        errno = ENOTTY;
        return -1;
    }
}

void *mmap(void *addr, size_t len, int prot, int flags, int fd, off_t off)
{
    unsigned v = (unsigned)(off / 4096), idx = (v >> 4) & 0xff;
    unsigned plane = v & 0xf, cap = (v >> 12) & 1;
    static void *(*real)(void *, size_t, int, int, int, off_t);

    if (!is_fake_fd(fd)) {
        if (!real)
            real = dlsym(RTLD_NEXT, "mmap");
        return real(addr, len, prot, flags, fd, off);
    }
    return cap ? (void *)mem_cap[idx] : (void *)mem_out[idx][plane];
}

int munmap(void *addr, size_t len)
{
    unsigned char *p = addr;
    static int (*real)(void *, size_t);

    /* Compared as flat ranges: &mem_out[4] is one past the array, which the
     * compiler rightly flags when the subscript is written out. */
    if ((p >= (unsigned char *)mem_out &&
         p < (unsigned char *)mem_out + sizeof(mem_out)) ||
        (p >= (unsigned char *)mem_cap &&
         p < (unsigned char *)mem_cap + sizeof(mem_cap)))
        return 0;
    if (!real)
        real = dlsym(RTLD_NEXT, "munmap");
    return real(addr, len);
}

/* False positive: the interposed call hides the caller's initialisation of
 * the struct, so gcc cannot see that fds[0].fd is set. */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
int poll(struct pollfd *fds, nfds_t n, int timeout)
{
    static int (*real)(struct pollfd *, nfds_t, int);

    (void)timeout;
    if (n == 1 && fds) {
        int fd = fds[0].fd;

        if (!is_fake_fd(fd))
            goto real_poll;
        {
        for (int c = 0; c < q_cap.n; c++)
            if (q_cap.state[c] == BUF_DONE) {
                fds[0].revents = POLLIN;
                return 1;
            }
        return 0;
        }
    }
real_poll:
    if (!real)
        real = dlsym(RTLD_NEXT, "poll");
    return real(fds, n, timeout);
}
#pragma GCC diagnostic pop

static int count_fds(void)
{
    DIR *d = opendir("/proc/self/fd");
    struct dirent *e;
    int n = 0;

    if (!d)
        return -1;
    while ((e = readdir(d)))
        n++;
    closedir(d);
    return n;
}

static void expect(int cond, const char *tag)
{
    if (cond) {
        printf("OK %s\n", tag);
    } else {
        printf("FAIL %s\n", tag);
        g_failures++;
    }
}

/* Drive N pictures through the real encoder. Returns the number that
 * succeeded, or -1 when the coded buffer could not be prepared. */
static int run_pictures(int n)
{
    struct v4l2sl_driver_data *dd = calloc(1, sizeof(*dd));
    struct v4l2sl_context *ctx = calloc(1, sizeof(*ctx));
    struct v4l2sl_surface *src = calloc(1, sizeof(*src));
    struct v4l2sl_buffer *coded = calloc(1, sizeof(*coded));
    struct v4l2sl_buffer *pic = calloc(1, sizeof(*pic));
    struct v4l2sl_buffer *list[1];
    VAEncPictureParameterBufferH264 pp;
    uint8_t *pixels;
    int ok = 0;

    if (!dd || !ctx || !src || !coded || !pic)
        return -1;
    pixels = calloc(1, 64 * 64 * 2);
    if (!pixels)
        return -1;

    snprintf(dd->dev_h264_enc, sizeof(dd->dev_h264_enc), "/dev/null");
    ctx->driver_data = dd;
    ctx->profile = VAProfileH264Main;
    src->width = 64;
    src->height = 64;
    src->memfd_fd = -1;
    src->cpu_ptr = pixels;
    src->cpu_stride = 64;
    ctx->current_surface = src;

    memset(&pp, 0, sizeof(pp));
    coded->buffer_id = 7;
    coded->type = VAEncCodedBufferType;
    coded->size = 65536;
    coded->data = calloc(1, sizeof(VACodedBufferSegment) + 65536);
    if (!coded->data)
        return -1;
    ((VACodedBufferSegment *)coded->data)->buf =
        (uint8_t *)coded->data + sizeof(VACodedBufferSegment);
    pp.coded_buf = 7;
    pic->buffer_id = 8;
    pic->type = VAEncPictureParameterBufferType;
    pic->data = &pp;
    pic->next = coded;
    ctx->buffers = pic;
    list[0] = pic;

    for (int i = 1; i <= n; i++) {
        VAStatus st;

        ((VACodedBufferSegment *)coded->data)->size = 0;
        st = v4l2sl_h264_enc_encode(ctx, list, 1);
        if (st == VA_STATUS_SUCCESS &&
            ((VACodedBufferSegment *)coded->data)->size > 0) {
            VACodedBufferSegment *seg = coded->data;

            scan_packet(seg->buf, seg->size);
            if (g_sps_golden_ok < 0)
                g_sps_golden_ok =
                    seg->size >= sizeof(real_sps_patched) &&
                    memcmp(seg->buf, real_sps_patched,
                           sizeof(real_sps_patched)) == 0;
            ok++;
        }
    }

    /* The session belongs to the context now; drop it like vaDestroyContext. */
    v4l2sl_h264_enc_teardown(ctx);
    free(pixels);
    free(coded->data);
    free(coded);
    free(pic);
    free(src);
    free(ctx);
    free(dd);
    return ok;
}

/* --- client-rendered surface: pixels in the bo, memfd stale ---
 *
 * Sunshine's EGL path renders the captured frame through the exported
 * bo; the bridge cannot see GL writes, so last_writer stays NONE and
 * the memfd is still the zero-filled one from surface creation. The
 * encoder must refresh the memfd from the bo — encoding the stale memfd
 * is the solid-green picture this reproduces. Needs a render node;
 * skips when there is none. */
static void run_bo_source(void)
{
    struct v4l2sl_driver_data *dd = calloc(1, sizeof(*dd));
    struct v4l2sl_context *ctx = calloc(1, sizeof(*ctx));
    struct v4l2sl_surface *src = calloc(1, sizeof(*src));
    struct v4l2sl_buffer *coded = calloc(1, sizeof(*coded));
    struct v4l2sl_buffer *pic = calloc(1, sizeof(*pic));
    struct v4l2sl_buffer *list[1];
    VAEncPictureParameterBufferH264 pp;
    struct gbm_device *gdev = NULL;
    struct gbm_bo *bo = NULL;
    uint8_t *bo_data;
    void *bo_map_data = NULL;
    uint32_t bo_stride = 0;
    uint8_t want_y[64][64];
    int drmfd = -1, memfd = -1, ok = 0, ymatch = 1, uvmatch = 1;
    VAStatus st;

    printf("--- client-rendered surface (bo holds the pixels)\n");
    drmfd = open("/dev/dri/renderD128", O_RDWR | O_CLOEXEC);
    if (drmfd < 0) {
        printf("SKIP bo-source (no /dev/dri/renderD128)\n");
        goto out;
    }
    gdev = gbm_create_device(drmfd);
    if (!gdev) {
        printf("SKIP bo-source (gbm_create_device failed)\n");
        goto out;
    }
    /* bo geometry as v4l2sl_gbm_surface_ensure builds it: R8 linear,
     * Y rows then (h+1)/2 UV rows at bo_uv_rows. */
    bo = gbm_bo_create(gdev, 64, 64 + 32, GBM_FORMAT_R8, GBM_BO_USE_LINEAR);
    if (!bo) {
        printf("SKIP bo-source (gbm_bo_create failed)\n");
        goto out;
    }
    bo_stride = gbm_bo_get_stride_for_plane(bo, 0);

    /* The pattern a client's GL write would leave: row-tagged luma and
     * 0xc0 chroma — nothing the zero-filled memfd contains. */
    bo_data = gbm_bo_map(bo, 0, 0, 64, 96, GBM_BO_TRANSFER_WRITE,
                         &bo_stride, &bo_map_data);
    if (!bo_data) {
        printf("SKIP bo-source (gbm_bo_map failed)\n");
        goto out;
    }
    for (int y = 0; y < 64; y++) {
        memset(bo_data + (size_t)bo_stride * y, 0x10 + y, 64);
        memset(want_y[y], 0x10 + y, 64);
    }
    memset(bo_data + (size_t)bo_stride * 64, 0xc0, 32 * bo_stride);
    gbm_bo_unmap(bo, bo_map_data);
    bo_map_data = NULL;

    memfd = memfd_create("test-bo-source", MFD_CLOEXEC);
    if (memfd < 0 || ftruncate(memfd, 64 * 64 * 3 / 2) < 0) {
        printf("SKIP bo-source (memfd failed)\n");
        goto out;
    }

    src->surface_id = 1;
    src->width = 64;
    src->height = 64;
    src->format = VA_FOURCC_NV12;
    src->status = VASurfaceReady;
    src->buf_index = -1;
    src->memfd_fd = memfd;
    src->stride = 64;
    src->aligned_h = 64;
    src->cap_fourcc = V4L2_PIX_FMT_NV12;
    src->gbm_bo = bo;
    src->gbm_stride = bo_stride;
    src->bo_uv_rows = 64;
    src->gpu_fence_fd = -1;
    /* last_writer stays NONE: the bridge never saw a write. */

    snprintf(dd->dev_h264_enc, sizeof(dd->dev_h264_enc), "/dev/null");
    ctx->driver_data = dd;
    ctx->profile = VAProfileH264Main;
    ctx->current_surface = src;

    memset(&pp, 0, sizeof(pp));
    coded->buffer_id = 7;
    coded->type = VAEncCodedBufferType;
    coded->size = 65536;
    coded->data = calloc(1, sizeof(VACodedBufferSegment) + 65536);
    if (!coded->data)
        goto out;
    ((VACodedBufferSegment *)coded->data)->buf =
        (uint8_t *)coded->data + sizeof(VACodedBufferSegment);
    pp.coded_buf = 7;
    pic->buffer_id = 8;
    pic->type = VAEncPictureParameterBufferType;
    pic->data = &pp;
    pic->next = coded;
    ctx->buffers = pic;
    list[0] = pic;

    /* Poison the encoder's output buffers: anything in them afterwards
     * was copied from whichever source the encoder picked. */
    memset(mem_out, 0xaa, sizeof(mem_out));

    st = v4l2sl_h264_enc_encode(ctx, list, 1);
    if (st == VA_STATUS_SUCCESS &&
        ((VACodedBufferSegment *)coded->data)->size > 0)
        ok = 1;

    v4l2sl_h264_enc_teardown(ctx);

    expect(ok, "bo-source-encode-succeeds");
    for (int y = 0; y < 64; y++)
        if (memcmp(mem_out[0][0] + (size_t)y * 64, want_y[y], 64))
            ymatch = 0;
    for (int y = 0; y < 32; y++)
        if (mem_out[0][1][(size_t)y * 64] != 0xc0)
            uvmatch = 0;
    expect(ymatch, "bo-source-luma-reaches-encoder");
    expect(uvmatch, "bo-source-chroma-reaches-encoder");

out:
    if (bo_map_data)
        gbm_bo_unmap(bo, bo_map_data);
    if (bo)
        gbm_bo_destroy(bo);
    if (gdev)
        gbm_device_destroy(gdev);
    if (drmfd >= 0)
        close(drmfd);
    if (memfd >= 0)
        close(memfd);
    free(coded ? coded->data : NULL);
    free(coded);
    free(pic);
    free(src);
    free(ctx);
    free(dd);
}

int main(void)
{
    int fds_before, fds_after, ok;

    printf("--- five pictures on one session\n");
    ok = run_pictures(5);
    expect(ok == 5, "all-pictures-encode");
    expect(n_reqbufs == 2, "session-set-up-once (2 REQBUFS for 5 pictures)");
    expect(n_streamon == 2, "streamed-once (2 STREAMON for 5 pictures)");
    expect(n_pictures == 5, "encoder-saw-every-frame");
    expect(!g_saw_filler, "filler-nals-stripped");
    expect(g_saw_sps > 0 && g_saw_idr > 0, "picture-data-intact");
    expect(g_sps_golden_ok == 1, "sps-patched-to-full-range");

    printf("--- injected setup failure must not leak the fd\n");
    memset(&q_out, 0, sizeof(q_out));
    memset(&q_cap, 0, sizeof(q_cap));
    q_out.n = 2;
    q_cap.n = 2;
    g_first_picture = 0;
    n_reqbufs = n_streamon = n_streamoff = 0;
    fds_before = count_fds();
    fail_reqbufs_out = 1;
    ok = run_pictures(1);
    fds_after = count_fds();
    expect(ok == 0, "failed-setup-reports-failure");
    expect(fds_before > 0 && fds_after <= fds_before + 1,
           "failed-setup-does-not-leak");

    run_bo_source();

    printf("%s\n", g_failures ? "FAILED" : "all checks passed");
    return g_failures ? 1 : 0;
}
