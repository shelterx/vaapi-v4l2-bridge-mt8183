/*
 * v4l2stateless — locate decoder nodes by OUTPUT_MPLANE fourcc
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <dirent.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <linux/videodev2.h>
#include <linux/media.h>

#include "v4l2stateless_probe.h"

void v4l2sl_fourcc_to_str(uint32_t fourcc, char out[5])
{
    out[0] = (char)(fourcc & 0xff);
    out[1] = (char)((fourcc >> 8) & 0xff);
    out[2] = (char)((fourcc >> 16) & 0xff);
    out[3] = (char)((fourcc >> 24) & 0xff);
    out[4] = 0;
}

const char *v4l2sl_codec_name(enum v4l2sl_codec codec)
{
    switch (codec) {
    case V4L2SL_CODEC_H264:     return "H.264";
    case V4L2SL_CODEC_HEVC:     return "HEVC";
    case V4L2SL_CODEC_AV1:      return "AV1";
    case V4L2SL_CODEC_VP8:      return "VP8";
    case V4L2SL_CODEC_MPEG2:    return "MPEG-2";
    case V4L2SL_CODEC_JPEG_ENC: return "JPEG-enc";
    case V4L2SL_CODEC_VPP:      return "VPP";
    case V4L2SL_CODEC_H264_ENC: return "H.264-enc";
    default:                    return "unknown";
    }
}

int v4l2sl_codec_coded_fourcc(enum v4l2sl_codec codec, uint32_t *fourcc_out)
{
    if (!fourcc_out)
        return -1;
    switch (codec) {
    case V4L2SL_CODEC_H264:
        *fourcc_out = V4L2_PIX_FMT_H264_SLICE;
        return 0;
    case V4L2SL_CODEC_HEVC:
        *fourcc_out = V4L2_PIX_FMT_HEVC_SLICE;
        return 0;
    case V4L2SL_CODEC_AV1:
        *fourcc_out = V4L2_PIX_FMT_AV1_FRAME;
        return 0;
    case V4L2SL_CODEC_VP8:
        *fourcc_out = V4L2_PIX_FMT_VP8_FRAME;
        return 0;
    case V4L2SL_CODEC_MPEG2:
        *fourcc_out = V4L2_PIX_FMT_MPEG2_SLICE;
        return 0;
    case V4L2SL_CODEC_H264_ENC:
        /* The encoder takes the coded format on CAPTURE; this is what its
         * messages print when a config cannot be created. */
        *fourcc_out = V4L2_PIX_FMT_H264;
        return 0;
    default:
        return -1;
    }
}

const char *v4l2sl_pick_device_for_codec(enum v4l2sl_codec codec,
                                         const struct v4l2sl_node_fmts *nodes,
                                         unsigned n_nodes)
{
    uint32_t want;
    unsigned i, j;

    if (!nodes || v4l2sl_codec_coded_fourcc(codec, &want) < 0)
        return NULL;

    for (i = 0; i < n_nodes; i++) {
        if (!nodes[i].path || !nodes[i].fourccs)
            continue;
        if (nodes[i].request_api == V4L2SL_REQAPI_NO)
            continue;
        for (j = 0; j < nodes[i].n_fourccs; j++) {
            if (nodes[i].fourccs[j] == want)
                return nodes[i].path;
        }
    }
    return NULL;
}

int v4l2sl_find_media_path(const char *video_path, char *out, unsigned out_len)
{
    const char *base;
    char sysdir[128];
    DIR *d;
    struct dirent *de;
    int found = 0;

    if (!out || out_len == 0)
        return -1;
    out[0] = 0;
    if (!video_path)
        return -1;

    base = strrchr(video_path, '/');
    base = base ? base + 1 : video_path;
    snprintf(sysdir, sizeof(sysdir), "/sys/class/video4linux/%s/device", base);
    d = opendir(sysdir);
    if (!d)
        return -1;
    while ((de = readdir(d))) {
        if (strncmp(de->d_name, "media", 5) != 0)
            continue;
        snprintf(out, out_len, "/dev/%s", de->d_name);
        found = 1;
        break;
    }
    closedir(d);
    return found ? 0 : -1;
}

/*
 * V4L2SL_DISABLE_CODECS — comma-separated list of codec tokens to exclude
 * from probing: h264,hevc,av1,vp8,mpeg2,jpeg,vpp. A disabled codec comes
 * back empty, i.e. exactly the "device absent" state the rest of the
 * driver already handles (vaCreateConfig fails with
 * VA_STATUS_ERROR_UNSUPPORTED_PROFILE). Besides skipping the probe itself,
 * a disabled mtk_jpeg node is never even opened: on kernels older than
 * 6.18.39 its release path fires a WARN_ON on close (upstream
 * b1845a227fda), and the open is what triggers it.
 */
struct v4l2sl_disable {
    int h264, hevc, av1, vp8, mpeg2, jpeg, vpp;
};

static void parse_disable_codecs(struct v4l2sl_disable *d)
{
    char buf[128];
    char *save = NULL, *tok;

    memset(d, 0, sizeof(*d));
    if (!getenv("V4L2SL_DISABLE_CODECS"))
        return;
    strncpy(buf, getenv("V4L2SL_DISABLE_CODECS"), sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = 0;
    for (tok = strtok_r(buf, ",", &save); tok;
         tok = strtok_r(NULL, ",", &save)) {
        while (*tok == ' ')
            tok++;
        if (!strcmp(tok, "h264"))
            d->h264 = 1;
        else if (!strcmp(tok, "hevc"))
            d->hevc = 1;
        else if (!strcmp(tok, "av1"))
            d->av1 = 1;
        else if (!strcmp(tok, "vp8"))
            d->vp8 = 1;
        else if (!strcmp(tok, "mpeg2"))
            d->mpeg2 = 1;
        else if (!strcmp(tok, "jpeg"))
            d->jpeg = 1;
        else if (!strcmp(tok, "vpp"))
            d->vpp = 1;
    }
}

static void apply_disable_codecs(const struct v4l2sl_disable *d,
                                 char *h264, char *hevc, char *av1,
                                 char *vp8, char *mpeg2, char *jpeg,
                                 char *vpp)
{
    if (d->h264 && h264)
        h264[0] = 0;
    if (d->hevc && hevc)
        hevc[0] = 0;
    if (d->av1 && av1)
        av1[0] = 0;
    if (d->vp8 && vp8)
        vp8[0] = 0;
    if (d->mpeg2 && mpeg2)
        mpeg2[0] = 0;
    if (d->jpeg && jpeg)
        jpeg[0] = 0;
    if (d->vpp && vpp)
        vpp[0] = 0;
}

int v4l2sl_video_has_request_api(const char *video_path)
{
    char media_path[128];
    int mfd, reqfd = -1;

    if (v4l2sl_find_media_path(video_path, media_path, sizeof(media_path)) < 0)
        return 0;
    mfd = open(media_path, O_RDWR);
    if (mfd < 0)
        return 0;
    if (ioctl(mfd, MEDIA_IOC_REQUEST_ALLOC, &reqfd) < 0) {
        close(mfd);
        return 0;
    }
    if (reqfd >= 0)
        close(reqfd);
    close(mfd);
    return 1;
}

static int fourcc_is_coded(uint32_t fcc)
{
    return fcc == V4L2_PIX_FMT_H264_SLICE ||
           fcc == V4L2_PIX_FMT_HEVC_SLICE ||
           fcc == V4L2_PIX_FMT_AV1_FRAME ||
           fcc == V4L2_PIX_FMT_VP8_FRAME ||
           fcc == V4L2_PIX_FMT_MPEG2_SLICE;
}

int v4l2sl_enum_output_fourccs(int fd, uint32_t *out, unsigned max)
{
    struct v4l2_fmtdesc fmt;
    unsigned n = 0;

    if (fd < 0 || !out || max == 0)
        return -1;

    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    for (fmt.index = 0; n < max; fmt.index++) {
        if (ioctl(fd, VIDIOC_ENUM_FMT, &fmt) < 0)
            break;
        out[n++] = fmt.pixelformat;
    }
    return (int)n;
}

static void copy_path(char *dst, unsigned dst_len, const char *src)
{
    if (!dst || dst_len == 0)
        return;
    if (!src) {
        dst[0] = 0;
        return;
    }
    strncpy(dst, src, dst_len - 1);
    dst[dst_len - 1] = 0;
}

static int fourcc_in(const uint32_t *list, unsigned n, uint32_t fcc);

struct scan_node {
    char path[64];
    int nout, ncap;
    uint32_t out_fcc[V4L2SL_PROBE_MAX_FOURCCS];
    uint32_t cap_fcc[V4L2SL_PROBE_MAX_FOURCCS];
    int has_jpeg_cap;
    int has_rotate;
};

static int node_has_coded_output(const struct scan_node *nd)
{
    int k;

    for (k = 0; k < nd->nout; k++)
        if (fourcc_is_coded(nd->out_fcc[k]))
            return 1;
    return 0;
}

/* Shared walk over /dev/video0..63: every M2M_MPLANE node that offers at
 * least one OUTPUT or CAPTURE format (unified accept criteria), carrying
 * its fourcc lists plus the JPEG-encoder / VPP markers callers filter on.
 * Returns the node count. */
static int scan_nodes(struct scan_node *nodes, int max_nodes,
                      const struct v4l2sl_disable *dis)
{
    int i, n = 0;

    for (i = 0; i < 64 && n < max_nodes; i++) {
        struct v4l2_capability cap;
        struct v4l2_queryctrl qc;
        int fd;

        snprintf(nodes[n].path, sizeof(nodes[n].path), "/dev/video%d", i);

        /* Identify mtk_jpeg from sysfs before opening, so a disabled
         * JPEG probe never touches the device at all. */
        if (dis->jpeg) {
            char link[128], drv[256];
            const char *base;
            ssize_t len;

            snprintf(link, sizeof(link),
                     "/sys/class/video4linux/video%d/device/driver", i);
            len = readlink(link, drv, sizeof(drv) - 1);
            if (len > 0) {
                drv[len] = 0;
                base = strrchr(drv, '/');
                base = base ? base + 1 : drv;
                if (!strcmp(base, "mtk-jpeg"))
                    continue;
            }
        }

        fd = open(nodes[n].path, O_RDWR | O_NONBLOCK);
        if (fd < 0)
            continue;
        memset(&cap, 0, sizeof(cap));
        if (ioctl(fd, VIDIOC_QUERYCAP, &cap) < 0 ||
            !(cap.capabilities & V4L2_CAP_VIDEO_M2M_MPLANE)) {
            close(fd);
            continue;
        }
        nodes[n].nout = v4l2sl_enum_output_fourccs(fd, nodes[n].out_fcc,
                                                   V4L2SL_PROBE_MAX_FOURCCS);
        nodes[n].ncap = v4l2sl_enum_capture_fourccs(fd, nodes[n].cap_fcc,
                                                    V4L2SL_PROBE_MAX_FOURCCS);
        memset(&qc, 0, sizeof(qc));
        qc.id = V4L2_CID_ROTATE;
        nodes[n].has_rotate = ioctl(fd, VIDIOC_QUERYCTRL, &qc) == 0;
        close(fd);

        if (nodes[n].nout <= 0 && nodes[n].ncap <= 0)
            continue;
        nodes[n].has_jpeg_cap =
            fourcc_in(nodes[n].cap_fcc, (unsigned)nodes[n].ncap,
                      V4L2_PIX_FMT_JPEG);
        n++;
    }
    return n;
}

/* Fill one v4l2sl_node_fmts decoder candidate out of a walked node. */
static void fill_decoder_node(struct v4l2sl_node_fmts *dst,
                              const struct scan_node *src)
{
    dst->path = src->path;
    dst->fourccs = src->out_fcc;
    dst->n_fourccs = (unsigned)src->nout;
    /* REQUEST_ALLOC at most once per candidate node per boot — the cache
     * makes sure later processes never repeat it. */
    dst->request_api = v4l2sl_video_has_request_api(src->path)
        ? V4L2SL_REQAPI_YES : V4L2SL_REQAPI_NO;
}

int v4l2sl_scan_decoder_paths_ex(char *h264_out, char *hevc_out, char *av1_out,
                                 char *vp8_out, char *mpeg2_out,
                                 unsigned out_len)
{
    struct v4l2sl_node_fmts nodes[V4L2SL_PROBE_MAX_NODES];
    struct scan_node raw[V4L2SL_PROBE_MAX_NODES];
    struct v4l2sl_disable dis;
    int n_raw, i, n_nodes = 0;
    const char *p;

    if (h264_out && out_len)
        h264_out[0] = 0;
    if (hevc_out && out_len)
        hevc_out[0] = 0;
    if (av1_out && out_len)
        av1_out[0] = 0;
    if (vp8_out && out_len)
        vp8_out[0] = 0;
    if (mpeg2_out && out_len)
        mpeg2_out[0] = 0;

    parse_disable_codecs(&dis);
    n_raw = scan_nodes(raw, V4L2SL_PROBE_MAX_NODES, &dis);
    for (i = 0; i < n_raw && n_nodes < V4L2SL_PROBE_MAX_NODES; i++) {
        if (raw[i].has_jpeg_cap || !node_has_coded_output(&raw[i]))
            continue; /* JPEG encoders and raw converters are not decoders */
        fill_decoder_node(&nodes[n_nodes], &raw[i]);
        if (nodes[n_nodes].request_api == V4L2SL_REQAPI_NO)
            fprintf(stderr,
                    "v4l2stateless: skip %s (coded fourcc, no media request)\n",
                    raw[i].path);
        n_nodes++;
    }

    p = v4l2sl_pick_device_for_codec(V4L2SL_CODEC_H264, nodes, n_nodes);
    copy_path(h264_out, out_len, p);
    p = v4l2sl_pick_device_for_codec(V4L2SL_CODEC_HEVC, nodes, n_nodes);
    copy_path(hevc_out, out_len, p);
    p = v4l2sl_pick_device_for_codec(V4L2SL_CODEC_AV1, nodes, n_nodes);
    copy_path(av1_out, out_len, p);
    p = v4l2sl_pick_device_for_codec(V4L2SL_CODEC_VP8, nodes, n_nodes);
    copy_path(vp8_out, out_len, p);
    p = v4l2sl_pick_device_for_codec(V4L2SL_CODEC_MPEG2, nodes, n_nodes);
    copy_path(mpeg2_out, out_len, p);

    apply_disable_codecs(&dis, h264_out, hevc_out, av1_out, vp8_out,
                         mpeg2_out, NULL, NULL);
    return 0;
}

int v4l2sl_enum_capture_fourccs(int fd, uint32_t *out, unsigned max)
{
    struct v4l2_fmtdesc fmt;
    unsigned n = 0;

    if (fd < 0 || !out || max == 0)
        return -1;

    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    for (fmt.index = 0; n < max; fmt.index++) {
        if (ioctl(fd, VIDIOC_ENUM_FMT, &fmt) < 0)
            break;
        out[n++] = fmt.pixelformat;
    }
    return (int)n;
}

static int fourcc_in(const uint32_t *list, unsigned n, uint32_t fcc)
{
    unsigned i;
    for (i = 0; i < n; i++)
        if (list[i] == fcc)
            return 1;
    return 0;
}

/*
 * Cached all-in-one scan. Node assignment is static within a boot, so the
 * result is written to a small file keyed by boot_id under XDG_RUNTIME_DIR
 * (fallback /tmp) and reused by every process that loads this driver. This
 * matters for stability: each vaInitialize used to open all 64 video nodes
 * and fire MEDIA_IOC_REQUEST_ALLOC at every M2M node, and that reopen storm
 * is exactly what the AV1/SoC hang was traced to.
 */
#define PROBE_CACHE_SUFFIX "/v4l2stateless-probe.cache"

static void probe_cache_path(char *out, unsigned len,
                             const struct v4l2sl_disable *d)
{
    const char *dir = getenv("XDG_RUNTIME_DIR");
    char tok[96] = "";

    if (!dir || !dir[0])
        dir = "/tmp";
    /* A non-empty disable list gets its own cache file: its stored result
     * has those codecs blanked and must not be served to processes that
     * probe without the restriction. */
    if (d->h264) strcat(tok, "h264-");
    if (d->hevc) strcat(tok, "hevc-");
    if (d->av1) strcat(tok, "av1-");
    if (d->vp8) strcat(tok, "vp8-");
    if (d->mpeg2) strcat(tok, "mpeg2-");
    if (d->jpeg) strcat(tok, "jpeg-");
    if (d->vpp) strcat(tok, "vpp-");
    if (tok[0]) {
        tok[strlen(tok) - 1] = 0; /* drop trailing '-' */
        snprintf(out, len, "%s%s.%s", dir, PROBE_CACHE_SUFFIX, tok);
    } else {
        snprintf(out, len, "%s%s", dir, PROBE_CACHE_SUFFIX);
    }
}

static int probe_read_boot_id(char *out, unsigned len)
{
    FILE *f = fopen("/proc/sys/kernel/random/boot_id", "r");
    size_t n;

    if (!f)
        return -1;
    if (!fgets(out, (int)len, f)) {
        fclose(f);
        return -1;
    }
    fclose(f);
    n = strlen(out);
    while (n > 0 && (out[n - 1] == '\n' || out[n - 1] == '\r'))
        out[--n] = 0;
    return n ? 0 : -1;
}

static int probe_cache_load(const char *path, const char *boot,
                            char *h264, char *hevc, char *av1, char *vp8,
                            char *mpeg2, char *jpeg, char *vpp, char *h264enc,
                            unsigned len)
{
    char line[160];
    char *val;
    FILE *f = fopen(path, "r");

    if (!f)
        return -1;
    if (!fgets(line, sizeof(line), f)) {
        fclose(f);
        return -1;
    }
    line[strcspn(line, "\r\n")] = 0;
    /* "probe2" invalidates caches written before the encoder field existed:
     * an old entry has no h264enc line and would read as "no encoder". */
    if (strncmp(line, "probe2 boot ", 12) != 0 || strcmp(line + 12, boot) != 0) {
        fclose(f);
        return -1;
    }
    while (fgets(line, sizeof(line), f)) {
        val = strchr(line, '=');
        if (!val)
            continue;
        *val++ = 0;
        line[strcspn(line, "\r\n")] = 0;
        val[strcspn(val, "\r\n")] = 0;
        if (!strcmp(line, "h264"))
            copy_path(h264, len, val);
        else if (!strcmp(line, "hevc"))
            copy_path(hevc, len, val);
        else if (!strcmp(line, "av1"))
            copy_path(av1, len, val);
        else if (!strcmp(line, "vp8"))
            copy_path(vp8, len, val);
        else if (!strcmp(line, "mpeg2"))
            copy_path(mpeg2, len, val);
        else if (!strcmp(line, "jpeg"))
            copy_path(jpeg, len, val);
        else if (!strcmp(line, "vpp"))
            copy_path(vpp, len, val);
        else if (!strcmp(line, "h264enc"))
            copy_path(h264enc, len, val);
    }
    fclose(f);
    return 0;
}

static void probe_cache_store(const char *path, const char *boot,
                              const char *h264, const char *hevc,
                              const char *av1, const char *vp8,
                              const char *mpeg2, const char *jpeg,
                              const char *vpp, const char *h264enc)
{
    char tmp[300];
    FILE *f;

    snprintf(tmp, sizeof(tmp), "%s.%d.tmp", path, (int)getpid());
    f = fopen(tmp, "w");
    if (!f)
        return;
    fprintf(f, "probe2 boot %s\n", boot);
    fprintf(f, "h264=%s\nhevc=%s\nav1=%s\nvp8=%s\nmpeg2=%s\njpeg=%s\nvpp=%s\n",
            h264, hevc, av1, vp8, mpeg2, jpeg, vpp);
    fprintf(f, "h264enc=%s\n", h264enc);
    if (fclose(f) == 0)
        rename(tmp, path);
    else
        unlink(tmp);
}

/* The MDP3 m2m also exposes rotation and has no coded OUTPUT format, so it
 * passes every VPP test above - but it is the de-tiler's engine. Handing it
 * out as a VPP lets a client's scaling jobs run on the same hardware as our
 * de-tile (mtk-mdp3 gives each open() its own context, so nothing fails, the
 * two just interleave). */
static int node_is_de_tile_engine(const char *path)
{
    struct v4l2_capability cap;
    int fd, m;

    fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0)
        return 0;
    m = ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0 &&
        strstr((const char *)cap.driver, "mdp3") != NULL;
    close(fd);
    return m;
}

/* Single pass over /dev/video*: decoders by OUTPUT fourcc (skipping JPEG
 * capture nodes), plus the JPEG encoder and VPP m2m nodes. */
static int scan_all_uncached(char *h264_out, char *hevc_out, char *av1_out,
                             char *vp8_out, char *mpeg2_out,
                             char *jpeg_enc_out, char *vpp_out,
                             char *h264_enc_out, unsigned out_len)
{
    struct v4l2sl_node_fmts nodes[V4L2SL_PROBE_MAX_NODES];
    struct scan_node raw[V4L2SL_PROBE_MAX_NODES];
    struct v4l2sl_disable dis;
    int n_raw, i, n_nodes = 0;
    const char *p;

    if (h264_out && out_len) h264_out[0] = 0;
    if (hevc_out && out_len) hevc_out[0] = 0;
    if (av1_out && out_len) av1_out[0] = 0;
    if (vp8_out && out_len) vp8_out[0] = 0;
    if (mpeg2_out && out_len) mpeg2_out[0] = 0;
    if (jpeg_enc_out && out_len) jpeg_enc_out[0] = 0;
    if (vpp_out && out_len) vpp_out[0] = 0;
    if (h264_enc_out && out_len) h264_enc_out[0] = 0;

    parse_disable_codecs(&dis);
    n_raw = scan_nodes(raw, V4L2SL_PROBE_MAX_NODES, &dis);
    for (i = 0; i < n_raw && n_nodes < V4L2SL_PROBE_MAX_NODES; i++) {
        if (raw[i].has_jpeg_cap && jpeg_enc_out && out_len && !jpeg_enc_out[0])
            copy_path(jpeg_enc_out, out_len, raw[i].path);
        /* Encoder: coded CAPTURE (H264) with a raw OUTPUT side. The mirror of
         * the decoder test, which looks for the coded format on OUTPUT. */
        if (!raw[i].has_jpeg_cap && !node_has_coded_output(&raw[i]) &&
            fourcc_in(raw[i].cap_fcc, (unsigned)raw[i].ncap,
                      V4L2_PIX_FMT_H264) &&
            h264_enc_out && out_len && !h264_enc_out[0])
            copy_path(h264_enc_out, out_len, raw[i].path);
        if (raw[i].has_rotate && !raw[i].has_jpeg_cap &&
            !node_has_coded_output(&raw[i]) &&
            !node_is_de_tile_engine(raw[i].path) &&
            vpp_out && out_len && !vpp_out[0])
            copy_path(vpp_out, out_len, raw[i].path);
        if (!node_has_coded_output(&raw[i]))
            continue;
        fill_decoder_node(&nodes[n_nodes], &raw[i]);
        n_nodes++;
    }

    p = v4l2sl_pick_device_for_codec(V4L2SL_CODEC_H264, nodes, n_nodes);
    copy_path(h264_out, out_len, p);
    p = v4l2sl_pick_device_for_codec(V4L2SL_CODEC_HEVC, nodes, n_nodes);
    copy_path(hevc_out, out_len, p);
    p = v4l2sl_pick_device_for_codec(V4L2SL_CODEC_AV1, nodes, n_nodes);
    copy_path(av1_out, out_len, p);
    p = v4l2sl_pick_device_for_codec(V4L2SL_CODEC_VP8, nodes, n_nodes);
    copy_path(vp8_out, out_len, p);
    p = v4l2sl_pick_device_for_codec(V4L2SL_CODEC_MPEG2, nodes, n_nodes);
    copy_path(mpeg2_out, out_len, p);
    return 0;
}

/* A cached entry is valid if it is empty (codec absent) or still points at a
 * character device. This catches nodes that disappeared within a boot (module
 * reload, unplug); renumbering to a different device cannot be detected this
 * cheaply. */
static int cache_entry_ok(const char *p)
{
    struct stat st;

    if (!p || !p[0])
        return 1;
    return stat(p, &st) == 0 && S_ISCHR(st.st_mode);
}

static int cache_nodes_ok(const char *h264, const char *hevc, const char *av1,
                          const char *vp8, const char *mpeg2,
                          const char *jpeg, const char *vpp,
                          const char *h264enc)
{
    return cache_entry_ok(h264) && cache_entry_ok(hevc) &&
           cache_entry_ok(av1) && cache_entry_ok(vp8) &&
           cache_entry_ok(mpeg2) && cache_entry_ok(jpeg) &&
           cache_entry_ok(vpp) && cache_entry_ok(h264enc);
}

int v4l2sl_scan_all_cached(char *h264_out, char *hevc_out, char *av1_out,
                           char *vp8_out, char *mpeg2_out,
                           char *jpeg_enc_out, char *vpp_out,
                           char *h264_enc_out, unsigned out_len)
{
    char path[280];
    char boot[64];
    int loaded = 0;
    struct v4l2sl_disable dis;

    parse_disable_codecs(&dis);
    probe_cache_path(path, sizeof(path), &dis);
    if (h264_out && out_len) h264_out[0] = 0;
    if (hevc_out && out_len) hevc_out[0] = 0;
    if (av1_out && out_len) av1_out[0] = 0;
    if (vp8_out && out_len) vp8_out[0] = 0;
    if (mpeg2_out && out_len) mpeg2_out[0] = 0;
    if (jpeg_enc_out && out_len) jpeg_enc_out[0] = 0;
    if (vpp_out && out_len) vpp_out[0] = 0;
    if (h264_enc_out && out_len) h264_enc_out[0] = 0;

    if (!getenv("V4L2SL_PROBE_NOCACHE") &&
        probe_read_boot_id(boot, sizeof(boot)) == 0 &&
        probe_cache_load(path, boot, h264_out, hevc_out, av1_out, vp8_out,
                         mpeg2_out, jpeg_enc_out, vpp_out, h264_enc_out,
                         out_len) == 0) {
        if (cache_nodes_ok(h264_out, hevc_out, av1_out, vp8_out, mpeg2_out,
                           jpeg_enc_out, vpp_out, h264_enc_out)) {
            fprintf(stderr, "v4l2stateless: probe cache hit (%s)\n", path);
            apply_disable_codecs(&dis, h264_out, hevc_out, av1_out,
                                 vp8_out, mpeg2_out, jpeg_enc_out, vpp_out);
            return 0;
        }
        loaded = 1;
    }

    if (loaded)
        fprintf(stderr,
                "v4l2stateless: probe cache stale (missing node), rescanning\n");

    scan_all_uncached(h264_out, hevc_out, av1_out, vp8_out, mpeg2_out,
                      jpeg_enc_out, vpp_out, h264_enc_out, out_len);

    if (probe_read_boot_id(boot, sizeof(boot)) == 0)
        probe_cache_store(path, boot,
                          h264_out && h264_out[0] ? h264_out : "",
                          hevc_out && hevc_out[0] ? hevc_out : "",
                          av1_out && av1_out[0] ? av1_out : "",
                          vp8_out && vp8_out[0] ? vp8_out : "",
                          mpeg2_out && mpeg2_out[0] ? mpeg2_out : "",
                          jpeg_enc_out && jpeg_enc_out[0] ? jpeg_enc_out : "",
                          vpp_out && vpp_out[0] ? vpp_out : "",
                          h264_enc_out && h264_enc_out[0] ? h264_enc_out : "");

    /* Blank after storing: the cache keeps the full result, the
     * restriction is per-process. */
    apply_disable_codecs(&dis, h264_out, hevc_out, av1_out, vp8_out,
                         mpeg2_out, jpeg_enc_out, vpp_out);
    return 0;
}
