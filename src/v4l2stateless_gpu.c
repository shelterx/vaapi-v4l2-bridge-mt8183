/*
 * v4l2stateless_gpu.c — MM21 → NV12 de-tile on the Mali GPU (panfrost).
 *
 * Selected with V4L2SL_DETILE=gpu. One GLES3 fragment-shader pass reads the
 * two tiled decoder planes as R8 EGLImages imported from the decoder's
 * dma-bufs and writes linear NV12 into the surface's GBM bo, which is the
 * buffer Chromium already samples. No readback, no CPU-side copy of the
 * tiled source.
 *
 * Status: measured, not shipped. Correctness is byte-exact against the CPU
 * de-tiler, and on MT8183 at 1080p one job costs 5.5 ms of wall time and
 * ~1.1 ms of CPU (whole process) versus 1.8 ms / 2.0 ms for the software
 * de-tile and ~10 ms / ~1.1 ms for the MDP3 job. At 720p the CPU saving is
 * gone (~1.0 vs 1.1 ms) because the fixed cost dominates. The open question
 * is Chromium: a bridge-private EGLDisplay inside Chromium's GPU process has
 * produced green/split output before, and this path creates one.
 * V4L2SL_DETILE=gpu is therefore opt-in and falls back to the software
 * de-tile on any failure, so a broken GPU path costs one frame, not the
 * session.
 *
 * Synchronisation: the job ends with glFlush() plus a dma-buf write fence
 * (DMA_BUF_IOCTL_EXPORT_SYNC_FILE). That fence is published for the next user
 * of the buffer, not waited on here - the per-frame wait is opt-in via
 * V4L2SL_GPU_WAIT. The de-tile itself is a ~2 ms job, and Chromium composites
 * the bo at the earliest a vsync later, so a zero-copy client samples a bo
 * whose write has long finished. The implicit-fence experiments showed that
 * waiting on the fence is correct but GPU-serialising.
 *
 * Threading: all GL runs on one persistent thread. The async de-tile worker
 * is created per frame, and binding an EGL context on a fresh thread each
 * time costs ~1 ms of CPU in EGL/gallium thread state — as much as the
 * de-tile itself — so the job is posted to a long-lived thread instead. The
 * plane fds stay owned by the caller, which blocks until the job finishes.
 *
 * Layout (must match the CPU de-tiler in v4l2stateless_gbm.c):
 *   source Y  : 16x32-byte tiles (512 B), imported R8 512 x tiles, pitch 512
 *   source UV : 8x16 chroma samples (256 B) on the same tile grid
 *   dest      : R8, width = bo stride, height = aligned_h + aligned_h/2, with
 *               UV at row aligned_h (the hardware layout, see
 *               surface_uv_rows()).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <time.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <gbm.h>
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <GLES2/gl2ext.h>
#include <drm_fourcc.h>
#include <linux/dma-buf.h>
#include "v4l2stateless.h"

/* A/B escape hatch, read once: this is the per-frame handoff. */
static int gpu_wait_wanted(void)
{
    static int cached = -1;

    if (cached < 0)
        cached = getenv("V4L2SL_GPU_WAIT") != NULL;
    return cached;
}
#include "v4l2sl_logsite.h"

/* Failure-log sites for this translation unit (see v4l2sl_logsite.h). */
V4L2SL_LOGSITE(site_gpu_job_failed, "gpu-job-failed");
V4L2SL_LOGSITE_REG(site_gpu_job_failed);
V4L2SL_LOGSITE(site_gpu_src_miss, "gpu-src-miss");
V4L2SL_LOGSITE_REG(site_gpu_src_miss);
V4L2SL_LOGSITE(site_detile_fallback, "detile-fallback");
V4L2SL_LOGSITE_REG(site_detile_fallback);

/* Entry points not necessarily linkable as plain symbols. */
static PFNEGLCREATEIMAGEKHRPROC g_create_image;
static PFNEGLDESTROYIMAGEKHRPROC g_destroy_image;
static PFNEGLGETPLATFORMDISPLAYEXTPROC g_get_platform_display;
static PFNGLEGLIMAGETARGETTEXTURE2DOESPROC g_image_target_texture;

static const char *VS =
    "#version 300 es\n"
    "void main(){\n"
    "  vec2 p = vec2((gl_VertexID == 1) ? 3.0 : -1.0,\n"
    "                (gl_VertexID == 2) ? 3.0 : -1.0);\n"
    "  gl_Position = vec4(p, 0.0, 1.0);\n"
    "}\n";

/* Luma for the top aligned_h rows, interleaved chroma below. Verified
 * byte-exact against v4l2sl_mm21_detile(). The UV index math was simplified
 * 2026-10-26 ((x/2)/8 == x/16 and ((x/2)%8)*2 + (x&1) == x%16 for x >= 0),
 * re-verified byte-exact with no measurable timing change. The chroma tile
 * is 8x16 samples (256 B), i.e. 8 sample pairs per row. */
static const char *FS =
    "#version 300 es\n"
    "precision highp float; precision highp int;\n"
    "uniform sampler2D u_y, u_uv; uniform int u_tc, u_ah; out float o;\n"
    "void main(){\n"
    "  int x = int(gl_FragCoord.x), y = int(gl_FragCoord.y), t, of; float v;\n"
    "  if (y < u_ah) {\n"
    "    t = (y / 32) * u_tc + (x / 16);\n"
    "    of = (y % 32) * 16 + (x % 16);\n"
    "    v = texelFetch(u_y, ivec2(of, t), 0).r;\n"
    "  } else {\n"
    "    int cy = y - u_ah;\n"
    "    t = (cy / 16) * u_tc + (x / 16);\n"
    "    of = (cy % 16) * 16 + (x % 16);\n"
    "    v = texelFetch(u_uv, ivec2(of, t), 0).r;\n"
    "  }\n"
    "  o = v;\n"
    "}\n";

/* Destination images are per-surface and stable, so importing one per frame
 * would be pure overhead. Keyed by bo pointer + geometry; small fixed ring so
 * a client cycling many surfaces cannot grow it without bound. */
struct dst_entry {
    struct gbm_bo *bo;
    uint32_t stride;
    uint32_t rows;
    EGLImageKHR img;
    GLuint tex;
    GLuint fbo;
};
/* One entry per live surface: a Chromium context keeps up to
 * V4L2SL_MAX_CAPTURE_BUFS surfaces rotating, and a smaller ring meant every
 * frame missed - deleting and rebuilding an EGLImage, a texture and an FBO
 * (including glCheckFramebufferStatus) instead of just binding it. */
#define DST_ENTRIES V4L2SL_MAX_CAPTURE_BUFS

/* Source plane images are per capture slot: the pool's dma-bufs are stable
 * for the pool's lifetime, and a per-frame EXPBUF just hands out a fresh fd
 * number for the same dma-buf, so the fd cannot be the key. Keyed by
 * (ctx, buf_index, plane); the pool only dies on context release or capture
 * renegotiation, where v4l2sl_gpu_forget_capture() tombstones the entries.
 * A decode reset keeps the pool, so cached images stay valid across it. */
struct src_entry {
    struct v4l2sl_context *ctx;
    int buf_index;
    int plane;
    uint32_t tiles;
    EGLImageKHR img;
    GLuint tex;
};
/* One entry per (context, capture slot, plane): a stream with a 24-buffer pool
 * needs 48, so two or three streams need 96-144 and a fixed 80 thrashed (every
 * miss evicted another stream's live entry). The table starts at
 * SRC_ENTRIES_INIT and grows in SRC_ENTRIES_GROW steps while every slot is
 * taken, up to SRC_ENTRIES_MAX (four full-size pools). Entries are only
 * created for live capture slots and are tombstoned when a pool dies, so
 * demand, not the number of frames, bounds the table. */
#define SRC_ENTRIES_INIT 80
#define SRC_ENTRIES_GROW 16
#define SRC_ENTRIES_MAX  (4 * 2 * V4L2SL_MAX_CAPTURE_BUFS)

static struct {
    EGLDisplay dpy;
    EGLContext ctx;
    EGLConfig cfg;
    EGLSurface surf;
    GLuint prog;
    GLint u_y, u_uv, u_tc, u_ah;
    GLuint vao;
    GLint max_tex;          /* GL_MAX_TEXTURE_SIZE, queried once at init */
    int state;              /* 0 = uninit, 1 = ready, -1 = failed */
    struct dst_entry dst[DST_ENTRIES];
    int dst_next;
    struct src_entry src[SRC_ENTRIES_MAX];
    int src_cap;            /* slots in use: 0 until the first import */
    int src_next;           /* eviction cursor, only used at SRC_ENTRIES_MAX */
} g_gpu;

static pthread_mutex_t g_gpu_lock = PTHREAD_MUTEX_INITIALIZER;

/* Set once any job fails; the session stays on the software de-tile. */
static int g_gpu_failed;

/* Each context tracks its own surfaces holding an unreaped write fence
 * (ctx->fenced, sized from the capture pool). Two things need them:
 *
 *  - teardown (capture renegotiation, decode reset, context destroy), which
 *    must reap them all before the decoder's buffers go away;
 *  - the capture re-queue guard below, because a job keeps reading the source
 *    planes after the worker returns - the write fence doubles as "sources
 *    fully read", so the set of unreaped fences is exactly the set of
 *    surfaces that may still be reading a capture slot.
 *
 * Per context: one unreaped fence per slot in use, reaped when that slot is
 * re-queued, so the count is bounded by the context's own pool and overflow
 * is impossible. A process-global table of the same size was shared across
 * contexts and dropped fences under two streams (2 x 24 = 48 > 40), letting
 * the decoder re-queue a slot the GPU was still reading (torn Y plane). */
/* Take the pending fence away from a surface so exactly one owner can close
 * it. Caller holds g_gpu_lock; this is the only place the field is cleared,
 * which is what makes the close safe against the pull thread racing the GL
 * thread (a double close could land on a recycled fd that Chromium owns). */
static int gpu_take_fence_locked(struct v4l2sl_surface *s)
{
    int fd = s->gpu_fence_fd;
    struct v4l2sl_context *ctx = s->capture_owner;

    s->gpu_fence_fd = -1;
    if (ctx)
        for (int i = 0; i < V4L2SL_MAX_CAPTURE_BUFS; i++)
            if (ctx->fenced[i] == s)
                ctx->fenced[i] = NULL;
    /* fd 0-2 means a zeroed/partial surface struct: never close those. */
    return fd > 2 ? fd : -1;
}

static void gpu_track_fenced_locked(struct v4l2sl_surface *s)
{
    struct v4l2sl_context *ctx = s->capture_owner;

    if (!ctx)
        return;
    for (int i = 0; i < V4L2SL_MAX_CAPTURE_BUFS; i++) {
        if (ctx->fenced[i] == s)
            return;
        if (!ctx->fenced[i]) {
            ctx->fenced[i] = s;
            return;
        }
    }
    /* Cannot happen: the tracked fences are bounded by this context's own
     * capture pool, which is what the table is sized from. If it ever does,
     * say so every time instead of losing a fence that teardown needs. */
    fprintf(stderr, "v4l2stateless: gpu: fence table full (%d); a fence "
                    "will not be reaped on teardown\n",
            V4L2SL_MAX_CAPTURE_BUFS);
}

static void gpu_poll_close(int fd, const char *what)
{
    struct pollfd pf;
    int r;

    pf.fd = fd;
    pf.events = POLLIN;
    do {
        r = poll(&pf, 1, 1000);
    } while (r < 0 && errno == EINTR);
    if (r <= 0)
        fprintf(stderr, "v4l2stateless: gpu: %s fence %s\n", what,
                r == 0 ? "timed out" : "poll failed");
    close(fd);
}

static double gpu_now_ms(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
}

static GLuint gpu_shader(GLenum type, const char *src)
{
    GLuint s = glCreateShader(type);
    GLint ok = 0;

    if (!s)
        return 0;
    glShaderSource(s, 1, &src, NULL);
    glCompileShader(s);
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512];

        glGetShaderInfoLog(s, sizeof(log), NULL, log);
        fprintf(stderr, "v4l2stateless: gpu: shader compile failed: %s\n",
                log);
        glDeleteShader(s);
        return 0;
    }
    return s;
}

static GLuint gpu_program(void)
{
    GLuint p, v, f;
    GLint ok = 0;

    p = glCreateProgram();
    v = gpu_shader(GL_VERTEX_SHADER, VS);
    f = gpu_shader(GL_FRAGMENT_SHADER, FS);
    if (!p || !v || !f) {
        if (p)
            glDeleteProgram(p);
        if (v)
            glDeleteShader(v);
        if (f)
            glDeleteShader(f);
        return 0;
    }
    glAttachShader(p, v);
    glAttachShader(p, f);
    glLinkProgram(p);
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    /* The shaders are owned by the program once linked. */
    glDeleteShader(v);
    glDeleteShader(f);
    if (!ok) {
        char log[512];

        glGetProgramInfoLog(p, sizeof(log), NULL, log);
        fprintf(stderr, "v4l2stateless: gpu: link failed: %s\n", log);
        glDeleteProgram(p);
        return 0;
    }
    return p;
}

static EGLImageKHR gpu_image_r8(int fd, uint32_t w, uint32_t h, uint32_t pitch)
{
    EGLint attr[] = {
        EGL_WIDTH, (EGLint)w,
        EGL_HEIGHT, (EGLint)h,
        EGL_LINUX_DRM_FOURCC_EXT, DRM_FORMAT_R8,
        EGL_DMA_BUF_PLANE0_FD_EXT, fd,
        EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0,
        EGL_DMA_BUF_PLANE0_PITCH_EXT, (EGLint)pitch,
        EGL_NONE,
    };

    return g_create_image(g_gpu.dpy, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT,
                          (EGLClientBuffer)NULL, attr);
}

static GLuint gpu_texture(EGLImageKHR img)
{
    GLuint t = 0;

    glGenTextures(1, &t);
    if (!t)
        return 0;
    glBindTexture(GL_TEXTURE_2D, t);
    g_image_target_texture(GL_TEXTURE_2D, img);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    return t;
}

/* Caller holds g_gpu_lock. */
static int gpu_init_locked(void)
{
    struct gbm_device *dev;
    EGLint maj = 0, min = 0, ncfg = 0;
    const char *renderer = NULL;
    static const EGLint cfg_attr[] = {
        EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
        EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
        EGL_NONE
    };
    static const EGLint ctx_attr[] = {
        EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE
    };

    if (g_gpu.state > 0)
        return 0;
    if (g_gpu.state < 0)
        return -1;

    dev = v4l2sl_gbm_device_ref();
    if (!dev) {
        g_gpu.state = -1;
        return -1;
    }
    g_create_image = (PFNEGLCREATEIMAGEKHRPROC)
        eglGetProcAddress("eglCreateImageKHR");
    g_destroy_image = (PFNEGLDESTROYIMAGEKHRPROC)
        eglGetProcAddress("eglDestroyImageKHR");
    g_get_platform_display = (PFNEGLGETPLATFORMDISPLAYEXTPROC)
        eglGetProcAddress("eglGetPlatformDisplayEXT");
    g_image_target_texture = (PFNGLEGLIMAGETARGETTEXTURE2DOESPROC)
        eglGetProcAddress("glEGLImageTargetTexture2DOES");
    if (!g_create_image || !g_destroy_image || !g_get_platform_display ||
        !g_image_target_texture) {
        fprintf(stderr, "v4l2stateless: gpu: EGL/GL extension entry points "
                        "missing\n");
        g_gpu.state = -1;
        return -1;
    }

    g_gpu.dpy = g_get_platform_display(EGL_PLATFORM_GBM_KHR, dev, NULL);
    if (g_gpu.dpy == EGL_NO_DISPLAY || !eglInitialize(g_gpu.dpy, &maj, &min)) {
        fprintf(stderr, "v4l2stateless: gpu: no EGL display on the gbm device "
                        "(0x%x)\n", eglGetError());
        g_gpu.dpy = EGL_NO_DISPLAY;
        g_gpu.state = -1;
        return -1;
    }
    if (!eglBindAPI(EGL_OPENGL_ES_API)) {
        fprintf(stderr, "v4l2stateless: gpu: eglBindAPI failed\n");
        g_gpu.state = -1;
        return -1;
    }
    g_gpu.cfg = NULL;
    if (eglChooseConfig(g_gpu.dpy, cfg_attr, &g_gpu.cfg, 1, &ncfg) && ncfg) {
        static const EGLint pb_attr[] = {
            EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE
        };

        g_gpu.surf = eglCreatePbufferSurface(g_gpu.dpy, g_gpu.cfg, pb_attr);
    }
    g_gpu.ctx = g_gpu.cfg
                    ? eglCreateContext(g_gpu.dpy, g_gpu.cfg, EGL_NO_CONTEXT,
                                       ctx_attr)
                    : EGL_NO_CONTEXT;
    if (g_gpu.ctx == EGL_NO_CONTEXT) {
        /* No config picked (surfaceless panfrost): configless context. */
        static const EGLint ca[] = {
            EGL_CONTEXT_CLIENT_VERSION, 3,
            EGL_CONTEXT_MAJOR_VERSION_KHR, 3,
            EGL_NONE
        };

        g_gpu.ctx = eglCreateContext(g_gpu.dpy, (EGLConfig)EGL_NO_CONFIG_KHR,
                                     EGL_NO_CONTEXT, ca);
    }
    if (g_gpu.ctx == EGL_NO_CONTEXT ||
        !eglMakeCurrent(g_gpu.dpy, g_gpu.surf, g_gpu.surf, g_gpu.ctx)) {
        fprintf(stderr, "v4l2stateless: gpu: no EGL context (0x%x)\n",
                eglGetError());
        g_gpu.state = -1;
        return -1;
    }
    g_gpu.prog = gpu_program();
    if (!g_gpu.prog) {
        g_gpu.state = -1;
        return -1;
    }
    g_gpu.u_y = glGetUniformLocation(g_gpu.prog, "u_y");
    g_gpu.u_uv = glGetUniformLocation(g_gpu.prog, "u_uv");
    g_gpu.u_tc = glGetUniformLocation(g_gpu.prog, "u_tc");
    g_gpu.u_ah = glGetUniformLocation(g_gpu.prog, "u_ah");
    glGenVertexArrays(1, &g_gpu.vao);
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &g_gpu.max_tex);
    renderer = (const char *)glGetString(GL_RENDERER);
    g_gpu.state = 1;
    fprintf(stderr, "v4l2stateless: gpu: de-tile ready on %s (GLES3)\n",
            renderer ? renderer : "unknown renderer");
    return 0;
}

/* The GL thread only: delete the objects of tombstoned entries. The context
 * is current here, so these deletions actually happen. Caller holds
 * g_gpu_lock (gpu_job() holds it for the whole job). */
static void gpu_sweep_dead_locked(void)
{
    for (int i = 0; i < DST_ENTRIES; i++) {
        struct dst_entry *e = &g_gpu.dst[i];

        if (e->bo || (!e->fbo && !e->tex && e->img == EGL_NO_IMAGE_KHR))
            continue;
        if (e->fbo)
            glDeleteFramebuffers(1, &e->fbo);
        if (e->tex)
            glDeleteTextures(1, &e->tex);
        if (e->img != EGL_NO_IMAGE_KHR && g_gpu.dpy != EGL_NO_DISPLAY)
            g_destroy_image(g_gpu.dpy, e->img);
        memset(e, 0, sizeof(*e));
    }
    for (int i = 0; i < g_gpu.src_cap; i++) {
        struct src_entry *e = &g_gpu.src[i];

        if (e->ctx || (!e->tex && e->img == EGL_NO_IMAGE_KHR))
            continue;
        if (e->tex)
            glDeleteTextures(1, &e->tex);
        if (e->img != EGL_NO_IMAGE_KHR && g_gpu.dpy != EGL_NO_DISPLAY)
            g_destroy_image(g_gpu.dpy, e->img);
        memset(e, 0, sizeof(*e));
        e->buf_index = -1;
        e->plane = -1;
    }
}

/* Caller holds g_gpu_lock. Returns the FBO for this bo, importing it once. */
static GLuint gpu_dst_fbo(struct v4l2sl_surface *s, int bo_fd)
{
    uint32_t stride = s->gbm_stride;
    uint32_t rows = s->bo_uv_rows + (s->bo_uv_rows + 1) / 2;
    struct dst_entry *e = NULL;

    for (int i = 0; i < DST_ENTRIES; i++) {
        struct dst_entry *c = &g_gpu.dst[i];

        if (c->bo == s->gbm_bo && c->stride == stride && c->rows == rows) {
            e = c;
            break;
        }
    }
    if (!e) {
        /* Reuse the next slot; drop whatever image it held. */
        e = &g_gpu.dst[g_gpu.dst_next];
        g_gpu.dst_next = (g_gpu.dst_next + 1) % DST_ENTRIES;
        if (e->fbo)
            glDeleteFramebuffers(1, &e->fbo);
        if (e->tex)
            glDeleteTextures(1, &e->tex);
        if (e->img != EGL_NO_IMAGE_KHR)
            g_destroy_image(g_gpu.dpy, e->img);
        memset(e, 0, sizeof(*e));
        e->bo = s->gbm_bo;
        e->stride = stride;
        e->rows = rows;
        e->img = gpu_image_r8(bo_fd, stride, rows, stride);
        if (e->img == EGL_NO_IMAGE_KHR)
            return 0;
        e->tex = gpu_texture(e->img);
        if (!e->tex)
            return 0;
        glGenFramebuffers(1, &e->fbo);
        glBindFramebuffer(GL_FRAMEBUFFER, e->fbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                               GL_TEXTURE_2D, e->tex, 0);
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) !=
            GL_FRAMEBUFFER_COMPLETE) {
            fprintf(stderr, "v4l2stateless: gpu: incomplete FBO for the bo\n");
            return 0;
        }
    } else {
        glBindFramebuffer(GL_FRAMEBUFFER, e->fbo);
    }
    return e->fbo;
}

/* Caller holds g_gpu_lock, on the GL thread with the context current. Returns
 * a zeroed slot: a free one if there is one, else a newly opened one while the
 * table can still grow, else (at SRC_ENTRIES_MAX) the next slot of a ring,
 * whose old objects are deleted here. */
static struct src_entry *gpu_src_alloc_locked(void)
{
    struct src_entry *e;

    if (!g_gpu.src_cap)
        g_gpu.src_cap = SRC_ENTRIES_INIT;
    for (;;) {
        for (int i = 0; i < g_gpu.src_cap; i++) {
            e = &g_gpu.src[i];
            if (!e->ctx && !e->tex && e->img == EGL_NO_IMAGE_KHR) {
                memset(e, 0, sizeof(*e));
                return e;
            }
        }
        if (g_gpu.src_cap >= SRC_ENTRIES_MAX)
            break;
        g_gpu.src_cap += SRC_ENTRIES_GROW;
        if (g_gpu.src_cap > SRC_ENTRIES_MAX)
            g_gpu.src_cap = SRC_ENTRIES_MAX;
    }
    e = &g_gpu.src[g_gpu.src_next];
    g_gpu.src_next = (g_gpu.src_next + 1) % g_gpu.src_cap;
    if (e->tex)
        glDeleteTextures(1, &e->tex);
    if (e->img != EGL_NO_IMAGE_KHR)
        g_destroy_image(g_gpu.dpy, e->img);
    memset(e, 0, sizeof(*e));
    return e;
}

/* Caller holds g_gpu_lock (GL thread, context current). Returns the cached
 * texture for this capture plane, importing the dma-buf once per slot. */
static GLuint gpu_src_texture(struct v4l2sl_context *ctx, int buf_index,
                              int plane, int fd, uint32_t width,
                              uint32_t tiles)
{
    struct src_entry *e = NULL;

    if (!ctx || buf_index < 0)
        return 0;
    for (int i = 0; i < g_gpu.src_cap; i++) {
        struct src_entry *c = &g_gpu.src[i];

        if (c->ctx == ctx && c->buf_index == buf_index &&
            c->plane == plane && c->tiles == tiles) {
            e = c;
            break;
        }
    }
    if (!e) {
        /* A miss needs the plane's dma-buf; the caller only exports it then
         * (otherwise this is 2 EXPBUF ioctls per frame for images it has). */
        if (fd < 0) {
            V4L2SL_LOG_LIMITED(&site_gpu_src_miss,
                               "source miss plane=%d buf=%d (no fd)\n",
                               plane, buf_index);
            return 0;
        }
        e = gpu_src_alloc_locked();
        e->ctx = ctx;
        e->buf_index = buf_index;
        e->plane = plane;
        e->tiles = tiles;
        e->img = gpu_image_r8(fd, width, tiles, width);
        if (e->img == EGL_NO_IMAGE_KHR) {
            e->ctx = NULL;
            e->buf_index = -1;
            e->plane = -1;
            return 0;
        }
        e->tex = gpu_texture(e->img);
        if (!e->tex) {
            g_destroy_image(g_gpu.dpy, e->img);
            e->img = EGL_NO_IMAGE_KHR;
            e->ctx = NULL;
            e->buf_index = -1;
            e->plane = -1;
            return 0;
        }
    }
    return e->tex;
}

/*
 * Publish the fence instead of waiting for it.
 *
 * Nothing orders a consumer after this job: the de-tile runs on a private
 * EGL display (its own DRM fd), so panfrost does not serialise the client's
 * draws behind it, and panfrost's sampler ignores the reservation fence. A
 * client sampling the bo at this instant can see half-written rows; in
 * practice the exposure is covered by display latency - Chromium exports the
 * bo once and composites it at the earliest a vsync later (measured: 22
 * vaSyncSurface calls per session, none per frame), far longer than the
 * 0.5-1 ms the shader needs.
 *
 * Waiting here instead serialises the decode thread on the GPU. That costs a
 * little with one stream and a lot with several, because the GL thread is
 * shared: two 1080p60 windows advance 8.3-9.0 s of media per 10 s with the
 * async handoff, 7.5 s when the job runs inline (V4L2SL_DETILE_ASYNC=0), and
 * 5.1-6.5 s when the fence is waited for as well (frame drops 2.6/15 % ->
 * 6.1/25 %). Both knobs exist to measure that trade-off; the default is
 * asynchronous on purpose.
 *
 * The fence is still exported and attached to the bo's reservation object so
 * kernel-mediated users (CPU readback via dma_buf_begin_cpu_access, KMS) wait
 * properly, and a copy is kept on the surface for the CPU paths panfrost does
 * not order for us (gbm_bo_map does not wait).
 */
static int gpu_publish_write_fence(struct v4l2sl_surface *s, int bo_fd,
                                   double *wait_ms)
{
    struct dma_buf_export_sync_file ex = {
        .flags = DMA_BUF_SYNC_WRITE,
        .fd = -1,
    };
    if (ioctl(bo_fd, DMA_BUF_IOCTL_EXPORT_SYNC_FILE, &ex) < 0 || ex.fd < 0) {
        fprintf(stderr, "v4l2stateless: gpu: no write fence on the bo: %s\n",
                strerror(errno));
        if (ex.fd >= 0)
            close(ex.fd);
        return -1;
    }
    {
        struct dma_buf_import_sync_file im = {
            .flags = DMA_BUF_SYNC_READ | DMA_BUF_SYNC_WRITE,
            .fd = ex.fd,
        };

        /* Best effort: an importer that ignores reservation fences is already
         * covered by GPU ordering. */
        if (ioctl(bo_fd, DMA_BUF_IOCTL_IMPORT_SYNC_FILE, &im) < 0 &&
            getenv("V4L2SL_PROFILE"))
            fprintf(stderr, "v4l2stateless: gpu: fence attach failed: %s\n",
                    strerror(errno));
    }
    /* The previous fence for this surface was already reaped by the pull
     * thread or is being replaced here; steal it so only one of them closes. */
    {
        int old = gpu_take_fence_locked(s);

        if (old >= 0)
            close(old);
    }
    s->gpu_fence_fd = ex.fd;
    gpu_track_fenced_locked(s);
    *wait_ms = 0.0;
    return 0;
}

/* Block until the GPU has finished writing this surface's bo. Only for CPU
 * access to the pixels (readback/memfd refill/destroy), never for the
 * per-frame handoff. */
/* Called before a capture slot goes back to the decoder: if a GPU job is
 * still reading it, wait for that job. Cheap when the job already finished
 * (poll on a signalled fence). */
void v4l2sl_gpu_wait_capture(struct v4l2sl_context *ctx, int buf_index)
{
    struct v4l2sl_surface *hit[V4L2SL_MAX_CAPTURE_BUFS];
    int n = 0;

    if (!ctx || buf_index < 0)
        return;
    pthread_mutex_lock(&g_gpu_lock);
    for (int i = 0; i < V4L2SL_MAX_CAPTURE_BUFS; i++) {
        struct v4l2sl_surface *s = ctx->fenced[i];

        /* The table is per context, so the slot index alone is unique: two
         * contexts both have a slot N, and a shared table keying on the
         * index let one context reap the other's fence while its own job was
         * still reading the buffer. */
        if (s && s->buf_index == buf_index)
            hit[n++] = s;
    }
    pthread_mutex_unlock(&g_gpu_lock);
    for (int i = 0; i < n; i++)
        v4l2sl_gpu_wait_surface(hit[i]);
}

void v4l2sl_gpu_wait_surface(struct v4l2sl_surface *s)
{
    int fd;

    if (!s)
        return;
    pthread_mutex_lock(&g_gpu_lock);
    fd = gpu_take_fence_locked(s);
    pthread_mutex_unlock(&g_gpu_lock);
    if (fd >= 0)
        gpu_poll_close(fd, "bo");
}

/* Nonblocking counterpart of v4l2sl_gpu_wait_surface: is the GPU still writing
 * this surface's bo? 1 when a fence is outstanding, 0 otherwise. The GPU lock is
 * held across the zero-timeout poll so the fence fd cannot be recycled; the
 * fence is not consumed (vaSyncSurface still waits for and closes it). */
int v4l2sl_gpu_fence_pending(const struct v4l2sl_surface *s)
{
    struct pollfd pf;
    int fd, r;

    if (!s)
        return 0;
    pthread_mutex_lock(&g_gpu_lock);
    fd = s->gpu_fence_fd;
    if (fd <= 2) {           /* no fence (same guard gpu_take_fence_locked uses) */
        pthread_mutex_unlock(&g_gpu_lock);
        return 0;
    }
    pf.fd = fd;
    pf.events = POLLIN;
    do {
        r = poll(&pf, 1, 0);
    } while (r < 0 && errno == EINTR);
    pthread_mutex_unlock(&g_gpu_lock);
    return r <= 0;
}

/* Reap every outstanding write fence. Called when the decoder's buffers are
 * about to be freed or renegotiated: the GPU may still be reading them. */
void v4l2sl_gpu_wait_pending(struct v4l2sl_context *ctx)
{
    struct v4l2sl_surface *pending[V4L2SL_MAX_CAPTURE_BUFS];
    int n = 0;

    if (!ctx)
        return;
    pthread_mutex_lock(&g_gpu_lock);
    for (int i = 0; i < V4L2SL_MAX_CAPTURE_BUFS; i++) {
        pending[i] = ctx->fenced[i];
        ctx->fenced[i] = NULL;
    }
    pthread_mutex_unlock(&g_gpu_lock);
    for (int i = 0; i < V4L2SL_MAX_CAPTURE_BUFS; i++)
        if (pending[i])
            n++;
    if (!n)
        return;
    for (int i = 0; i < V4L2SL_MAX_CAPTURE_BUFS; i++)
        if (pending[i]) {
            int fd;

            pthread_mutex_lock(&g_gpu_lock);
            fd = gpu_take_fence_locked(pending[i]);
            pthread_mutex_unlock(&g_gpu_lock);
            if (fd >= 0)
                gpu_poll_close(fd, "teardown");
        }
}

/* A surface is going away: drop everything that points at it, so a recycled
 * struct or a stale capture-slot entry can never close an unrelated fd. */
void v4l2sl_gpu_forget_surface(struct v4l2sl_surface *s)
{
    int fd;

    if (!s)
        return;
    pthread_mutex_lock(&g_gpu_lock);
    fd = gpu_take_fence_locked(s);
    pthread_mutex_unlock(&g_gpu_lock);
    if (fd >= 0)
        gpu_poll_close(fd, "surface destroy");
}

int v4l2sl_gpu_usable(void)
{
    /* state < 0: bring-up already failed (probe or first job). Cheap enough
     * for the per-frame path; the probe is what makes the state known before
     * a tier is chosen. */
    return !g_gpu_failed && g_gpu.state >= 0;
}

static int gpu_job(struct v4l2sl_surface *s, int y_fd, int uv_fd);

/*
 * Persistent GL thread. The async de-tile worker is created per frame, and
 * binding an EGL context on a fresh thread each time costs ~1 ms of CPU in
 * EGL/gallium TLS setup — as much as the de-tile itself. One long-lived
 * thread costs one handoff per job instead.
 */
static struct {
    pthread_t th;
    pthread_mutex_t lock;
    pthread_cond_t work;
    pthread_cond_t done;
    int started;
    int quit;
    int stopping;           /* fini is running: refuse new jobs */
    int posted;
    int finished;
    int rc;
    struct v4l2sl_surface *s;
    int y_fd;
    int uv_fd;
} g_req = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .work = PTHREAD_COND_INITIALIZER,
    .done = PTHREAD_COND_INITIALIZER,
    .y_fd = -1,
    .uv_fd = -1,
};

/*
 * Delete every GL object and the EGL display. GL thread only, with the
 * context current: deleting from any other thread fails with EGL_BAD_ACCESS
 * and the glDelete* calls then silently do nothing, leaking the objects.
 * Called with g_req.lock released, on the way out of gpu_thread_main().
 */
static void gpu_teardown_gl(void)
{
    pthread_mutex_lock(&g_gpu_lock);
    if (g_gpu.dpy == EGL_NO_DISPLAY) {
        pthread_mutex_unlock(&g_gpu_lock);
        return;
    }
    for (int i = 0; i < DST_ENTRIES; i++) {
        struct dst_entry *e = &g_gpu.dst[i];

        if (e->fbo)
            glDeleteFramebuffers(1, &e->fbo);
        if (e->tex)
            glDeleteTextures(1, &e->tex);
        if (e->img != EGL_NO_IMAGE_KHR)
            g_destroy_image(g_gpu.dpy, e->img);
        memset(e, 0, sizeof(*e));
    }
    for (int i = 0; i < SRC_ENTRIES_MAX; i++) {
        struct src_entry *e = &g_gpu.src[i];

        if (e->tex)
            glDeleteTextures(1, &e->tex);
        if (e->img != EGL_NO_IMAGE_KHR)
            g_destroy_image(g_gpu.dpy, e->img);
        memset(e, 0, sizeof(*e));
        e->buf_index = -1;
        e->plane = -1;
    }
    if (g_gpu.vao)
        glDeleteVertexArrays(1, &g_gpu.vao);
    if (g_gpu.prog)
        glDeleteProgram(g_gpu.prog);
    eglMakeCurrent(g_gpu.dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    if (g_gpu.ctx != EGL_NO_CONTEXT)
        eglDestroyContext(g_gpu.dpy, g_gpu.ctx);
    if (g_gpu.surf != EGL_NO_SURFACE)
        eglDestroySurface(g_gpu.dpy, g_gpu.surf);
    eglTerminate(g_gpu.dpy);
    memset(&g_gpu, 0, sizeof(g_gpu));
    g_gpu_failed = 0;
    pthread_mutex_unlock(&g_gpu_lock);
    if (getenv("V4L2SL_PROFILE"))
        fprintf(stderr, "v4l2stateless: gpu: teardown done (GL objects, "
                        "EGL display released)\n");
}

static void *gpu_thread_main(void *arg)
{
    (void)arg;
    /* Named so it is identifiable in top/gdb and so teardown can be checked
     * for (the Mesa threads EGL starts have their own names). */
    pthread_setname_np(pthread_self(), "v4l2sl-gpu");
    pthread_mutex_lock(&g_req.lock);
    for (;;) {
        while (!g_req.posted && !g_req.quit)
            pthread_cond_wait(&g_req.work, &g_req.lock);
        if (g_req.quit)
            break;
        pthread_mutex_unlock(&g_req.lock);
        g_req.rc = gpu_job(g_req.s, g_req.y_fd, g_req.uv_fd);
        pthread_mutex_lock(&g_req.lock);
        /* Clearing `posted` is the completion ack: the caller may not touch
         * the job fields (or the fds) until it sees it. */
        g_req.posted = 0;
        g_req.finished = 1;
        pthread_cond_signal(&g_req.done);
    }
    pthread_mutex_unlock(&g_req.lock);
    /* The context is current on this thread, so this is the only place the
     * GL objects can actually be deleted. */
    gpu_teardown_gl();
    return NULL;
}

/*
 * One dispatcher at a time. g_req carries a single job and a single "done"
 * flag, so two contexts posting concurrently would have one of them wake on
 * the other's completion and take g_req.rc - a good frame reported as failed
 * (or the reverse), which shows up as constant spurious fallbacks. The GL
 * thread is the real serialisation point anyway, so ordering the posters
 * costs nothing. (While the async de-tile slot was global there was only ever
 * one poster, which is why this never bit before.)
 */
static pthread_mutex_t g_dispatch_lock = PTHREAD_MUTEX_INITIALIZER;

/* Post a job (s == NULL: a probe) to the GL thread and wait for it. Takes
 * ownership of the fds when there are any. */
static int gpu_dispatch(struct v4l2sl_surface *s, int y_fd, int uv_fd)
{
    int rc = -1;

    pthread_mutex_lock(&g_dispatch_lock);
    pthread_mutex_lock(&g_req.lock);
    if (g_req.stopping) {
        /* fini is joining the thread: a job posted now would never run. */
        pthread_mutex_unlock(&g_req.lock);
        goto out;
    }
    if (!g_req.started) {
        if (pthread_create(&g_req.th, NULL, gpu_thread_main, NULL) != 0) {
            /* No thread: run it here rather than dropping the frame. This
             * function owns both fds on every path, so they are closed at
             * out; gpu_job() deliberately leaves them to its caller. */
            pthread_mutex_unlock(&g_req.lock);
            rc = gpu_job(s, y_fd, uv_fd);
            goto out;
        }
        g_req.started = 1;
    }
    while (g_req.posted)
        pthread_cond_wait(&g_req.done, &g_req.lock);
    g_req.s = s;
    g_req.y_fd = y_fd;
    g_req.uv_fd = uv_fd;
    g_req.finished = 0;
    g_req.posted = 1;
    pthread_cond_signal(&g_req.work);
    while (!g_req.finished)
        pthread_cond_wait(&g_req.done, &g_req.lock);
    rc = g_req.rc;
    pthread_mutex_unlock(&g_req.lock);
out:
    pthread_mutex_unlock(&g_dispatch_lock);
    if (y_fd >= 0)
        close(y_fd);
    if (uv_fd >= 0)
        close(uv_fd);
    /* A/B escape hatch: block here (not in the GL thread, which holds the
     * lock) to reproduce the pre-pipelined handoff. */
    if (rc == 0 && s && gpu_wait_wanted())
        v4l2sl_gpu_wait_surface(s);
    return rc;
}

int v4l2sl_gpu_detile(struct v4l2sl_surface *s, int y_fd, int uv_fd)
{
    /* -1/-1 means both planes are already imported for this slot: there is
     * nothing to export and the caller owns no fds. */
    if (!s || !s->gbm_bo || y_fd < -1 || uv_fd < -1 ||
        (y_fd < 0) != (uv_fd < 0))
        goto fail;
    return gpu_dispatch(s, y_fd, uv_fd);
fail:
    if (y_fd >= 0)
        close(y_fd);
    if (uv_fd >= 0)
        close(uv_fd);
    return -1;
}

/*
 * Is the GPU de-tile actually available here? Choosing a tier must not assume
 * it: bring the path up on the GL thread exactly as the first job would, and
 * cache the answer. Cheap after the first call, and it also warms the context,
 * so a tier that is chosen is a tier that has proved it initialises.
 */
int v4l2sl_gpu_probe(void)
{
    int rc;

    pthread_mutex_lock(&g_gpu_lock);
    if (g_gpu.state > 0) {
        rc = !g_gpu_failed;
        pthread_mutex_unlock(&g_gpu_lock);
        return rc;
    }
    if (g_gpu.state < 0) {
        pthread_mutex_unlock(&g_gpu_lock);
        return 0;
    }
    pthread_mutex_unlock(&g_gpu_lock);
    return gpu_dispatch(NULL, -1, -1) == 0;
}

/* One de-tile job. Runs on the persistent GL thread (see gpu_dispatch) so
 * the EGL/gallium per-thread state is paid once per process, not per frame:
 * a fresh thread costs ~1 ms of CPU, which alone would cancel the win over
 * the CPU de-tiler. */
static int gpu_job(struct v4l2sl_surface *s, int y_fd, int uv_fd)
{
    struct timespec ts;
    double t0c;

    if (!s) {
        /* Probe: bring the path up (EGL display, context, shader) and report
         * whether it works, without drawing. Called through the same GL thread
         * as a real job so the context ends up current where the draws will
         * happen; the answer is cached in g_gpu.state by gpu_init_locked(). */
        int r;

        pthread_mutex_lock(&g_gpu_lock);
        r = gpu_init_locked() == 0 ? 0 : -1;
        pthread_mutex_unlock(&g_gpu_lock);
        return r;
    }

    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    t0c = ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;

    uint32_t cap_stride, ah, tiles, aw;
    GLuint ty = 0, tu = 0, fbo;
    int bo_fd = -1, rc = -1, attempted = 0, transient = 0, geom = 0;
    double wait_ms = 0.0;
    double t0, t_makecur = 0.0, t_import = 0.0, t_draw = 0.0;

    if (!s || !s->gbm_bo || y_fd < -1 || uv_fd < -1 ||
        (y_fd < 0) != (uv_fd < 0))
        goto out;
    cap_stride = s->stride;
    ah = s->bo_uv_rows ? s->bo_uv_rows : s->aligned_h;
    /* The shader indexes tiles by (stride/16, aligned_h/32); a plane that is
     * not a whole number of tiles cannot be de-tiled this way. */
    if (!cap_stride || !ah || cap_stride % 16 || ah % 32 || s->gbm_stride < 16)
        goto out;
    /* The de-tile reads ah luma rows from the capture plane. The capture plane
     * is the negotiated MM21 buffer, whose height is the owning context's
     * cap_height - not the surface's aligned_h stamp, which can be a stale
     * pre-negotiation value (raw surface height). A bo taller than the capture
     * would read past it, so refuse the job. */
    uint32_t cap_h = s->capture_owner ? s->capture_owner->cap_height
                                      : s->aligned_h;
    if (ah > cap_h)
        goto out;
    tiles = (cap_stride / 16) * (ah / 32);
    /* Never write past the bo's row stride, and never read past the source
     * tile columns. */
    aw = s->gbm_stride < cap_stride ? s->gbm_stride : cap_stride;
    if (aw < 16)
        goto out;

    pthread_mutex_lock(&g_gpu_lock);
    attempted = 1;
    if (gpu_init_locked() < 0 || g_gpu_failed)
        goto unlock;
    /* Only this thread ever binds the context, and it stays bound across
     * jobs: tearing the binding down per job costs more than the de-tile. */
    t0 = gpu_now_ms();
    if (eglGetCurrentContext() != g_gpu.ctx &&
        !eglMakeCurrent(g_gpu.dpy, g_gpu.surf, g_gpu.surf, g_gpu.ctx))
        goto unlock;
    t_makecur = gpu_now_ms() - t0;

    /* The source image is `tiles` rows tall (512/256 wide). A capture whose
     * tile count exceeds the GL texture limit can't be imported; refuse the
     * job rather than fail the draw. Not a GPU fault, so it must not take the
     * one-strike HW->SW fallback. */
    if (g_gpu.max_tex > 0 && tiles > (uint32_t)g_gpu.max_tex) {
        geom = 1;
        goto unlock;
    }

    /* Delete the objects of surfaces destroyed since the last job; this is the
     * only thread where the context is current. */
    gpu_sweep_dead_locked();
    /* A stale error from an earlier job must not be read as this draw's. */
    while (glGetError() != GL_NO_ERROR)
        ;
    t0 = gpu_now_ms();
    ty = gpu_src_texture(s->capture_owner, s->buf_index, 0, y_fd, 512, tiles);
    tu = gpu_src_texture(s->capture_owner, s->buf_index, 1, uv_fd, 256, tiles);
    t_import = gpu_now_ms() - t0;
    if (!ty || !tu) {
        /* Transient only if every failing plane is a no-fd cache miss (its
         * entry was evicted between the sources_ready check and this job --
         * multi-stream ring pressure); a failing plane that did carry an fd
         * is a genuine import fault. The next frame re-exports and recovers,
         * so a transient miss must not trip the one-strike HW->SW fallback. */
        transient = (!ty ? y_fd < 0 : 1) && (!tu ? uv_fd < 0 : 1);
        /* A no-fd miss is already reported by gpu_src_texture() through the
         * rate-limited gpu-src-miss site; printing here too spammed once per
         * frame while a transient miss lasted. */
        if (!transient)
            fprintf(stderr, "v4l2stateless: gpu: plane import failed (y=%d "
                            "u=%d err=0x%x tid=%lu)\n",
                    y_fd, uv_fd, eglGetError(),
                    (unsigned long)pthread_self());
        goto release;
    }
    bo_fd = gbm_bo_get_fd(s->gbm_bo);
    if (!ty || !tu || bo_fd < 0)
        goto release;
    fbo = gpu_dst_fbo(s, bo_fd);
    if (!fbo)
        goto release;

    t0 = gpu_now_ms();
    glUseProgram(g_gpu.prog);
    glBindVertexArray(g_gpu.vao);
    glUniform1i(g_gpu.u_y, 0);
    glUniform1i(g_gpu.u_uv, 1);
    glUniform1i(g_gpu.u_tc, (GLint)(cap_stride / 16));
    glUniform1i(g_gpu.u_ah, (GLint)ah);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, ty);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, tu);
    glViewport(0, 0, (GLsizei)aw, (GLsizei)(ah + ah / 2));
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glFlush();
    t_draw = gpu_now_ms() - t0;
    if (glGetError() != GL_NO_ERROR) {
        fprintf(stderr, "v4l2stateless: gpu: GL error during the draw\n");
        goto release;
    }
    if (gpu_publish_write_fence(s, bo_fd, &wait_ms) < 0)
        goto release;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    rc = 0;

release:
    /* ty/tu are cached per capture slot and live on past this job. */
    glBindTexture(GL_TEXTURE_2D, 0);
    glUseProgram(0);
unlock:
    pthread_mutex_unlock(&g_gpu_lock);
    if (rc < 0 && attempted && !g_gpu_failed) {
        V4L2SL_LOG_LIMITED(&site_gpu_job_failed, "gpu job failed (rc=%d)\n", rc);
        if (geom) {
            /* Bad geometry (bo taller than the capture, or the source image
             * over the texture limit): not a GPU fault. This frame is lost
             * and the caller rewrites it in software; the GPU path stays
             * enabled for valid surfaces. */
            V4L2SL_LOG_LIMITED(&site_detile_fallback,
                               "geometry refused; software de-tile\n");
        } else if (transient) {
            /* Cache miss with no fd: the entry was evicted between the
             * sources_ready check and this job. Keep the GPU path enabled --
             * the next frame re-exports and recovers. This frame is lost. */
            V4L2SL_LOG_LIMITED(&site_detile_fallback,
                               "transient source miss (y=%d u=%d); "
                               "frame lost, GPU path kept\n", y_fd, uv_fd);
        } else {
            /* One strike: the session drops to the software de-tile, and the
             * caller rewrites this same bo synchronously. Rare and serious,
             * so it is counted but printed unconditionally, not rate-limited. */
            g_gpu_failed = 1;
            v4l2sl_logsite_count(&site_detile_fallback);
            if (g_gpu.state > 0)
                v4l2sl_log("de-tile HW->SW (gpu job failed; software de-tile "
                           "from now on)\n");
        }
    }
out:
    /* The fds belong to the caller: it keeps them open until the job has
     * finished and closes them itself (single-threaded ownership). */
    if (bo_fd >= 0)
        close(bo_fd);
    if (getenv("V4L2SL_PROFILE") && rc == 0) {
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
        fprintf(stderr, "v4l2stateless: gpu job: makecur %.2f import %.2f "
                        "draw %.2f fence %.2f wall, cpu %.2f ms\n",
                t_makecur, t_import, t_draw, wait_ms,
                (ts.tv_sec * 1e3 + ts.tv_nsec / 1e6) - t0c);
    }
    return rc;
}

/*
 * True when both source planes of this capture slot are already imported for
 * the expected tile geometry, so the caller can skip EXPBUF for the frame.
 * Same key as gpu_src_texture() - (ctx, buf_index, plane, tiles) - and a
 * capture renegotiation tombstones the entries via
 * v4l2sl_gpu_forget_capture(), so a hit means the dma-bufs are unchanged.
 */
int v4l2sl_gpu_sources_ready(struct v4l2sl_context *ctx, int buf_index,
                             uint32_t stride, uint32_t aligned_h)
{
    uint32_t tiles;
    int found = 0;

    if (!ctx || buf_index < 0 || !stride || !aligned_h ||
        stride % 16 || aligned_h % 32)
        return 0;
    tiles = (stride / 16) * (aligned_h / 32);
    pthread_mutex_lock(&g_gpu_lock);
    for (int plane = 0; plane < 2; plane++) {
        for (int i = 0; i < g_gpu.src_cap; i++) {
            struct src_entry *e = &g_gpu.src[i];

            if (e->ctx == ctx && e->buf_index == buf_index &&
                e->plane == plane && e->tiles == tiles && e->tex &&
                e->img != EGL_NO_IMAGE_KHR) {
                found++;
                break;
            }
        }
    }
    pthread_mutex_unlock(&g_gpu_lock);
    return found == 2;
}

void v4l2sl_gpu_forget_bo(struct gbm_bo *bo)
{
    pthread_mutex_lock(&g_gpu_lock);
    for (int i = 0; i < DST_ENTRIES; i++) {
        struct dst_entry *e = &g_gpu.dst[i];

        if (e->bo != bo)
            continue;
        /* Tombstone: clear the key so a recycled allocation cannot match this
         * entry, but keep the GL names. Deleting them here cannot work - the
         * context belongs to the GL thread, and eglMakeCurrent() from another
         * thread fails with EGL_BAD_ACCESS, after which glDelete* is a silent
         * no-op (and the memset below would drop the names for good, leaking
         * the FBO, the texture and - through it - the bo's memory).
         * gpu_sweep_dead_locked() deletes them on the GL thread instead. */
        e->bo = NULL;
    }
    pthread_mutex_unlock(&g_gpu_lock);
}

/* The capture pool's dma-bufs are going away (context release, capture
 * renegotiation): tombstone this context's cached source images so the GL
 * thread can delete them. A decode reset keeps the pool, so it must not
 * call this. */
void v4l2sl_gpu_forget_capture(struct v4l2sl_context *ctx)
{
    if (!ctx)
        return;
    pthread_mutex_lock(&g_gpu_lock);
    for (int i = 0; i < g_gpu.src_cap; i++) {
        struct src_entry *e = &g_gpu.src[i];

        if (e->ctx == ctx)
            e->ctx = NULL;
    }
    pthread_mutex_unlock(&g_gpu_lock);
}

void v4l2sl_gpu_fini(void)
{
    /* Stop the GL thread; it deletes its own GL objects and EGL display on
     * the way out (see gpu_teardown_gl). `stopping` keeps a caller that is
     * already inside gpu_detile() from posting a job nobody will run. */
    pthread_mutex_lock(&g_req.lock);
    if (g_req.started) {
        g_req.stopping = 1;
        g_req.quit = 1;
        pthread_cond_signal(&g_req.work);
        pthread_mutex_unlock(&g_req.lock);
        pthread_join(g_req.th, NULL);
        pthread_mutex_lock(&g_req.lock);
        g_req.started = 0;
        g_req.quit = 0;
        g_req.stopping = 0;
    }
    pthread_mutex_unlock(&g_req.lock);

    /* Fences are per context now and every context reaped its own on the way
     * out (v4l2sl_gpu_wait_pending(ctx) in release_context_device), so there
     * is nothing to poll here. */
    pthread_mutex_lock(&g_gpu_lock);
    memset(&g_gpu, 0, sizeof(g_gpu));
    g_gpu_failed = 0;
    pthread_mutex_unlock(&g_gpu_lock);
}
