/*
 * test_extbuf_import.c — vaCreateSurfaces2() honoring a client external-buffer
 * import (the freeze fix), driven through the driver's own vtable.
 *
 * Chromium's pool-recycle/token-miss path imports the previous session's
 * exported dma-buf and samples that buffer. create_surfaces2 must bind the
 * imported dma-buf as the surface bo so every de-tile engine writes into the
 * buffer the client samples — not a private memfd nobody reads. Dropping the
 * import is what froze playback on resolution/bandwidth steps.
 *
 * The driver is initialized through its real entry point (__vaDriverInit_1_20),
 * which fills the vtable, and the callback is invoked through that vtable —
 * exactly what libva does. No test-specific export, no declaration of the
 * private callback, no display server. The imported bo is inspected through the
 * existing surface structures, which is reasonable for this focused test.
 *
 * Needs a render node + GBM; skips (exit 77) without one. V4L2SL_IMPORT_EXTBUF
 * is cached on first use, so the on/off behaviors cannot both run in one
 * process: the test reads the flag and asserts the matching behavior. meson
 * runs it twice with V4L2SL_IMPORT_EXTBUF=1 and =0 explicitly.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>
#include <gbm.h>
#include <va/va.h>
#include <va/va_backend.h>

#include "v4l2stateless.h"

/* libva driver-init entry point; not declared in the public headers. */
extern VAStatus __vaDriverInit_1_20(VADriverContextP ctx);

#define SKIP 77
#define W 1920
#define H 1080

static int g_fail;

static void expect_true(int cond, const char *tag)
{
    if (!cond) {
        fprintf(stderr, "FAIL %s\n", tag);
        g_fail++;
    } else {
        printf("OK %s\n", tag);
    }
}

/* The import packs Y+UV into one R8 bo of height uv + (uv+1)/2, where uv is
 * the descriptor's chroma row (offsets[1]/pitch) — the aligned height, 1088 for
 * H=1080, giving a 1632-row bo. The ownerless fixture no longer depends on
 * surface_uv_rows (which would return the visible height); the owner-backed
 * negotiated geometry is covered by test_extbuf_import_owner. */
static uint32_t packed_rows(uint32_t h)
{
    uint32_t uv = (h + 63) & ~63u;
    return uv + (uv + 1) / 2;
}

/* Fill the legacy DRM_PRIME external-buffer descriptor + its two attribs the
 * way Chromium's pool-recycle path does: NV12 is two planes, both pitches and
 * offsets are supplied, every plane collapses onto the single fd
 * (num_buffers=1), and data_size is populated. buffers is uintptr_t[] per VA;
 * the driver casts each entry back to int. */
static void fill_extbuf_attribs(VASurfaceAttrib *attribs,
                                VASurfaceAttribExternalBuffers *eb,
                                uintptr_t *buffers, uint32_t pitch)
{
    memset(eb, 0, sizeof(*eb));
    eb->pixel_format = VA_FOURCC_NV12;
    eb->width = W;
    eb->height = H;
    eb->num_buffers = 1;
    eb->buffers = buffers;
    eb->num_planes = 2;
    eb->pitches[0] = pitch;
    eb->pitches[1] = pitch;
    eb->offsets[0] = 0;
    eb->offsets[1] = pitch * ((H + 63) & ~63u);
    eb->data_size = pitch * packed_rows(H);

    memset(attribs, 0, sizeof(VASurfaceAttrib) * 2);
    attribs[0].type = VASurfaceAttribMemoryType;
    attribs[0].flags = VA_SURFACE_ATTRIB_SETTABLE;
    attribs[0].value.type = VAGenericValueTypeInteger;
    attribs[0].value.value.i = VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME;
    attribs[1].type = VASurfaceAttribExternalBufferDescriptor;
    attribs[1].flags = VA_SURFACE_ATTRIB_SETTABLE;
    attribs[1].value.type = VAGenericValueTypePointer;
    attribs[1].value.value.p = eb;
}

/* Count the surfaces still allocated in the driver's table. A refused
 * vaCreateSurfaces2() must roll every surface it created back out, so this
 * proves a failed import never leaves a half-bound pool behind. */
static int count_allocated_surfaces(struct v4l2sl_driver_data *dd)
{
    int n = 0;
    for (unsigned i = 0; i < V4L2SL_MAX_SURFACES; i++)
        if (dd->surfaces[i])
            n++;
    return n;
}

int main(void)
{
    struct VADriverContext vctx;
    struct VADriverVTable vtable;
    struct gbm_device *gbm;
    struct gbm_bo *src_bo;
    struct v4l2sl_surface *s;
    VASurfaceAttrib attribs[2];
    VASurfaceAttribExternalBuffers eb;
    VASurfaceID surf[1];
    uintptr_t bufs[1];
    int drmfd, dmabuf_fd, src_stride, wanted;
    VAStatus st;

    /* The client's dma-buf, built on a plain GBM device (not the driver's). */
    drmfd = open("/dev/dri/renderD128", O_RDWR | O_CLOEXEC);
    if (drmfd < 0) {
        printf("SKIP: no /dev/dri/renderD128\n");
        return SKIP;
    }
    gbm = gbm_create_device(drmfd);
    if (!gbm) {
        printf("SKIP: no gbm device\n");
        close(drmfd);
        return SKIP;
    }
    src_bo = gbm_bo_create(gbm, W, packed_rows(H), GBM_FORMAT_R8,
                           GBM_BO_USE_LINEAR);
    if (!src_bo) {
        printf("SKIP: gbm bo allocation failed\n");
        gbm_device_destroy(gbm);
        close(drmfd);
        return SKIP;
    }
    dmabuf_fd = gbm_bo_get_fd_for_plane(src_bo, 0);
    if (dmabuf_fd < 0) {
        printf("SKIP: no dma-buf fd\n");
        gbm_bo_destroy(src_bo);
        gbm_device_destroy(gbm);
        close(drmfd);
        return SKIP;
    }
    src_stride = gbm_bo_get_stride_for_plane(src_bo, 0);

    /* Initialize the driver through its real entry point; this fills vtable
     * and allocates pDriverData, exactly as libva's dlopen path does. */
    memset(&vctx, 0, sizeof(vctx));
    memset(&vtable, 0, sizeof(vtable));
    vctx.vtable = &vtable;
    st = __vaDriverInit_1_20(&vctx);
    if (st != VA_STATUS_SUCCESS) {
        printf("FAIL: __vaDriverInit_1_20 returned %d\n", (int)st);
        gbm_bo_destroy(src_bo);
        gbm_device_destroy(gbm);
        close(drmfd);
        return 1;
    }

    /* Cache the flag first so every create below agrees on it. */
    wanted = v4l2sl_import_extbuf_wanted();
    printf("mode: V4L2SL_IMPORT_EXTBUF %s\n", wanted ? "ON" : "OFF");

    /* --- baseline: no external buffer -> memfd backing, no bo bound --- */
    surf[0] = VA_INVALID_ID;
    st = vtable.vaCreateSurfaces2(&vctx, VA_RT_FORMAT_YUV420, W, H, surf, 1,
                                  NULL, 0);
    expect_true(st == VA_STATUS_SUCCESS, "baseline-create-status");
    s = v4l2sl_surface_by_id(vctx.pDriverData, surf[0]);
    expect_true(s != NULL, "baseline-surface-exists");
    expect_true(s && s->gbm_bo == NULL, "baseline-no-bo-without-import");
    expect_true(s && s->memfd_fd >= 0, "baseline-memfd-backed");
    vtable.vaDestroySurfaces(&vctx, surf, 1);

    if (wanted) {
        /* --- import honored: the client dma-buf is bound as the bo --- */
        bufs[0] = (uintptr_t)dmabuf_fd;
        fill_extbuf_attribs(attribs, &eb, bufs, (uint32_t)src_stride);
        surf[0] = VA_INVALID_ID;
        st = vtable.vaCreateSurfaces2(&vctx, VA_RT_FORMAT_YUV420, W, H, surf, 1,
                                      attribs, 2);
        expect_true(st == VA_STATUS_SUCCESS, "import-create-status");
        s = v4l2sl_surface_by_id(vctx.pDriverData, surf[0]);
        expect_true(s != NULL, "import-surface-exists");
        expect_true(s && s->gbm_bo != NULL, "import-bound-client-bo");
        /* The import must place UV at the descriptor's chroma row, not the
         * visible height: bo_uv_rows == offsets[1] / pitch (1088 for 1080p). */
        expect_true(s && s->bo_uv_rows == eb.offsets[1] / eb.pitches[0],
                    "import-packed-geometry");
        /* The bound bo must be the *client's* dma-buf, not a fresh one: same
         * underlying object (st_dev/st_ino) as the fd we handed in. This is
         * the freeze-fix invariant — de-tile writes into the buffer Chromium
         * samples. */
        if (s && s->gbm_bo) {
            int bo_fd = gbm_bo_get_fd_for_plane(s->gbm_bo, 0);
            struct stat sb_bo, sb_client;
            expect_true(bo_fd >= 0, "import-bo-exportable");
            if (bo_fd >= 0 && fstat(bo_fd, &sb_bo) == 0 &&
                fstat(dmabuf_fd, &sb_client) == 0) {
                expect_true(sb_bo.st_dev == sb_client.st_dev &&
                            sb_bo.st_ino == sb_client.st_ino,
                            "import-bo-is-client-buffer");
            } else {
                expect_true(0, "import-bo-ident-fstat");
            }
            if (bo_fd >= 0)
                close(bo_fd);
        }
        /* coexistence: the lazy memfd readback snapshot is still allocated */
        expect_true(s && s->memfd_fd >= 0, "import-memfd-kept");
        vtable.vaDestroySurfaces(&vctx, surf, 1);

        /* --- bad fd refused loudly: the creation fails and the surface is
         * rolled back, so the client never gets a surface that silently
         * ignores its buffer (the buffer-identity bug). --- */
        int before = count_allocated_surfaces(vctx.pDriverData);
        bufs[0] = (uintptr_t)(int)-1;   /* driver casts back to int -> -1 */
        fill_extbuf_attribs(attribs, &eb, bufs, (uint32_t)src_stride);
        surf[0] = VA_INVALID_ID;
        st = vtable.vaCreateSurfaces2(&vctx, VA_RT_FORMAT_YUV420, W, H, surf, 1,
                                      attribs, 2);
        expect_true(st == VA_STATUS_ERROR_ALLOCATION_FAILED,
                    "refuse-create-status");
        expect_true(surf[0] == VA_INVALID_ID, "refuse-invalid-id");
        expect_true(count_allocated_surfaces(vctx.pDriverData) == before,
                    "refuse-surface-rolled-back");

        /* --- partial-import rollback: surface 0 imports cleanly, surface 1
         * gets a bad fd. The whole creation must fail and BOTH surfaces roll
         * back — a half-bound pool would leak or hand the client a mix of
         * imported and memfd-backed surfaces. --- */
        uintptr_t bufs2[2];
        VASurfaceID surf2[2];
        int before2 = count_allocated_surfaces(vctx.pDriverData);
        bufs2[0] = (uintptr_t)dmabuf_fd;      /* first import succeeds */
        bufs2[1] = (uintptr_t)(int)-1;        /* second import fails */
        fill_extbuf_attribs(attribs, &eb, bufs2, (uint32_t)src_stride);
        eb.num_buffers = 2;
        surf2[0] = surf2[1] = VA_INVALID_ID;
        st = vtable.vaCreateSurfaces2(&vctx, VA_RT_FORMAT_YUV420, W, H, surf2, 2,
                                      attribs, 2);
        expect_true(st == VA_STATUS_ERROR_ALLOCATION_FAILED,
                    "partial-refuse-create-status");
        expect_true(surf2[0] == VA_INVALID_ID && surf2[1] == VA_INVALID_ID,
                    "partial-refuse-invalid-id");
        expect_true(count_allocated_surfaces(vctx.pDriverData) == before2,
                    "partial-refuse-rolled-back");
    } else {
        /* --- import opted out: the client dma-buf is ignored, memfd kept --- */
        bufs[0] = (uintptr_t)dmabuf_fd;
        fill_extbuf_attribs(attribs, &eb, bufs, (uint32_t)src_stride);
        surf[0] = VA_INVALID_ID;
        st = vtable.vaCreateSurfaces2(&vctx, VA_RT_FORMAT_YUV420, W, H, surf, 1,
                                      attribs, 2);
        expect_true(st == VA_STATUS_SUCCESS, "optout-create-status");
        s = v4l2sl_surface_by_id(vctx.pDriverData, surf[0]);
        expect_true(s != NULL, "optout-surface-exists");
        expect_true(s && s->gbm_bo == NULL, "optout-no-bo");
        expect_true(s && s->memfd_fd >= 0, "optout-memfd-kept");
        vtable.vaDestroySurfaces(&vctx, surf, 1);
    }

    vtable.vaTerminate(&vctx);
    close(dmabuf_fd);
    gbm_bo_destroy(src_bo);
    gbm_device_destroy(gbm);
    close(drmfd);

    if (g_fail) {
        printf("test_extbuf_import: %d failure(s)\n", g_fail);
        return 1;
    }
    printf("OK extbuf import path (%s)\n", wanted ? "import-on" : "import-off");
    return 0;
}