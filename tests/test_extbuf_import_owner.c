/*
 * test_extbuf_import_owner.c — the owner-backed import geometry (13ea183).
 *
 * surface_uv_rows() prefers the owning context's negotiated capture height, so
 * with an owner the packed bo uses the aligned geometry (1088 for 1080p), not
 * the visible height. The ownerless create_surfaces2 fixture can never reach
 * this path — alloc_export_fd stamps aligned_h = visible height — so this test
 * attaches a minimal owner and asserts the bo matches the negotiated height,
 * plus the DMA-BUF identity invariant.
 *
 * The surface is created through the driver's vtable (via __vaDriverInit_1_20),
 * then the owner is attached and the import runs through the already-exported
 * v4l2sl_gbm_surface_import_extbuf with uv_rows=0, so the helper falls back to
 * surface_uv_rows (the owner-backed negotiated geometry). The owner must be set
 * before the import, which the vaCreateSurfaces2 path cannot do (it imports
 * inside the call).
 *
 * Needs a render node + GBM; skips (exit 77) without one.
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
#define CAP_H 1088                          /* aligned height for 1080p */
#define PACKED_H (CAP_H + (CAP_H + 1) / 2)  /* 1632 */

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

int main(void)
{
    struct VADriverContext vctx;
    struct VADriverVTable vtable;
    struct v4l2sl_context ctx;
    struct gbm_device *gbm;
    struct gbm_bo *src_bo;
    struct v4l2sl_surface *s;
    VASurfaceID surf[1];
    int drmfd, dmabuf_fd, src_stride;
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
    src_bo = gbm_bo_create(gbm, W, PACKED_H, GBM_FORMAT_R8, GBM_BO_USE_LINEAR);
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

    /* Initialize the driver through its real entry point. */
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

    /* Create the surface through the vtable (no import yet). */
    surf[0] = VA_INVALID_ID;
    st = vtable.vaCreateSurfaces2(&vctx, VA_RT_FORMAT_YUV420, W, H, surf, 1,
                                  NULL, 0);
    expect_true(st == VA_STATUS_SUCCESS, "owner-create-status");
    s = v4l2sl_surface_by_id(vctx.pDriverData, surf[0]);
    expect_true(s != NULL, "owner-surface-exists");

    if (s) {
        /* Attach a minimal owner carrying the negotiated capture height. The
         * import reads only cap_height from it, but destroying the surface runs
         * the de-tile wait path, which locks adetile.lock — so initialize that
         * mutex rather than leaving a zeroed one. */
        memset(&ctx, 0, sizeof(ctx));
        pthread_mutex_init(&ctx.adetile.lock, NULL);
        ctx.cap_height = CAP_H;
        s->capture_owner = &ctx;

        /* Import the client dma-buf through the exported import entry point.
         * Single-threaded test, so no driver lock is needed; the geometry path
         * (surface_uv_rows -> gbm_bo_import) is the one production uses. */
        expect_true(v4l2sl_gbm_surface_import_extbuf(s, dmabuf_fd,
                                                    (uint32_t)src_stride, 0) == 0,
                    "owner-import-ok");
        expect_true(s->gbm_bo != NULL, "owner-bound-client-bo");
        /* The owner's cap_height is authoritative: 1088, not the visible 1080. */
        expect_true(s->bo_uv_rows == CAP_H, "owner-uv-rows-negotiated");
        expect_true(s->bo_uv_rows + (s->bo_uv_rows + 1) / 2 == PACKED_H,
                    "owner-packed-height");
        /* The bound bo must be the *client's* dma-buf: same underlying object
         * (st_dev/st_ino) as the fd handed in. */
        if (s->gbm_bo) {
            int bo_fd = gbm_bo_get_fd_for_plane(s->gbm_bo, 0);
            struct stat sb_bo, sb_client;
            expect_true(bo_fd >= 0, "owner-bo-exportable");
            if (bo_fd >= 0 && fstat(bo_fd, &sb_bo) == 0 &&
                fstat(dmabuf_fd, &sb_client) == 0) {
                expect_true(sb_bo.st_dev == sb_client.st_dev &&
                            sb_bo.st_ino == sb_client.st_ino,
                            "owner-bo-is-client-buffer");
            } else {
                expect_true(0, "owner-bo-ident-fstat");
            }
            if (bo_fd >= 0)
                close(bo_fd);
        }
    }

    vtable.vaDestroySurfaces(&vctx, surf, 1);
    vtable.vaTerminate(&vctx);
    close(dmabuf_fd);
    gbm_bo_destroy(src_bo);
    gbm_device_destroy(gbm);
    close(drmfd);

    if (g_fail) {
        printf("test_extbuf_import_owner: %d failure(s)\n", g_fail);
        return 1;
    }
    printf("OK extbuf import owner geometry\n");
    return 0;
}