/*
 * V4L2SL_DETILE tier selection: forced modes are returned unchanged, auto
 * gives MDP3 to one context at a time and the GPU to the rest. The ladder
 * follows what this box can actually run (both paths are probed, not
 * assumed), so the assertions adapt to the hardware.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "v4l2stateless.h"

static int g_fail;

static void expect(int cond, const char *tag)
{
    if (!cond) {
        fprintf(stderr, "FAIL %s\n", tag);
        g_fail++;
    } else {
        printf("OK %s\n", tag);
    }
}

static enum v4l2sl_detile_mode resolve(const char *mode,
                                       struct v4l2sl_context *ctx)
{
    if (mode)
        setenv("V4L2SL_DETILE", mode, 1);
    else
        unsetenv("V4L2SL_DETILE");
    return v4l2sl_detile_resolve(ctx);
}

/* Seed the private runtime dir's MDP3 probe cache with a PASS so the tier test
 * never runs the firmware self-test or touches the real MDP3 node. The probe
 * reads this cache before opening the node, so the ladder is exercised
 * deterministically even while a browser holds the production engine. Returns
 * 0 on success, -1 if the cache could not be seeded; the caller must treat that
 * as fatal, because a cache miss would fall through to the real self-test. */
static int seed_mdp3_probe_cache(void)
{
    const char *dir = getenv("XDG_RUNTIME_DIR");
    char path[512];
    char boot[64] = { 0 };
    FILE *src, *dst;
    size_t n;

    if (!dir || !dir[0])
        return -1;

    src = fopen("/proc/sys/kernel/random/boot_id", "r");
    if (!src)
        return -1;
    if (!fgets(boot, sizeof(boot), src)) {
        fclose(src);
        return -1;
    }
    fclose(src);
    n = strlen(boot);
    while (n > 0 && (boot[n - 1] == '\n' || boot[n - 1] == '\r'))
        boot[--n] = 0;
    if (!n)
        return -1;

    snprintf(path, sizeof(path), "%s/v4l2stateless-mdp3.probe", dir);
    dst = fopen(path, "w");
    if (!dst)
        return -1;
    fprintf(dst, "mdp3probe v1 boot %s\n", boot);
    fprintf(dst, "status=pass\n");
    if (fclose(dst) != 0)
        return -1;
    return 0;
}

int main(void)
{
    /*
     * The MDP3 claim is arbitrated across processes through a lock file in
     * $XDG_RUNTIME_DIR, so a browser playing video would hold it and push this
     * test's first context onto the GPU. A private runtime dir keeps the ladder
     * independent of what else is running, and a seeded PASS probe cache
     * deliberately simulates MDP3 availability - the firmware self-test never
     * runs and the real node is never touched. This test covers the tier policy,
     * not the hardware, so setup failure is fatal: a cache miss would fall
     * through to the real self-test.
     */
    char rt[] = "/tmp/v4l2sl-test-XXXXXX";

    if (!mkdtemp(rt)) {
        perror("mkdtemp");
        return 1;
    }
    if (setenv("XDG_RUNTIME_DIR", rt, 1) < 0) {
        perror("setenv");
        return 1;
    }
    if (seed_mdp3_probe_cache() < 0) {
        fprintf(stderr, "FAIL: cannot seed MDP3 probe cache\n");
        return 1;
    }

    struct v4l2sl_context *a = calloc(1, sizeof(*a));
    struct v4l2sl_context *b = calloc(1, sizeof(*b));
    struct v4l2sl_context *c = calloc(1, sizeof(*c));
    struct v4l2sl_context *d = calloc(1, sizeof(*d));

    if (!a || !b || !c || !d)
        return 1;

    /* Unset is auto: the ladder picks whatever this box can actually run. */
    /* Unset is auto: the ladder decides per context, so nothing is claimed
     * here - the auto cases below pin the choice it actually makes. */
    unsetenv("V4L2SL_DETILE");
    expect(v4l2sl_detile_mode() == V4L2SL_DETILE_AUTO, "unset-is-auto");

    /* Forced modes: same tier for every context, no claim taken. */
    expect(resolve("sw", a) == V4L2SL_DETILE_SW, "forced-sw");
    expect(resolve("gpu", a) == V4L2SL_DETILE_GPU, "forced-gpu");
    expect(resolve("hw", a) == V4L2SL_DETILE_MDP3, "forced-hw-a");
    expect(resolve("hw", b) == V4L2SL_DETILE_MDP3, "forced-hw-b-unchanged");

    /* Auto: first context gets MDP3 when this box can actually run it, the
     * others the best remaining tier. Which one that is depends on this
     * machine (both paths are probed, not assumed), so the assertions follow
     * the probes: a box whose MDP3 firmware cannot run jobs must come up on
     * the next tier instead. */
    int gpu_ok = v4l2sl_gpu_probe();
    int hw_ok = v4l2sl_mdp3_probe();
    enum v4l2sl_detile_mode rest = gpu_ok ? V4L2SL_DETILE_GPU : V4L2SL_DETILE_SW;
    enum v4l2sl_detile_mode first = hw_ok ? V4L2SL_DETILE_MDP3 : rest;

    expect(resolve("auto", a) == first,
           hw_ok ? "auto-first-hw" : "auto-first-no-mdp3");
    expect(resolve("auto", b) == rest, gpu_ok ? "auto-second-gpu"
                                             : "auto-second-sw");
    expect(resolve("auto", c) == rest, "auto-third-same-tier");
    expect(resolve("auto", a) == first,
           hw_ok ? "auto-owner-stays-hw" : "auto-owner-stays-next");

    /* A context that does not hold the claim releasing changes nothing. */
    v4l2sl_mdp3_fini(b);
    expect(resolve("auto", c) == rest, "auto-non-owner-fini");

    /* Releasing the claimant frees MDP3 for the next context. */
    v4l2sl_mdp3_fini(a);
    expect(resolve("auto", d) == first,
           hw_ok ? "auto-reclaim-after-fini" : "auto-reclaim-next");
    expect(resolve("auto", c) == rest, "auto-still-one-owner");

    v4l2sl_mdp3_fini(d);
    free(a);
    free(b);
    free(c);
    free(d);
    return g_fail ? 1 : 0;
}
