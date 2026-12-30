project('v4l2stateless', 'c',
  version: '0.1.0',
  license: 'LGPL-2.1-or-later',
  default_options: [
    'c_std=c11',
    'warning_level=2',
    'buildtype=release',
    'optimization=3',
    'b_ndebug=if-release',
  ],
)

cc = meson.get_compiler('c')

libva_dep = dependency('libva', version: '>= 1.20.0')
libva_drm_dep = dependency('libva-drm', version: '>= 1.20.0')
libdrm_dep = dependency('libdrm', version: '>= 2.4.0')
gbm_dep = dependency('gbm')
egl_dep = dependency('egl')
glesv2_dep = dependency('glesv2')
thread_dep = dependency('threads')
dl_dep = cc.find_library('dl', required: false)

# Get the driver install directory from libva
libva_driverdir = libva_dep.get_variable(pkgconfig: 'driverdir')
if libva_driverdir == ''
  libva_driverdir = get_option('libdir') / 'dri'
endif

add_project_arguments(
  '-D_GNU_SOURCE',
  '-DVA_DRIVER_INIT_FUNC_NAME=__vaDriverInit_1_20',
  language: 'c',
)

inc = include_directories('src')

core_sources = files(
  'src/v4l2stateless.c',
  'src/v4l2stateless_device.c',
  'src/v4l2stateless_probe.c',
  'src/v4l2stateless_h264.c',
  'src/v4l2stateless_hevc.c',
  'src/v4l2stateless_av1.c',
  'src/v4l2stateless_vp8.c',
  'src/v4l2stateless_mpeg2.c',
  'src/v4l2stateless_format.c',
  'src/v4l2stateless_gbm.c',
  'src/v4l2stateless_h264enc.c',
  'src/v4l2stateless_jpeg.c',
  'src/v4l2stateless_vpp.c',
  'src/v4l2stateless_mdp3.c',
  'src/v4l2stateless_gpu.c',
)

# One source of truth: every driver source lives in this static library; the
# .so and all test executables link it. link_whole on the shared library is
# REQUIRED — plain link_with would drop unreferenced objects (the codec
# translators) from the .so.
libv4l2sl_core = static_library('v4l2sl_core', core_sources,
  include_directories: inc,
  dependencies: [libva_dep, libva_drm_dep, libdrm_dep, gbm_dep,
                 egl_dep, glesv2_dep],
)

shared_library('v4l2stateless_drv_video',
  [],
  link_whole: libv4l2sl_core,
  install: true,
  install_dir: libva_driverdir,
  name_prefix: '',  # No 'lib' prefix
)

test_video_probe = executable('test_video_probe',
  files('tests/test_video_probe.c', 'src/v4l2stateless_probe.c'),
  include_directories: inc,
  dependencies: [libva_dep],
)

test('video_probe', test_video_probe)

test_vp8_mpeg2_fill = executable('test_vp8_mpeg2_fill',
  files('tests/test_vp8_mpeg2_fill.c'),
  link_with: libv4l2sl_core,
  include_directories: inc,
  dependencies: [libva_dep, libdrm_dep, gbm_dep],
)

test('vp8_mpeg2_fill', test_vp8_mpeg2_fill)

test_export_recapture = executable('test_export_recapture',
  files('tests/test_export_recapture.c'),
  link_with: libv4l2sl_core,
  include_directories: inc,
  dependencies: [libva_dep, libdrm_dep, gbm_dep],
)

test('export_recapture', test_export_recapture)

test_format = executable('test_format',
  files('tests/test_format.c'),
  link_with: libv4l2sl_core,
  include_directories: inc,
  dependencies: [libva_dep, libdrm_dep, gbm_dep],
)

test('format', test_format)

# Tier selection for V4L2SL_DETILE=auto. No hardware needed.
test_detile_auto = executable('test_detile_auto',
  files('tests/test_detile_auto.c'),
  link_with: libv4l2sl_core,
  include_directories: inc,
  dependencies: [libva_dep, libdrm_dep, gbm_dep],
)

test('detile_auto', test_detile_auto)

# A de-tile job belongs to one context. Software de-tile only, so no GPU or
# display is needed; skips without a render node.
test_detile_slots = executable('test_detile_slots',
  files('tests/test_detile_slots.c'),
  link_with: libv4l2sl_core,
  include_directories: inc,
  dependencies: [libva_dep, libdrm_dep, gbm_dep, thread_dep],
)

test('detile_slots', test_detile_slots)

test_capture_cpu_view = executable('test_capture_cpu_view',
  files('tests/test_capture_cpu_view.c'),
  link_with: libv4l2sl_core,
  include_directories: inc,
  dependencies: [libva_dep, libdrm_dep, gbm_dep, thread_dep],
)

test('capture_cpu_view', test_capture_cpu_view)

# Drives the driver's real vaCreateSurfaces2 callback through its vtable (the
# freeze fix): initializes via __vaDriverInit_1_20, builds a genuine two-plane
# NV12 packed-R8 dma-buf on a plain GBM device, and asserts the import binds it
# as the surface bo. No test-specific exports, no display server. Skips without
# a render node. V4L2SL_IMPORT_EXTBUF is cached on first use, so the on/off
# behaviors cannot share a process — run it twice with the flag set explicitly.
# (The real init runs the device scan + MDP3 probe, so these take a couple s.)
test_extbuf_import = executable('test_extbuf_import',
  files('tests/test_extbuf_import.c'),
  link_with: libv4l2sl_core,
  include_directories: inc,
  dependencies: [libva_dep, libdrm_dep, gbm_dep],
)

test('extbuf_import', test_extbuf_import,
  env: ['V4L2SL_IMPORT_EXTBUF=1'])
test('extbuf_import_off', test_extbuf_import,
  env: ['V4L2SL_IMPORT_EXTBUF=0'])

# Owner-backed import geometry (13ea183): with a capture owner the packed bo
# uses the negotiated aligned height (1088 for 1080p), not the visible height.
# Creates the surface through the driver's vtable, attaches the owner, then
# imports via the already-exported v4l2sl_gbm_surface_import_extbuf. Skips
# without a render node; it runs once.
test_extbuf_import_owner = executable('test_extbuf_import_owner',
  files('tests/test_extbuf_import_owner.c'),
  link_with: libv4l2sl_core,
  include_directories: inc,
  dependencies: [libva_dep, libdrm_dep, gbm_dep],
)

# Pin V4L2SL_DETILE=auto so an inherited =sw cannot flip surface_uv_rows to the
# visible height and change the expected geometry.
test('extbuf_import_owner', test_extbuf_import_owner,
  env: ['V4L2SL_DETILE=auto'])

# Drives the real H.264 encoder through a fake vb2 device: no VPU needed, and
# it pins the session-reuse and queue-cycle properties that broke three times.
test_h264enc_session = executable('test_h264enc_session',
  files('tests/test_h264enc_session.c'),
  link_with: libv4l2sl_core,
  include_directories: inc,
  dependencies: [libva_dep, libdrm_dep, gbm_dep, thread_dep, dl_dep],
)

test('h264enc_session', test_h264enc_session)

# Lifecycle test: no decoder, no video. It loads the built driver shared
# object the same way libva does (LIBVA_DRIVERS_PATH makes libva open that
# file, TEST_DRIVER_SO is what the test dlopens), so vaTerminate reaches the
# very GL thread the test started. Skips when there is no render node.
test_gpu_teardown = executable('test_gpu_teardown',
  files('tests/test_gpu_teardown.c'),
  include_directories: inc,
  c_args: '-DTEST_DRIVER_SO="' + meson.current_build_dir() / 'v4l2stateless_drv_video.so' + '"',
  dependencies: [libva_dep, libva_drm_dep, libdrm_dep, gbm_dep, egl_dep],
)

test('gpu_teardown', test_gpu_teardown,
  env: ['LIBVA_DRIVER_NAME=v4l2stateless',
        'LIBVA_DRIVERS_PATH=' + meson.current_build_dir()])

va_export_client = executable('va_export_client',
  files('tests/va_export_client.c'),
  dependencies: [libva_dep, libva_drm_dep, libdrm_dep,
                 dependency('gbm'), dependency('egl'), dependency('glesv2')],
)

va_expbuf_hold = executable('va_expbuf_hold',
  files('tests/va_expbuf_hold.c'),
  dependencies: [libva_dep, libva_drm_dep, libdrm_dep,
                 dependency('gbm'), dependency('egl'), dependency('glesv2')],
)

# Manual: closes the EXPBUF fd while the GPU holds a duplicate reference, then
# samples the held image. Needs the decoder exclusively, so it is not a test.
expbuf_close_gpu = executable('expbuf_close_gpu',
  files('tests/expbuf_close_gpu.c'),
  dependencies: [libva_dep, libva_drm_dep, libdrm_dep,
                 dependency('gbm'), dependency('egl'), dependency('glesv2')],
)

# Manual: surfaces created and vaTerminate called without destroying anything,
# which is what a tab close looks like. Needs the decoder.
va_leak_client = executable('va_leak_client',
  files('tests/va_leak_client.c'),
  dependencies: [libva_dep, libva_drm_dep],
)

# Manual: replicates Chromium's dma-buf import on a Wayland EGL display, which
# is the path that decides whether our single-object export is importable.
# Needs a Wayland display, so it is skipped without the dev package.
wayland_client_dep = dependency('wayland-client', required: false)
if wayland_client_dep.found()
  wl_import_probe = executable('wl_import_probe',
    files('tests/wl_import_probe.c'),
    dependencies: [libva_dep, libva_drm_dep, libdrm_dep,
                   dependency('gbm'), dependency('egl'), dependency('glesv2'),
                   wayland_client_dep],
  )
endif
