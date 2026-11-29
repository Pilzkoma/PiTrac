# SPDX-License-Identifier: GPL-2.0-only 
#
# Copyright (C) 2022-2025, Verdant Consultants, LLC.
#


project('pitrac_lm', 'c', 'cpp',
    meson_version : '>= 0.61',
    version : '0.0.1',
    default_options : [
        'werror=true',
        'warning_level=2',
        'cpp_std=c++20',
    ],
    license : 'LGPL 2.1+')

add_global_arguments('-Wno-deprecated-enum-enum-conversion', language : 'cpp')
add_global_arguments('-Wno-deprecated-declarations', language : 'cpp')
add_global_arguments('-Wno-comment', language : 'cpp')
add_global_arguments('-Wno-unused', language : 'cpp')
add_global_arguments('-Wno-error', language : 'cpp')
add_global_arguments('-D_FILE_OFFSET_BITS=64', language : 'cpp')
add_global_arguments('-DLIBCXX_ENABLE_INCOMPLETE_FEATURES=ON', language : 'cpp')
add_global_arguments('-DBOOST_LOG_DYN_LINK', language : 'cpp')
add_global_arguments('-DBOOST_BIND_GLOBAL_PLACEHOLDERS', language : 'cpp')
# Enable XNNPACK execution provider for ONNX Runtime
add_global_arguments('-DUSE_XNNPACK', language : 'cpp')


fs = import('fs')

# TBD FIX - The following may be redundant of the above options
cpp_arguments = ['-pedantic', '-Wno-unused-parameter', '-faligned-new', '-DBOOST_LOG_DYN_LINK', '-Wno-error', '-Wno-deprecated-enum-enum-conversion', '-Wno-decprecated-declarations']

# Needed for file sizes > 32-bits.
cpp_arguments += '-D_FILE_OFFSET_BITS=64'

# We need a relatively recent version of gcc that will support c++20

cxx = meson.get_compiler('cpp')
cpu = host_machine.cpu()

if cxx.get_id() == 'gcc'
    cpp_arguments += '-Wno-psabi'
endif

neon = get_option('neon_flags')
if cpu == 'aarch64' or neon == 'arm64'
    cpp_arguments += [
        '-mcpu=cortex-a76',
        '-ftree-vectorize',
        '-falign-functions=16',
        '-falign-loops=16',
        '-fomit-frame-pointer',
        '-ffast-math',  # Includes funsafe-math-optimizations, fno-signed-zeros, fno-trapping-math
        # XNNPACK-specific optimizations
        '-funroll-loops',           # Better for XNNPACK's compute kernels
        '-fprefetch-loop-arrays',   # Improve cache utilization
        '-falign-jumps=16',         # Better branch prediction
        '-moutline-atomics'         # Better for Pi4/5 atomic operations
    ]
elif neon == 'armv8-neon'
    cpp_arguments += ['-mfpu=neon-fp-armv8', '-ftree-vectorize']
endif

ssl_dep = dependency('openssl', required : true)
activemq_dep = dependency('activemq-cpp', required : true)
apr_dep = cxx.find_library('apr-1', required : true)

jetson_build = get_option('jetson_build')  # JETSON_STUB

if jetson_build
    add_global_arguments('-DJETSON_BUILD', language : 'cpp')
endif

if not jetson_build  # JETSON_STUB
    libcamera_dep = dependency('libcamera', required : true)
    lgpio_dep = dependency('lgpio', required : true)
endif  # JETSON_STUB

if jetson_build
    turbojpeg_dep = dependency('libturbojpeg', required : false)
    if not turbojpeg_dep.found()
        turbojpeg_dep = cxx.find_library('turbojpeg', required : true)
    endif
    libgpiod_dep = dependency('libgpiod', required : false)
    if not libgpiod_dep.found()
        libgpiod_dep = cxx.find_library('gpiod', required : true)
    endif
endif  # JETSON_STUB

thread_dep = dependency('threads', required : true)
opencv_dep = dependency('opencv4', required : true, version : '>=4.5.0', include_type: 'system',)

fmt_dep = dependency('fmt', required : true)

boost_dep = dependency('boost', method: 'pkg-config', version : '>=1.71.0', modules : ['timer', 'log', 'thread', 'filesystem', 'regex'])
program_options_dep = dependency('boost', modules: ['program_options'], method: 'pkg-config', required: true)

msgpack_dep = dependency('msgpack', required : true)
yamlcpp_dep = dependency('yaml-cpp', required : true)
onnxruntime_dep = dependency('onnxruntime', required : true)


if not jetson_build  # JETSON_STUB
    summary({
                'location' : libcamera_dep.get_variable('libdir'),
                'version' : libcamera_dep.version()
            },
            section : 'libcamera')
endif  # JETSON_STUB

rpicam_app_src = []
rpicam_app_dep = jetson_build ? [] : [libcamera_dep, lgpio_dep]  # JETSON_STUB

conf_data = configuration_data()

pitrac_lm_module_deps = [
	thread_dep, opencv_dep,
	fmt_dep, boost_dep, program_options_dep, activemq_dep, ssl_dep, apr_dep, msgpack_dep, yamlcpp_dep, onnxruntime_dep,]
if not jetson_build  # JETSON_STUB
    pitrac_lm_module_deps += [libcamera_dep, lgpio_dep, rpicam_app_dep]
else  # JETSON_STUB
    pitrac_lm_module_deps += [turbojpeg_dep, libgpiod_dep]
endif  # JETSON_STUB


if not jetson_build  # JETSON_STUB
    subdir('core')
    subdir('encoder')
    subdir('image')
    subdir('output')
    subdir('preview')
    subdir('post_processing_stages')
endif  # JETSON_STUB

configure_file(output : 'config.h', configuration : conf_data)

# Generate a version string.
if not jetson_build  # JETSON_STUB
    version_cmd = [meson.project_source_root() / 'utils' / 'version.py', meson.project_version()]

    # Check if a version.gen file is present.
    # This would have been generated from the meson dist command.
    dist_version_file = meson.project_source_root() / 'version.gen'
    if fs.is_file(dist_version_file)
        version_cmd += fs.read(dist_version_file)
    endif

    version_cpp = vcs_tag(command : version_cmd,
                          replace_string: '@VER@',
                          input : meson.project_source_root() / 'core' / 'version.cpp.in',
                          output : 'version.cpp',
                          fallback : meson.project_version())

    rpicam_app_src += version_cpp
endif  # JETSON_STUB


enable_recompile_closed_source = get_option('enable_recompile_closed_source')
enable_compile_on_pi4 = get_option('enable_compile_on_pi4')

# TBD - This is mostly deprecated.  Delete soon!
if enable_compile_on_pi4
  message('Compiling on a Pi 4')
  add_global_arguments('-DPITRAC_COMPILING_ON_PI_4', language : 'cpp')
else
  message('Compiling on a Pi 5')
endif

closed_source_object_files = []
pitrac_lm_sources = []

if enable_recompile_closed_source 
    message('Recompiling closed source code')
    run_command('cp', '/home/USERNAME/Dev/ClosedSourceCode/gs_e6_response.cpp.FULL', 'gs_e6_response.cpp', check:true)
    pitrac_lm_sources += ([ 'gs_e6_response.cpp' ])
endif

if enable_recompile_closed_source 
    message('Recompiling closed source code')
    run_command('cp', '/home/USERNAME/Dev/ClosedSourceCode/obfuscate.h', 'obfuscate.h', check:true)
    pitrac_lm_sources += ([ 'gs_e6_response.cpp' ])
endif

if not jetson_build  # JETSON_STUB: E6/TruGolf integration not needed on Jetson (GSPro only)
    # Move the pre-compiled, closed-source object file(s) into place
    # This is a workaround to the fact that meson will not allow paths in the
    # output and input parameters of a custom_target
    create_closed_source_objects = find_program('create_closed_source_objects.sh')
    closed_source_target = custom_target('copy_closed_source_object',
        input : 'gs_e6_results.cpp',
        output : 'gs_e6_response.cpp.o',
        command : [ create_closed_source_objects, '@INPUT@', '@OUTPUT@'],
    )

    if not enable_recompile_closed_source
        message('Using pre-compiled closed object_code')
        pitrac_lm_sources += ([ closed_source_target, ])
        closed_source_object_files += (['gs_e6_response.cpp.o'])
    endif

    if not enable_recompile_closed_source
        r = run_command ( 'cp', '-f', './ClosedSourceObjectFiles/gs_e6_response.cpp.o', '.', check:true)
    endif
endif  # JETSON_STUB

libav_dep_names = ['libavcodec', 'libavdevice', 'libavformat', 'libavutil', 'libswresample']
libav_deps = []

pitrac_lm_sources += ([
                        'ED.cpp',
                        'EDColor.cpp',
                        'EDPF.cpp',
			'lm_main.cpp',
			'gs_globals.cpp',
			'gs_fsm.cpp',
			'libcamera_interface.cpp',
			'v4l2_interface.cpp',      # JETSON_STUB: Jetson stubs; guarded #ifdef JETSON_BUILD inside
			'libcamera_jpeg.cpp',
			'ball_watcher.cpp',
			'ball_watcher_image_buffer.cpp',
			'libcamera_jpeg.cpp',
			'ball_image_proc.cpp',
			'onnx_runtime_detector.cpp',
			'pulse_strobe.cpp',
			'colorsys.cpp',
			'shot_mode.cpp',
			'cv_utils.cpp',
			'EllipseDetectorCommon.cpp',
			'EllipseDetectorYaed.cpp',
			'golf_ball.cpp',
			'gs_automated_testing.cpp',
			'gs_calibration.cpp',
			'gs_camera.cpp',
			'gs_web_api.cpp',
			'gs_clubs.cpp',
			'gs_club_data.cpp',
			'gs_options.cpp',
			'gs_config.cpp',
			'gs_shot_parameters.cpp',
			'configuration_manager.cpp',
			'gs_sim_interface.cpp',
			'gs_gspro_interface.cpp',
			'gs_gspro_response.cpp',
			'gs_gspro_test_server.cpp',
			'gs_sim_socket_interface.cpp',
                        # gs_e6_interface.cpp and gs_e6_results.cpp added conditionally below
			'logging_tools.cpp',
			'gs_events.cpp',
			'worker_thread.cpp',
			'camera_hardware.cpp',
                        'gs_ipc_message.cpp',
                        'gs_ipc_control_msg.cpp',
                        'gs_results.cpp',
                        'gs_gspro_results.cpp',
                        'gs_ui_system.cpp',
                        'gs_ipc_mat.cpp',
                        'gs_ipc_result.cpp',
                        'gs_ipc_test.cpp',
                        'gs_ipc_system.cpp',
                        'gs_message_consumer.cpp',
                        'gs_message_producer.cpp',
])

pitrac_lm_sources += ([
			rpicam_app_src,
])

if jetson_build  # JETSON_STUB: post_processing_stages/ subdir is skipped on Jetson; add directly
    pitrac_lm_sources += ['post_processing_stages/motion_detect_stage.cpp']
    # JETSON_STUB: real PulseStrobe symbols for the Jetson build (Teensy + libgpiod path)
    pitrac_lm_sources += ['pulse_strobe_jetson.cpp']
else  # JETSON_STUB: E6/TruGolf integration not needed on Jetson (GSPro only)
    pitrac_lm_sources += ['gs_e6_interface.cpp', 'gs_e6_results.cpp']
endif


pitrac_lm_include_dirs = ([ 
		'.', 
		'/usr/include/apr-1.0',
])



pitrac_lm_module_deps += ([
			rpicam_app_dep,
])

# Shot mode from the simulator's player information (docs/superpowers/specs/2026-11-29-shot-mode-design.md):
# shot_mode.cpp has no logging or FSM dependencies, so its test links alone.
boost_test_dep = dependency('boost', modules : ['unit_test_framework'])
shot_mode_test = executable('shot_mode_test',
	['shot_mode.cpp', 'tests/shot_mode_test.cpp'],
	dependencies : [boost_test_dep],
	cpp_args : ['-DBOOST_TEST_DYN_LINK'],
	build_by_default : false)
test('shot_mode', shot_mode_test)

exec = executable('pitrac_lm', 
	pitrac_lm_sources,
	include_directories : pitrac_lm_include_dirs,
	install : true,
        objects : closed_source_object_files,
	dependencies : pitrac_lm_module_deps
	)

if not jetson_build  # JETSON_STUB: post_build targets copy gs_e6_response.cpp.o which is not built on Jetson
    # Hacky two targets, because can't figure out how to execute more than one command
    # per  target.  TBD
    custom_target('post_build1',
      depends: exec,  # Ensure the executable is built first
      input: exec,
      output: 'dummy_file1',  # NOTE - command will execute in the build directory
      command: [ 'cp', '-f', './pitrac_lm.p/gs_e6_response.cpp.o', '../ClosedSourceObjectFiles'],
      build_by_default : true
    )

    custom_target('post_build2',
      depends: exec,  # Ensure the executable is built first
      input: exec,
      output: 'dummy_file2',  # NOTE - command will execute in the build directory
      command: [ 'cp', '-f', './pitrac_lm.p/gs_e6_response.cpp.o', '..'],
      build_by_default : true
    )
endif  # JETSON_STUB

if not jetson_build  # JETSON_STUB
    summary({
                'libav encoder' : enable_libav,
                'drm preview' : enable_drm,
                'egl preview' : enable_egl,
                'qt preview' : enable_qt,
                'OpenCV postprocessing' : enable_opencv,
                'IMX500 postprocessing' : get_option('enable_imx500'),
            },
            bool_yn : true, section : 'Build configuration')
endif  # JETSON_STUB

