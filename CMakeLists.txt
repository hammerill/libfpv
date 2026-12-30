cmake_minimum_required(VERSION 3.24)

# The version lives only in include/libfpv.h; bump it there.
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/include/libfpv.h" LIBFPV_VERSION_LINES
  REGEX "^#define LIBFPV_VERSION_(MAJOR|MINOR|PATCH) +[0-9]+$")
foreach(part MAJOR MINOR PATCH)
  string(REGEX MATCH "LIBFPV_VERSION_${part} +([0-9]+)" _ "${LIBFPV_VERSION_LINES}")
  set(LIBFPV_VERSION_${part} "${CMAKE_MATCH_1}")
  if(LIBFPV_VERSION_${part} STREQUAL "")
    message(FATAL_ERROR "Can't read LIBFPV_VERSION_${part} from include/libfpv.h")
  endif()
endforeach()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS include/libfpv.h)

project(libfpv
  VERSION ${LIBFPV_VERSION_MAJOR}.${LIBFPV_VERSION_MINOR}.${LIBFPV_VERSION_PATCH}
  LANGUAGES C CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(LIBFPV_WITH_SDL "Read radios and gamepads with an embedded SDL3" ON)
option(LIBFPV_WITH_OVERLAY "Build the Dear ImGui overlay" ON)
option(LIBFPV_BUILD_TESTS "Build the test suite" ON)
option(LIBFPV_BUILD_EXAMPLES "Build the examples" ON)
option(LIBFPV_SPLIT_PROCESS "Client-only libfpv: the simulation runs in libfpv-server (docs/DECISIONS.md, D37)" OFF)
option(LIBFPV_DEV_RUNTIME "Local development only: a split build that takes libfpv-server, fonts and presets from %LOCALAPPDATA%/Programs/libfpv-dev (Linux: ~/.local/share/libfpv-dev), never from a released runtime (docs/INTEGRATION.md, The deploy script)" OFF)
if(LIBFPV_KAMIKAZE OR LIBFPV_KAMIKAZE_PROMOTE)
  # build options until 1.13.0; every build has the feature now
  message(WARNING "LIBFPV_KAMIKAZE and LIBFPV_KAMIKAZE_PROMOTE do nothing any more: the game passes "
    "FPV_INIT_KAMIKAZE or FPV_INIT_KAMIKAZE_PROMOTE in fpv_global_config.flags (docs/INTEGRATION.md, Kamikaze)")
endif()
if(EMSCRIPTEN)
  # Browser builds read radios and gamepads through the Gamepad API (docs/WEB.md)
  set(LIBFPV_WITH_SDL OFF)
endif()
# Static builds: libfpv and the core as one object the game links statically
# (browsers, and the PS Vita: homebrew is one statically linked executable).
# No libwebsockets: no Configurator server on the web (Betaflight's UARTs work
# without one, src/server/core/serial_ws_web.c), one on plain sockets on the
# PS Vita (LIBFPV_CONFIGURATOR_ON_DEMAND below).
set(LIBFPV_STATIC_BUILD OFF)
if(EMSCRIPTEN OR VITA)
  set(LIBFPV_STATIC_BUILD ON)
endif()
# The Configurator's port opened from the overlay on the local network, on
# plain sockets (src/server/core/serial_ws_lan.c) instead of libwebsockets on
# loopback: builds that can accept connections but have no libwebsockets
# (the PS Vita). Turn it on in a Linux or macOS build only to test it there.
if(VITA)
  set(_on_demand_default ON)
else()
  set(_on_demand_default OFF)
endif()
option(LIBFPV_CONFIGURATOR_ON_DEMAND "Configurator port opened from the overlay, on the local network" ${_on_demand_default})
if(LIBFPV_CONFIGURATOR_ON_DEMAND AND (EMSCRIPTEN OR WIN32))
  message(FATAL_ERROR "LIBFPV_CONFIGURATOR_ON_DEMAND needs BSD sockets and pthreads: not on the web or Windows")
endif()
# libwebsockets: the desktop's Configurator server
set(LIBFPV_WITH_LWS OFF)
set(LIBFPV_LWS_LIB "")
if(NOT LIBFPV_STATIC_BUILD AND NOT LIBFPV_CONFIGURATOR_ON_DEMAND)
  set(LIBFPV_WITH_LWS ON)
  set(LIBFPV_LWS_LIB websockets)
endif()
if(VITA)
  # PS Vita (docs/VITA.md): the controls through SceCtrl, no SDL; the tests
  # run on the host
  set(LIBFPV_WITH_SDL OFF)
  set(LIBFPV_BUILD_TESTS OFF)
endif()
# The simulation's inner loop (gyro, Betaflight, physics) in Hz; empty keeps
# the core's 8000. Slow CPUs run 4000, the rate of many real F4 boards.
if(VITA)
  set(_loop_hz_default 4000)
else()
  set(_loop_hz_default "")
endif()
set(LIBFPV_SIM_LOOP_HZ "${_loop_hz_default}" CACHE STRING "Simulation inner loop rate in Hz (empty: 8000)")
if(LIBFPV_SPLIT_PROCESS)
  if(EMSCRIPTEN)
    message(FATAL_ERROR "LIBFPV_SPLIT_PROCESS: a web page cannot start libfpv-server; build without it")
  endif()
  message(STATUS "libfpv: split build (the simulation in libfpv-server, OSD fonts in libfpv-fonts/, shipped presets in libfpv-presets/)")
endif()
if(LIBFPV_DEV_RUNTIME)
  if(NOT LIBFPV_SPLIT_PROCESS OR NOT (WIN32 OR CMAKE_SYSTEM_NAME STREQUAL "Linux"))
    message(FATAL_ERROR "LIBFPV_DEV_RUNTIME: only for Windows and Linux split builds (-DLIBFPV_SPLIT_PROCESS=ON)")
  endif()
  message(WARNING "libfpv: LIBFPV_DEV_RUNTIME, a development build: never ship it. It looks for its "
    "runtime in %LOCALAPPDATA%\\Programs\\libfpv-dev (Linux: ~/.local/share/libfpv-dev), not in the released runtime's version folder")
endif()

include(cmake/SimITLCore.cmake)
include(cmake/EmbedFiles.cmake)

# --- embedded assets -----------------------------------------------------------
file(GLOB_RECURSE LIBFPV_PRESET_FILES CONFIGURE_DEPENDS
  ${PROJECT_SOURCE_DIR}/assets/presets/*.json
  ${PROJECT_SOURCE_DIR}/assets/presets/*.diff.txt)
list(SORT LIBFPV_PRESET_FILES)
set(LIBFPV_GEN_DIR ${CMAKE_BINARY_DIR}/generated)
file(GLOB LIBFPV_FONT_FILES CONFIGURE_DEPENDS ${PROJECT_SOURCE_DIR}/assets/fonts/*.mcm)
if(NOT LIBFPV_SPLIT_PROCESS)
  # The shipped presets (some exported from SimITL's) and Betaflight's OSD
  # fonts, both GPL-3.0, inside the library; split builds ship them as
  # files instead (below)
  libfpv_embed_files(${LIBFPV_GEN_DIR}/embedded_presets.cpp kEmbeddedPresets
    ${PROJECT_SOURCE_DIR}/assets/presets ${LIBFPV_PRESET_FILES})
  libfpv_embed_files(${LIBFPV_GEN_DIR}/embedded_fonts.cpp kEmbeddedFonts
    ${PROJECT_SOURCE_DIR}/assets/fonts ${LIBFPV_FONT_FILES})
endif()
# libfpv's own HD OSD font (OFL, tools/osdfont-hd): not GPL, so inside every
# build, split ones included
libfpv_embed_files(${LIBFPV_GEN_DIR}/embedded_hd_font.cpp kEmbeddedHdFont
  ${PROJECT_SOURCE_DIR}/assets/fonts ${PROJECT_SOURCE_DIR}/assets/fonts/libfpv-hd.osdfont)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${PROJECT_SOURCE_DIR}/assets/fonts/libfpv-hd.osdfont)

# --- libfpv --------------------------------------------------------------------
# Three parts with their own include roots (docs/DECISIONS.md, D37):
#   src/shared  libfpv's own code both sides use (presets, collision, the
#               links, the Server interface); never Betaflight or SimITL
#   src/server  the simulation server: Betaflight, SimITL's flight model and
#               the real-time loop (GPL-3.0-or-later, like Betaflight)
#   src/client  the C API, presentation, overlay, OSD, audio and input
# The client and the shared code never see the server's or the flight
# model's headers; tools/check-boundary.cmake also rejects any include of
# Betaflight or SimITL in them (the license_boundary test).
#   src/web     the browser runtime (libfpv_web.js); its path is public:
#               non-CMake web builds pass it to --js-library

# Build options every part compiles with.
add_library(fpv_options INTERFACE)
target_compile_definitions(fpv_options INTERFACE LIBFPV_BUILD FMT_HEADER_ONLY=1)
if(LIBFPV_CONFIGURATOR_ON_DEMAND)
  target_compile_definitions(fpv_options INTERFACE LIBFPV_CONFIGURATOR_ON_DEMAND=1)
endif()
target_include_directories(fpv_options INTERFACE
  ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/src/shared)
if(EMSCRIPTEN)
  target_compile_options(fpv_options INTERFACE $<$<COMPILE_LANGUAGE:CXX>:-fwasm-exceptions>)
endif()

function(libfpv_part target)
  set_target_properties(${target} PROPERTIES
    C_VISIBILITY_PRESET hidden
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    POSITION_INDEPENDENT_CODE ON)
  if(EMSCRIPTEN OR VITA)
    set_target_properties(${target} PROPERTIES POSITION_INDEPENDENT_CODE OFF)
  endif()
  target_link_libraries(${target} PRIVATE fpv_options)
endfunction()

add_library(fpv_shared OBJECT
  src/shared/config/bf_config.cpp
  src/shared/config/preset.cpp
  src/shared/rc/rc_link.cpp
  src/shared/util/clock.cpp
  src/shared/util/fs.cpp
  src/shared/util/log.cpp
  src/shared/video/video_link.cpp
  src/shared/world/collision.cpp
  src/shared/world/drone_shape.cpp
  src/shared/world/wind.cpp)
libfpv_part(fpv_shared)
target_include_directories(fpv_shared PRIVATE ${PROJECT_SOURCE_DIR}/third_party)
if(LIBFPV_SPLIT_PROCESS)
  # the Server calls as messages over loopback sockets, both ends
  target_sources(fpv_shared PRIVATE src/shared/ipc/socket.cpp src/shared/simapi/wire.cpp)
endif()
if(LIBFPV_DEV_RUNTIME)
  # An id per configure, in the handshake of both ends (wire.cpp): a dev
  # libfpv.dll refuses a libfpv-server from another build tree or configure.
  string(TIMESTAMP _dev_time "%Y%m%d%H%M%S" UTC)
  string(RANDOM LENGTH 8 _dev_rand)
  file(CONFIGURE OUTPUT ${LIBFPV_GEN_DIR}/libfpv_dev_build.h CONTENT
"// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
// Generated by CMakeLists.txt (LIBFPV_DEV_RUNTIME): this build tree's id.
#pragma once
#define LIBFPV_DEV_BUILD_ID \"${_dev_time}-${_dev_rand}\"
")
  target_compile_definitions(fpv_shared PRIVATE LIBFPV_DEV_RUNTIME=1)
  target_include_directories(fpv_shared PRIVATE ${LIBFPV_GEN_DIR})
endif()

# zstd (BSD): the flight recordings' chunks (src/client/replay). Built into
# libfpv with hidden symbols, so it never meets a game's own zstd, also in
# the static web and PS Vita archives (their hidden symbols are made local).
set(ZSTD_DIR ${PROJECT_SOURCE_DIR}/third_party/zstd/lib)
add_library(fpv_zstd OBJECT
  ${ZSTD_DIR}/common/debug.c
  ${ZSTD_DIR}/common/entropy_common.c
  ${ZSTD_DIR}/common/error_private.c
  ${ZSTD_DIR}/common/fse_decompress.c
  ${ZSTD_DIR}/common/pool.c
  ${ZSTD_DIR}/common/threading.c
  ${ZSTD_DIR}/common/xxhash.c
  ${ZSTD_DIR}/common/zstd_common.c
  ${ZSTD_DIR}/compress/fse_compress.c
  ${ZSTD_DIR}/compress/hist.c
  ${ZSTD_DIR}/compress/huf_compress.c
  ${ZSTD_DIR}/compress/zstd_compress.c
  ${ZSTD_DIR}/compress/zstd_compress_literals.c
  ${ZSTD_DIR}/compress/zstd_compress_sequences.c
  ${ZSTD_DIR}/compress/zstd_compress_superblock.c
  ${ZSTD_DIR}/compress/zstd_double_fast.c
  ${ZSTD_DIR}/compress/zstd_fast.c
  ${ZSTD_DIR}/compress/zstd_lazy.c
  ${ZSTD_DIR}/compress/zstd_ldm.c
  ${ZSTD_DIR}/compress/zstd_opt.c
  ${ZSTD_DIR}/compress/zstd_preSplit.c
  ${ZSTD_DIR}/decompress/huf_decompress.c
  ${ZSTD_DIR}/decompress/zstd_ddict.c
  ${ZSTD_DIR}/decompress/zstd_decompress.c
  ${ZSTD_DIR}/decompress/zstd_decompress_block.c)
set_target_properties(fpv_zstd PROPERTIES
  C_VISIBILITY_PRESET hidden
  POSITION_INDEPENDENT_CODE ON)
if(EMSCRIPTEN OR VITA)
  set_target_properties(fpv_zstd PROPERTIES POSITION_INDEPENDENT_CODE OFF)
endif()
# no assembly (one C build everywhere), no threads, no legacy formats; its
# API without default visibility, so the preset above hides it
target_compile_definitions(fpv_zstd PRIVATE
  ZSTD_DISABLE_ASM=1 ZSTD_LEGACY_SUPPORT=0 ZSTD_MULTITHREAD_SUPPORT_DEFAULT=0
  ZSTDLIB_VISIBLE= ZSTDERRORLIB_VISIBLE= ZSTDLIB_HIDDEN= ZSTDERRORLIB_HIDDEN=)

add_library(fpv_server OBJECT
  src/server/sim/flight.cpp
  src/server/sim/kamikaze.cpp
  src/server/sim/runner.cpp
  src/server/sim/sim_server.cpp)
libfpv_part(fpv_server)
target_include_directories(fpv_server PRIVATE
  ${PROJECT_SOURCE_DIR}/src/server
  ${PROJECT_SOURCE_DIR}/src/shared  # before SimITL's own util/ and sim/
  ${SIMITL_DIR}/src
  ${SIMITL_DIR}/lib
  ${FMT_DIR}/include)

set(LIBFPV_CLIENT_SOURCES
  src/client/api.cpp
  src/client/api_kamikaze.cpp
  src/client/api_present.cpp
  src/client/api_profiles.cpp
  src/client/api_replay.cpp
  src/client/frame.cpp
  src/client/input/input.cpp
  src/client/input/sdl_backend.cpp
  src/client/input/web_backend.cpp
  src/client/input/vita_backend.cpp
  src/client/osd/osd.cpp
  src/client/audio/synth.cpp
  src/client/replay/format.cpp
  src/client/replay/recorder.cpp
  src/client/replay/recording.cpp
  src/client/util/platform.cpp
  src/client/util/time_on_sticks.cpp
  ${LIBFPV_GEN_DIR}/build_info.cpp
  ${LIBFPV_GEN_DIR}/embedded_hd_font.cpp
)
if(NOT LIBFPV_SPLIT_PROCESS)
  list(APPEND LIBFPV_CLIENT_SOURCES ${LIBFPV_GEN_DIR}/embedded_presets.cpp ${LIBFPV_GEN_DIR}/embedded_fonts.cpp)
endif()

# The About tab's build references (commits, dirty flags, dates), refreshed
# on every build: a commit made without re-running CMake still shows.
set(_build_info_args
  -DSRC=${PROJECT_SOURCE_DIR} -DOUT=${LIBFPV_GEN_DIR}/build_info.cpp -DVERSION=${PROJECT_VERSION}
  -DBF_DIR=${BF_DIR} -DSIMITL_DIR=${SIMITL_DIR})
if(WIN32)
  list(APPEND _build_info_args -DOUT_RC=${LIBFPV_GEN_DIR}/build_info_rc.h)
endif()
execute_process(COMMAND ${CMAKE_COMMAND} ${_build_info_args} -P ${PROJECT_SOURCE_DIR}/cmake/BuildInfo.cmake)
add_custom_target(libfpv_build_info
  COMMAND ${CMAKE_COMMAND} ${_build_info_args} -P ${PROJECT_SOURCE_DIR}/cmake/BuildInfo.cmake
  BYPRODUCTS ${LIBFPV_GEN_DIR}/build_info.cpp $<$<BOOL:${WIN32}>:${LIBFPV_GEN_DIR}/build_info_rc.h>
  COMMENT "libfpv: build references"
  VERBATIM)

# libfpv itself: the client, the shared code and, in the game's process, the
# server. Split builds leave the server out: it runs in libfpv-server.
if(LIBFPV_SPLIT_PROCESS)
  list(APPEND LIBFPV_CLIENT_SOURCES src/client/remote_server.cpp)
  set(LIBFPV_PART_OBJECTS $<TARGET_OBJECTS:fpv_shared> $<TARGET_OBJECTS:fpv_zstd>)
else()
  set(LIBFPV_PART_OBJECTS $<TARGET_OBJECTS:fpv_shared> $<TARGET_OBJECTS:fpv_server> $<TARGET_OBJECTS:fpv_zstd>)
endif()
if(LIBFPV_STATIC_BUILD)
  # linked statically into the game's WebAssembly module or executable
  add_library(fpv STATIC ${LIBFPV_CLIENT_SOURCES} ${LIBFPV_PART_OBJECTS})
else()
  add_library(fpv SHARED ${LIBFPV_CLIENT_SOURCES} ${LIBFPV_PART_OBJECTS})
endif()
add_library(libfpv::fpv ALIAS fpv)
add_dependencies(fpv libfpv_build_info)
libfpv_part(fpv)
if(WIN32)
  # Version info in the DLL (src/shared/version.rc; docs/INTEGRATION.md,
  # "Version info in the binaries")
  enable_language(RC)
  target_sources(fpv PRIVATE src/client/libfpv.rc)
  target_include_directories(fpv PRIVATE ${LIBFPV_GEN_DIR})
endif()
set_target_properties(fpv PROPERTIES
  OUTPUT_NAME fpv
  VERSION ${PROJECT_VERSION}
  SOVERSION 0)
# the About tab's build type (multi-config generators decide it at build time)
target_compile_definitions(fpv PRIVATE LIBFPV_BUILD_CONFIG=$<CONFIG>)
target_include_directories(fpv
  PUBLIC
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE
    ${PROJECT_SOURCE_DIR}/src/client
    ${PROJECT_SOURCE_DIR}/third_party
    ${ZSTD_DIR})
if(LIBFPV_SPLIT_PROCESS)
  target_compile_definitions(fpv PRIVATE LIBFPV_SPLIT_PROCESS=1)
  if(LIBFPV_DEV_RUNTIME)
    target_compile_definitions(fpv PRIVATE LIBFPV_DEV_RUNTIME=1)
  endif()
  # The OSD fonts and the shipped presets as files in libfpv-fonts/ and
  # libfpv-presets/ next to the library, each with its README and the GPL
  # text; a game ships both folders with libfpv.
  target_compile_definitions(fpv PRIVATE LIBFPV_FONTS_EXTERNAL=1 LIBFPV_PRESETS_EXTERNAL=1)
  set(_out $<TARGET_FILE_DIR:fpv>)
  set(_preset_copies "")
  foreach(_f ${LIBFPV_PRESET_FILES})
    file(RELATIVE_PATH _rel ${PROJECT_SOURCE_DIR}/assets/presets ${_f})
    get_filename_component(_reldir ${_rel} DIRECTORY)
    list(APPEND _preset_copies
      COMMAND ${CMAKE_COMMAND} -E make_directory ${_out}/libfpv-presets/${_reldir}
      COMMAND ${CMAKE_COMMAND} -E copy_if_different ${_f} ${_out}/libfpv-presets/${_rel})
  endforeach()
  add_custom_command(TARGET fpv POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory ${_out}/libfpv-fonts
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${LIBFPV_FONT_FILES}
            ${PROJECT_SOURCE_DIR}/assets/fonts/README.md ${PROJECT_SOURCE_DIR}/assets/fonts/OFL.txt
            ${_out}/libfpv-fonts/
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${PROJECT_SOURCE_DIR}/LICENSE
            ${_out}/libfpv-fonts/LICENSE.txt
    # a fresh copy, so a preset removed from assets/ doesn't linger
    COMMAND ${CMAKE_COMMAND} -E rm -rf ${_out}/libfpv-presets
    ${_preset_copies}
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${PROJECT_SOURCE_DIR}/assets/presets/README.md
            ${_out}/libfpv-presets/README.md
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${PROJECT_SOURCE_DIR}/LICENSE
            ${_out}/libfpv-presets/LICENSE.txt
    VERBATIM)
endif()

# Betaflight registers its parameter groups in a linker section that nothing
# references by name: link every object of the core.
if(EMSCRIPTEN OR VITA)
  # libfpv.a becomes one object holding libfpv and the whole core, so the
  # game links it like any static library: whatever it calls pulls in every
  # parameter group, with no --whole-archive in the game's build. Its hidden
  # symbols are made local, as they are inside the native shared library,
  # so Betaflight's init() or libfpv's ImGui never meet the game's own.
  # (the stamp makes a changed core re-archive libfpv)
  set(_core_stamp ${LIBFPV_GEN_DIR}/core_stamp.c)
  if(NOT EXISTS ${_core_stamp})
    file(WRITE ${_core_stamp} "/* touched whenever libsimitl_core.a changes */\n")
  endif()
  add_custom_command(OUTPUT ${_core_stamp}
    COMMAND ${CMAKE_COMMAND} -E touch ${_core_stamp}
    DEPENDS $<TARGET_FILE:simitl_core>)
  target_sources(fpv PRIVATE ${_core_stamp})
  set(_fpv_all ${CMAKE_CURRENT_BINARY_DIR}/libfpv-all.o)
  if(EMSCRIPTEN)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    set(_fpv_link_r ${CMAKE_C_COMPILER} -r -Wl,--fatal-warnings)
    set(_fpv_localize ${Python3_EXECUTABLE} -I ${PROJECT_SOURCE_DIR}/tools/wasm-localize-hidden.py ${_fpv_all}.tmp ${_fpv_all})
  else()
    # (ELF: binutils does it, weak symbols kept global as on the web; and
    # Betaflight's parameter groups stay in their own sections, which the
    # game's link gives start and stop symbols: betaflight patch 0024)
    set(_fpv_link_r ${CMAKE_C_COMPILER} -r -nostdlib)
    set(_fpv_localize ${CMAKE_COMMAND} -DREADELF=${CMAKE_READELF} -DOBJCOPY=${CMAKE_OBJCOPY}
      -DOBJ_IN=${_fpv_all}.tmp -DOBJ_OUT=${_fpv_all} -P ${PROJECT_SOURCE_DIR}/cmake/LocalizeHiddenElf.cmake)
  endif()
  add_custom_command(TARGET fpv POST_BUILD
    # (warnings are fatal on the web: a call through a mismatched signature,
    # like an implicitly declared function, would trap at run time)
    COMMAND ${_fpv_link_r} -Wl,--whole-archive $<TARGET_FILE:fpv>
            $<TARGET_FILE:simitl_core> -Wl,--no-whole-archive -o ${_fpv_all}.tmp
    COMMAND ${_fpv_localize}
    COMMAND ${CMAKE_COMMAND} -E rm -f $<TARGET_FILE:fpv> ${_fpv_all}.tmp
    COMMAND ${CMAKE_AR} qc $<TARGET_FILE:fpv> ${_fpv_all}
    COMMAND ${CMAKE_RANLIB} $<TARGET_FILE:fpv>
    VERBATIM)
  # The game's link needs: C++ exceptions as WebAssembly instructions (the
  # fastest kind; libfpv's JSON parsing catches them; fpv_options compiles
  # with them), the IndexedDB file system and libfpv's browser runtime
  # (docs/WEB.md).
  if(EMSCRIPTEN)
    target_link_options(fpv INTERFACE -fwasm-exceptions -lidbfs.js
      "SHELL:--js-library ${PROJECT_SOURCE_DIR}/src/web/libfpv_web.js")
  else()
    # what libfpv calls on the PS Vita, for a game that links it. pthread
    # whole: libstdc++ only refers to it weakly (std::condition_variable,
    # std::call_once), which pulls nothing from a static library, and the
    # calls would go to address 0
    target_link_libraries(fpv INTERFACE -Wl,--whole-archive pthread -Wl,--no-whole-archive
      SceCtrl_stub SceKernelThreadMgr_stub SceNet_stub SceNetCtl_stub SceSysmodule_stub)
  endif()
elseif(NOT LIBFPV_SPLIT_PROCESS)
  target_link_libraries(fpv PRIVATE "$<LINK_LIBRARY:WHOLE_ARCHIVE,simitl_core>" ${LIBFPV_LWS_LIB})
endif()

# Betaflight's parameter groups need SimITL's linker script, wherever the
# core is linked: libfpv, or libfpv-server in split builds.
set(_core_script "")
if(NOT LIBFPV_SPLIT_PROCESS AND (CMAKE_SYSTEM_NAME STREQUAL "Linux" OR WIN32))
  set(_core_script -T${SIMITL_LINKER_SCRIPT})
endif()
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_options(fpv PRIVATE
    ${_core_script}
    -Wl,--version-script=${PROJECT_SOURCE_DIR}/cmake/libfpv.map
    -Wl,--exclude-libs,ALL
    -Wl,-z,nodelete
    -Wl,-Bsymbolic
    -Wl,--no-undefined)
  target_link_libraries(fpv PRIVATE pthread dl m)
elseif(APPLE)
  target_link_options(fpv PRIVATE
    -Wl,-exported_symbols_list,${PROJECT_SOURCE_DIR}/cmake/libfpv.exp)
elseif(WIN32)
  # libfpv.def lets MSVC hosts make an import library: lib /def:libfpv.def /machine:x64
  target_link_options(fpv PRIVATE ${_core_script} -static-libgcc -static-libstdc++ -static
    -Wl,--output-def,${CMAKE_BINARY_DIR}/libfpv.def)
  target_link_libraries(fpv PRIVATE ws2_32 wsock32 winmm iphlpapi userenv)
endif()

if(LIBFPV_SPLIT_PROCESS)
  # libfpv-server: the simulation, next to the library (the game's libfpv
  # starts it from there). GPL-3.0-or-later, like Betaflight.
  add_executable(libfpv-server src/server/main.cpp $<TARGET_OBJECTS:fpv_shared> $<TARGET_OBJECTS:fpv_server>)
  libfpv_part(libfpv-server)
  if(WIN32)
    target_sources(libfpv-server PRIVATE src/server/libfpv-server.rc)
    target_include_directories(libfpv-server PRIVATE ${LIBFPV_GEN_DIR})
    add_dependencies(libfpv-server libfpv_build_info)
  endif()
  target_include_directories(libfpv-server PRIVATE
    ${PROJECT_SOURCE_DIR}/src/server
    ${PROJECT_SOURCE_DIR}/src/shared  # before SimITL's own util/ and sim/
    ${SIMITL_DIR}/src
    ${SIMITL_DIR}/lib
    ${FMT_DIR}/include)
  # in libfpv's own folder (a DLL is a runtime file, a .so a library file)
  if(WIN32)
    get_target_property(_fpv_dir fpv RUNTIME_OUTPUT_DIRECTORY)
  else()
    get_target_property(_fpv_dir fpv LIBRARY_OUTPUT_DIRECTORY)
  endif()
  if(NOT _fpv_dir)
    set(_fpv_dir ${CMAKE_CURRENT_BINARY_DIR})
  endif()
  set_target_properties(libfpv-server PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${_fpv_dir})
  target_link_libraries(libfpv-server PRIVATE "$<LINK_LIBRARY:WHOLE_ARCHIVE,simitl_core>" ${LIBFPV_LWS_LIB})
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_options(libfpv-server PRIVATE -T${SIMITL_LINKER_SCRIPT})
    target_link_libraries(libfpv-server PRIVATE pthread dl m)
  elseif(WIN32)
    target_link_options(libfpv-server PRIVATE -T${SIMITL_LINKER_SCRIPT} -static-libgcc -static-libstdc++ -static)
    target_link_libraries(libfpv-server PRIVATE ws2_32 wsock32 winmm iphlpapi userenv)
  endif()
  # built with libfpv: a game (or a test) that links libfpv gets both
  add_dependencies(fpv libfpv-server)
endif()

# libfpv-bridge: libfpv for games whose mods can't load native code, over
# 127.0.0.1 (include/libfpv_bridge.h, docs/INTEGRATION.md "Games that
# can't load native code: the bridge"). Part of the runtime, next to libfpv
# and libfpv-server. Only libfpv's public API, like a game.
if(LIBFPV_SPLIT_PROCESS AND WIN32)
  add_executable(libfpv-bridge src/bridge/main.c src/bridge/png_write.c src/bridge/platform_win32.c
    src/bridge/libfpv-bridge.rc)
  target_link_libraries(libfpv-bridge PRIVATE libfpv::fpv ws2_32 winmm iphlpapi shell32 ole32)
  # the resource's version.rc and build_info_rc.h; the C code sees only include/
  target_include_directories(libfpv-bridge PRIVATE
    $<$<COMPILE_LANGUAGE:RC>:${LIBFPV_GEN_DIR};${PROJECT_SOURCE_DIR}/src/shared>)
  add_dependencies(libfpv-bridge libfpv_build_info)
  target_link_options(libfpv-bridge PRIVATE -static-libgcc)
elseif(LIBFPV_SPLIT_PROCESS AND CMAKE_SYSTEM_NAME STREQUAL "Linux" AND LIBFPV_WITH_SDL)
  # keys and the mouse from the X server, sound through SDL
  find_package(X11 REQUIRED)
  find_package(Threads REQUIRED)
  add_executable(libfpv-bridge src/bridge/main.c src/bridge/png_write.c src/bridge/platform_linux.c)
  target_compile_definitions(libfpv-bridge PRIVATE _GNU_SOURCE)
  target_link_libraries(libfpv-bridge PRIVATE libfpv::fpv libfpv_sdl3 X11::X11 Threads::Threads ${CMAKE_DL_LIBS} m)
  # the libfpv.so next to it, wherever the runtime is
  set_target_properties(libfpv-bridge PROPERTIES BUILD_WITH_INSTALL_RPATH TRUE INSTALL_RPATH "$ORIGIN")
endif()
if(TARGET libfpv-bridge)
  if(LIBFPV_DEV_RUNTIME)
    # never redirects a game to a released runtime's bridge
    target_compile_definitions(libfpv-bridge PRIVATE LIBFPV_DEV_RUNTIME=1)
  endif()
  set_target_properties(libfpv-bridge PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${_fpv_dir})
endif()

if(LIBFPV_WITH_OVERLAY)
  set(IMGUI_DIR ${PROJECT_SOURCE_DIR}/third_party/imgui)
  target_sources(fpv PRIVATE
    ${IMGUI_DIR}/imgui.cpp ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_tables.cpp ${IMGUI_DIR}/imgui_widgets.cpp
    src/client/overlay/overlay.cpp src/client/overlay/bf_cache.cpp src/client/overlay/radio_wizard.cpp
    src/client/overlay/collision_view.cpp)
  target_include_directories(fpv PRIVATE ${IMGUI_DIR})
  # 32-bit indices: the collision view draws far more than 65536 vertices
  # in one list, and fpv_draw_cmd indices are 32-bit anyway
  target_compile_definitions(fpv PRIVATE "ImDrawIdx=unsigned int")
  # ImGui's item hooks: the overlay's layout check names what does not fit
  target_compile_definitions(fpv PRIVATE IMGUI_ENABLE_TEST_ENGINE)
  if(VITA)
    # no processes to open links with (ImGui's default forks one)
    target_compile_definitions(fpv PRIVATE IMGUI_DISABLE_DEFAULT_SHELL_FUNCTIONS)
  endif()
else()
  target_sources(fpv PRIVATE src/client/overlay/overlay_stub.cpp)
endif()

if(LIBFPV_WITH_SDL)
  include(cmake/InternalSDL.cmake)
  target_compile_definitions(fpv PRIVATE LIBFPV_WITH_SDL=1)
  target_link_libraries(fpv PRIVATE libfpv_sdl3)
endif()

# --- tests and examples ----------------------------------------------------------
if(LIBFPV_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
if(LIBFPV_BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()
