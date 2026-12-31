find_package(Threads REQUIRED)
add_executable(fpv_tests test_main.cpp)
target_link_libraries(fpv_tests PRIVATE libfpv::fpv)
target_include_directories(fpv_tests PRIVATE ${PROJECT_SOURCE_DIR}/src/client)  # overlay/osd_element_names.h
target_compile_definitions(fpv_tests PRIVATE LIBFPV_TEST_DIFF_DIR="${CMAKE_CURRENT_SOURCE_DIR}/diffs")
if(EMSCRIPTEN)
  # Node: real files (the diff corpus, a temporary data folder)
  target_link_options(fpv_tests PRIVATE -sNODERAWFS=1 -sALLOW_MEMORY_GROWTH=1 -sEXIT_RUNTIME=1)
elseif(UNIX AND NOT APPLE)
  target_link_libraries(fpv_tests PRIVATE dl)
endif()
add_test(NAME fpv_tests COMMAND fpv_tests WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
set_tests_properties(fpv_tests PROPERTIES TIMEOUT 900)
# The same suite in a game that passes FPV_INIT_KAMIKAZE: the feature must
# not change a drone that carries no bomb. (The kamikaze_* tests always pass it.)
add_test(NAME fpv_tests_kamikaze COMMAND fpv_tests WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
set_tests_properties(fpv_tests_kamikaze PROPERTIES TIMEOUT 900 ENVIRONMENT "LIBFPV_TEST_KAMIKAZE=1")

# Radio wizard and switch mapping, without the library (pure logic).
add_executable(fpv_wizard_tests test_wizard.cpp ${PROJECT_SOURCE_DIR}/src/client/overlay/radio_wizard.cpp)
target_include_directories(fpv_wizard_tests PRIVATE ${PROJECT_SOURCE_DIR}/src/client ${PROJECT_SOURCE_DIR}/src/shared)
target_compile_features(fpv_wizard_tests PRIVATE cxx_std_17)
add_test(NAME fpv_wizard_tests COMMAND fpv_wizard_tests)

# The drone sound's synth, without the library: Doppler without the frame rate's wobble.
add_executable(fpv_synth_tests test_synth.cpp ${PROJECT_SOURCE_DIR}/src/client/audio/synth.cpp)
target_include_directories(fpv_synth_tests PRIVATE ${PROJECT_SOURCE_DIR}/src/client ${PROJECT_SOURCE_DIR}/src/shared)
target_compile_features(fpv_synth_tests PRIVATE cxx_std_17)
add_test(NAME fpv_synth_tests COMMAND fpv_synth_tests)

# The video link's model, without the library: budget, fading, the line table.
add_executable(fpv_video_tests test_video.cpp ${PROJECT_SOURCE_DIR}/src/shared/video/video_link.cpp)
target_include_directories(fpv_video_tests PRIVATE ${PROJECT_SOURCE_DIR}/src/shared ${PROJECT_SOURCE_DIR}/include
  ${PROJECT_SOURCE_DIR}/docs/renderers)
target_compile_features(fpv_video_tests PRIVATE cxx_std_17)
add_test(NAME fpv_video_tests COMMAND fpv_video_tests)

# The RC link's model, without the library: budget, packets, LQ, dynamic power.
add_executable(fpv_rc_link_tests test_rc_link.cpp ${PROJECT_SOURCE_DIR}/src/shared/rc/rc_link.cpp
  ${PROJECT_SOURCE_DIR}/src/shared/video/video_link.cpp)
target_include_directories(fpv_rc_link_tests PRIVATE ${PROJECT_SOURCE_DIR}/src/shared ${PROJECT_SOURCE_DIR}/include)
target_compile_features(fpv_rc_link_tests PRIVATE cxx_std_17)
add_test(NAME fpv_rc_link_tests COMMAND fpv_rc_link_tests)

# The messages to libfpv-server, without the library: the handshake's struct
# sizes, the same for a 32-bit game and the 64-bit server, and presets sent
# whole. In every desktop build, split or not; the web and the PS Vita have no
# server process.
if(NOT EMSCRIPTEN AND NOT VITA)
  add_executable(fpv_wire_tests test_wire.cpp ${PROJECT_SOURCE_DIR}/src/shared/simapi/wire.cpp
    ${PROJECT_SOURCE_DIR}/src/shared/ipc/socket.cpp)
  target_include_directories(fpv_wire_tests PRIVATE ${PROJECT_SOURCE_DIR}/src/shared ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/third_party)
  target_compile_features(fpv_wire_tests PRIVATE cxx_std_17)
  if(WIN32)
    target_link_libraries(fpv_wire_tests PRIVATE ws2_32)
  endif()
  add_test(NAME fpv_wire_tests COMMAND fpv_wire_tests)
endif()

# The input device the pilot picks ("Fly with"), with a fake device backend.
add_executable(fpv_input_tests test_input.cpp ${PROJECT_SOURCE_DIR}/src/client/input/input.cpp
  ${PROJECT_SOURCE_DIR}/src/shared/util/clock.cpp ${PROJECT_SOURCE_DIR}/src/shared/util/fs.cpp ${PROJECT_SOURCE_DIR}/src/shared/util/log.cpp)
target_include_directories(fpv_input_tests PRIVATE ${PROJECT_SOURCE_DIR}/src/client ${PROJECT_SOURCE_DIR}/src/shared
  ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/third_party)
target_compile_features(fpv_input_tests PRIVATE cxx_std_17)
target_link_libraries(fpv_input_tests PRIVATE Threads::Threads)  # its log's thread (glibc before 2.34)
add_test(NAME fpv_input_tests COMMAND fpv_input_tests)

# The log's real-time threads, without the library: a slow log callback
# never holds the simulation.
add_executable(fpv_log_tests test_log.cpp ${PROJECT_SOURCE_DIR}/src/shared/util/log.cpp)
target_include_directories(fpv_log_tests PRIVATE ${PROJECT_SOURCE_DIR}/src/shared)
target_compile_features(fpv_log_tests PRIVATE cxx_std_17)
target_link_libraries(fpv_log_tests PRIVATE Threads::Threads)
add_test(NAME fpv_log_tests COMMAND fpv_log_tests)

# Flight recording and replay, without the library: the format (old files
# read by newer code), the recorder's flights and size limit.
add_executable(fpv_replay_tests test_replay.cpp
  ${PROJECT_SOURCE_DIR}/src/client/replay/format.cpp ${PROJECT_SOURCE_DIR}/src/client/replay/recorder.cpp
  ${PROJECT_SOURCE_DIR}/src/client/replay/recording.cpp
  ${PROJECT_SOURCE_DIR}/src/shared/util/fs.cpp ${PROJECT_SOURCE_DIR}/src/shared/util/log.cpp
  $<TARGET_OBJECTS:fpv_zstd>)
target_include_directories(fpv_replay_tests PRIVATE ${PROJECT_SOURCE_DIR}/src/client ${PROJECT_SOURCE_DIR}/src/shared
  ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/third_party ${ZSTD_DIR})
target_compile_features(fpv_replay_tests PRIVATE cxx_std_17)
target_link_libraries(fpv_replay_tests PRIVATE Threads::Threads)
if(EMSCRIPTEN)
  target_link_options(fpv_replay_tests PRIVATE -sNODERAWFS=1 -sALLOW_MEMORY_GROWTH=1 -sEXIT_RUNTIME=1)
endif()
add_test(NAME fpv_replay_tests COMMAND fpv_replay_tests)

# Time on sticks, without the library: the durations' text, armed time and
# two games adding to one shared file.
add_executable(fpv_time_on_sticks_tests test_time_on_sticks.cpp
  ${PROJECT_SOURCE_DIR}/src/client/util/time_on_sticks.cpp
  ${PROJECT_SOURCE_DIR}/src/shared/util/fs.cpp ${PROJECT_SOURCE_DIR}/src/shared/util/log.cpp)
target_include_directories(fpv_time_on_sticks_tests PRIVATE ${PROJECT_SOURCE_DIR}/src/client
  ${PROJECT_SOURCE_DIR}/src/shared ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/third_party)
target_compile_features(fpv_time_on_sticks_tests PRIVATE cxx_std_17)
target_link_libraries(fpv_time_on_sticks_tests PRIVATE Threads::Threads)
if(EMSCRIPTEN)
  target_link_options(fpv_time_on_sticks_tests PRIVATE -sNODERAWFS=1 -sALLOW_MEMORY_GROWTH=1 -sEXIT_RUNTIME=1)
endif()
add_test(NAME fpv_time_on_sticks_tests COMMAND fpv_time_on_sticks_tests)

# The client and the shared code never include Betaflight, SimITL or the
# server's headers (docs/DECISIONS.md, D37).
add_test(NAME license_boundary
  COMMAND ${CMAKE_COMMAND} -DSRC=${PROJECT_SOURCE_DIR} -P ${PROJECT_SOURCE_DIR}/tools/check-boundary.cmake)

# The bridge's collision (src/bridge/ray_hits.h) with window-sized gaps, walls
# and the ground, without the bridge program: on every platform.
add_executable(fpv_bridge_gap_tests test_bridge_gaps.cpp)
target_include_directories(fpv_bridge_gap_tests PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_compile_features(fpv_bridge_gap_tests PRIVATE cxx_std_17)
target_link_libraries(fpv_bridge_gap_tests PRIVATE libfpv::fpv)
if(EMSCRIPTEN)
  target_link_options(fpv_bridge_gap_tests PRIVATE -sNODERAWFS=1 -sALLOW_MEMORY_GROWTH=1 -sEXIT_RUNTIME=1)
elseif(UNIX AND NOT APPLE)
  target_link_libraries(fpv_bridge_gap_tests PRIVATE dl)
endif()
add_test(NAME bridge_gaps COMMAND fpv_bridge_gap_tests WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
set_tests_properties(bridge_gaps PROPERTIES TIMEOUT 600)

# libfpv-bridge as a game's mod uses it (tests/bridge_client.c): refused
# hellos, a flight, then on Linux another version's bridge. Windows and Linux
# split builds, where the bridge is built.
if(TARGET libfpv-bridge)
  add_executable(bridge_client bridge_client.c)
  target_include_directories(bridge_client PRIVATE ${PROJECT_SOURCE_DIR}/include)
  target_compile_features(bridge_client PRIVATE c_std_11)
  if(WIN32)
    target_link_libraries(bridge_client PRIVATE ws2_32)
    target_link_options(bridge_client PRIVATE -static-libgcc)
  else()
    target_compile_definitions(bridge_client PRIVATE _GNU_SOURCE)
    target_link_libraries(bridge_client PRIVATE m)
  endif()
  add_dependencies(bridge_client libfpv-bridge)
  add_test(NAME bridge_protocol COMMAND bridge_client $<TARGET_FILE:libfpv-bridge>)
  set_tests_properties(bridge_protocol PROPERTIES TIMEOUT 120)
  # The keyboard, the mouse and the window in front, on an X server of the
  # test's own: XWayland refuses XTEST's keys.
  if(NOT WIN32 AND X11_XTest_FOUND)
    target_compile_definitions(bridge_client PRIVATE BRIDGE_CLIENT_X11=1)
    target_link_libraries(bridge_client PRIVATE X11::X11 X11::Xtst)
    find_program(XVFB_RUN xvfb-run)
    if(XVFB_RUN)
      add_test(NAME bridge_input COMMAND ${XVFB_RUN} -a $<TARGET_FILE:bridge_client> $<TARGET_FILE:libfpv-bridge> --input)
      set_tests_properties(bridge_input PROPERTIES TIMEOUT 120)
    endif()
  endif()
endif()
