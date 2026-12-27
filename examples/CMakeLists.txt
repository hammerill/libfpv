if(VITA)
  # The PS Vita benchmark (vita/bench.c), as an app: fpv_vita_bench.vpk
  include("$ENV{VITASDK}/share/vita.cmake" REQUIRED)
  add_executable(fpv_vita_bench vita/bench.c)
  target_link_libraries(fpv_vita_bench PRIVATE libfpv::fpv
    vitaGL vitashark SceShaccCgExt mathneon taihen_stub SceShaccCg_stub SceKernelDmacMgr_stub
    SceGxm_stub SceDisplay_stub SceCommonDialog_stub SceAppUtil_stub SceSysmodule_stub SceIofilemgr_stub
    ScePower_stub SceCtrl_stub SceTouch_stub SceHid_stub SceMotion_stub SceAudio_stub SceAppMgr_stub
    SceKernelThreadMgr_stub stdc++ m)
  # room for the tables vita-elf-create adds after the code: without it,
  # whether they fit depends on the code's size (docs/VITA.md)
  target_link_options(fpv_vita_bench PRIVATE -Wl,--defsym=__sce_headroom=0x4000)
  target_compile_definitions(fpv_vita_bench PRIVATE BENCH_LOOP_HZ=$<IF:$<BOOL:${LIBFPV_SIM_LOOP_HZ}>,${LIBFPV_SIM_LOOP_HZ},8000>)
  vita_create_self(fpv_vita_bench.self fpv_vita_bench UNSAFE)
  vita_create_vpk(fpv_vita_bench.vpk LFPV00001 fpv_vita_bench.self
    VERSION 01.00 NAME "libfpv bench")
  return()
endif()

add_executable(fpv_minimal minimal.c)
target_link_libraries(fpv_minimal PRIVATE libfpv::fpv)

# The standalone "game": its own SDL3 (video + audio) + OpenGL 3.3.
if(EMSCRIPTEN)
  # libfpv has no SDL in browser builds; the game brings its own
  include(${PROJECT_SOURCE_DIR}/cmake/InternalSDL.cmake)
endif()
if(TARGET SDL3::SDL3-static)
  add_executable(fpv_standalone standalone/main.cpp)
  target_include_directories(fpv_standalone PRIVATE standalone ${PROJECT_SOURCE_DIR}/docs/renderers)
  # the car (car.h): nlohmann/json and stb_image read its .glb
  target_include_directories(fpv_standalone PRIVATE ${PROJECT_SOURCE_DIR}/third_party)
  set(_car_model ${PROJECT_SOURCE_DIR}/docs/models/clio3/clio3.glb)
  if(EMSCRIPTEN)
    target_link_options(fpv_standalone PRIVATE "SHELL:--embed-file ${_car_model}@/clio3.glb")
    set_property(TARGET fpv_standalone APPEND PROPERTY LINK_DEPENDS ${_car_model})
  else()
    # beside the executable, where it looks for it (copied again whenever it changes)
    set(_car_copy ${CMAKE_CURRENT_BINARY_DIR}/clio3.glb)
    add_custom_command(OUTPUT ${_car_copy}
      COMMAND ${CMAKE_COMMAND} -E copy_if_different ${_car_model} ${_car_copy}
      DEPENDS ${_car_model} VERBATIM)
    add_custom_target(fpv_standalone_car DEPENDS ${_car_copy})
    add_dependencies(fpv_standalone fpv_standalone_car)
  endif()
  target_link_libraries(fpv_standalone PRIVATE libfpv::fpv SDL3::SDL3-static)
  if(WIN32)
    target_link_options(fpv_standalone PRIVATE -static-libgcc -static-libstdc++ -static)
    set_target_properties(fpv_standalone PROPERTIES WIN32_EXECUTABLE OFF)
  endif()
  # A `diff all` the game imports on its first run (assets/configs)
  set(LIBFPV_STANDALONE_BF_CONFIG "" CACHE FILEPATH "Betaflight diff fpv_standalone starts with")
  if(LIBFPV_STANDALONE_BF_CONFIG)
    get_filename_component(_bf_config ${LIBFPV_STANDALONE_BF_CONFIG} ABSOLUTE BASE_DIR ${PROJECT_SOURCE_DIR})
    if(NOT EXISTS ${_bf_config})
      message(FATAL_ERROR "LIBFPV_STANDALONE_BF_CONFIG: ${_bf_config} not found")
    endif()
    if(EMSCRIPTEN)
      # into the page's virtual file system, beside the persistent data dir
      target_link_options(fpv_standalone PRIVATE "SHELL:--embed-file ${_bf_config}@/bf_config.txt")
      target_compile_definitions(fpv_standalone PRIVATE FPV_STANDALONE_BF_CONFIG="/bf_config.txt")
      set_property(TARGET fpv_standalone APPEND PROPERTY LINK_DEPENDS ${_bf_config})
    else()
      target_compile_definitions(fpv_standalone PRIVATE FPV_STANDALONE_BF_CONFIG="${_bf_config}")
    endif()
  endif()
  if(EMSCRIPTEN)
    # The web page: everything in <build>/web (index.html, index.js,
    # index.wasm), ready for any static web host (docs/WEB.md).
    set_target_properties(fpv_standalone PROPERTIES OUTPUT_NAME index SUFFIX .html
      RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/web)
    target_link_options(fpv_standalone PRIVATE
      -sMIN_WEBGL_VERSION=2 -sMAX_WEBGL_VERSION=2 -sALLOW_MEMORY_GROWTH=1 -sENVIRONMENT=web
      "SHELL:--shell-file ${CMAKE_CURRENT_SOURCE_DIR}/standalone/web/shell.html")
    set_property(TARGET fpv_standalone APPEND PROPERTY LINK_DEPENDS
      ${CMAKE_CURRENT_SOURCE_DIR}/standalone/web/shell.html ${PROJECT_SOURCE_DIR}/src/web/libfpv_web.js)
  endif()
endif()

# Windows loads a DLL from the exe's folder first: copy the fresh libfpv.dll
# beside the examples on every build, so a stale copy there never shadows it
# (and a clean build folder runs at all). A split build's libfpv.dll starts
# libfpv-server and reads libfpv-fonts/ and libfpv-presets/ from its own
# folder, so those come along too.
get_target_property(_fpv_type fpv TYPE)
if(WIN32 AND _fpv_type STREQUAL "SHARED_LIBRARY")
  set(_split_copies "")
  if(TARGET libfpv-server)
    set(_split_copies
      COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:libfpv-server> $<TARGET_FILE_DIR:@EXAMPLE@>
      COMMAND ${CMAKE_COMMAND} -E rm -rf $<TARGET_FILE_DIR:@EXAMPLE@>/libfpv-fonts $<TARGET_FILE_DIR:@EXAMPLE@>/libfpv-presets
      COMMAND ${CMAKE_COMMAND} -E copy_directory $<TARGET_FILE_DIR:fpv>/libfpv-fonts $<TARGET_FILE_DIR:@EXAMPLE@>/libfpv-fonts
      COMMAND ${CMAKE_COMMAND} -E copy_directory $<TARGET_FILE_DIR:fpv>/libfpv-presets $<TARGET_FILE_DIR:@EXAMPLE@>/libfpv-presets)
  endif()
  foreach(_example fpv_minimal fpv_standalone)
    if(TARGET ${_example})
      string(REPLACE "@EXAMPLE@" "${_example}" _copies "${_split_copies}")
      add_custom_command(TARGET ${_example} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:fpv> $<TARGET_FILE_DIR:${_example}>
        ${_copies}
        VERBATIM)
    endif()
  endforeach()
endif()
