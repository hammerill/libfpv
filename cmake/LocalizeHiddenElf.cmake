# Makes the hidden, non-weak symbols of an ELF relocatable object local, as
# tools/wasm-localize-hidden.py does for WebAssembly:
#   cmake -DREADELF=... -DOBJCOPY=... -DOBJ_IN=in.o -DOBJ_OUT=out.o -P LocalizeHiddenElf.cmake
#
# Static builds (the PS Vita) link libfpv, Betaflight, Dear ImGui and fmt into
# one relocatable object; local symbols cannot meet the game's own (a C
# game's init() or delay(), the game's own ImGui). Weak symbols (inline
# functions, template instances) stay global: `objcopy --localize-hidden`
# would localize them too, and a weak reference from the game's C++ runtime
# to one of them (the vtable of std::ctype<char> refers to its inline
# do_widen and do_narrow) would then resolve to 0, a call to address 0.
# SPDX-License-Identifier: GPL-3.0-or-later
foreach(v READELF OBJCOPY OBJ_IN OBJ_OUT)
  if(NOT ${v})
    message(FATAL_ERROR "LocalizeHiddenElf: ${v} not set")
  endif()
endforeach()

execute_process(COMMAND ${READELF} -sW ${OBJ_IN}
  OUTPUT_VARIABLE table RESULT_VARIABLE rc)
if(NOT rc EQUAL 0)
  message(FATAL_ERROR "LocalizeHiddenElf: ${READELF} failed on ${OBJ_IN}")
endif()

# readelf -sW: "Num: Value Size Type Bind Vis Ndx Name"
string(REPLACE ";" "\\;" table "${table}")
string(REPLACE "\n" ";" lines "${table}")
set(names "")
set(count 0)
foreach(line IN LISTS lines)
  if(line MATCHES "^ *[0-9]+: +[0-9a-f]+ +[0-9]+ +[A-Z_]+ +GLOBAL +HIDDEN +([0-9]+|ABS|COM) +(.+)$")
    string(APPEND names "${CMAKE_MATCH_2}\n")
    math(EXPR count "${count} + 1")
  endif()
endforeach()

set(list_file ${OBJ_OUT}.localize)
file(WRITE ${list_file} "${names}")
execute_process(COMMAND ${OBJCOPY} --localize-symbols=${list_file} ${OBJ_IN} ${OBJ_OUT}
  RESULT_VARIABLE rc)
file(REMOVE ${list_file})
if(NOT rc EQUAL 0)
  message(FATAL_ERROR "LocalizeHiddenElf: ${OBJCOPY} failed")
endif()
message(STATUS "LocalizeHiddenElf: ${count} hidden symbols made local, weak ones kept")
