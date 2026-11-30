cmake_minimum_required(VERSION 3.16)
project(qcvfitter CXX)

# qcvFitter: from-scratch fitter for the DE10-Nano's Cyclone V (see PLAN.md,
# README.md). MISTRAL_ROOT is the Mistral source tree at the revision qfit pins.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(NOT MISTRAL_ROOT)
  message(FATAL_ERROR "set -DMISTRAL_ROOT=<mistral source>")
endif()

# The pinned Mistral misses a couple of standard includes for current GCC.
add_compile_options("SHELL:-include array" "SHELL:-include cstdint")
set(MISTRAL_DONT_INSTALL ON)
add_subdirectory(${MISTRAL_ROOT} ${CMAKE_BINARY_DIR}/mistral)

# qfit's decoder, physical-netlist extraction and A* router, compiled from
# where they live (tools/qfit/src) so both tools share one copy of the code.
# qfit's own build is unaffected.
set(QFIT_SRC ${CMAKE_CURRENT_SOURCE_DIR}/../qfit/src)
add_library(qfit_core STATIC ${QFIT_SRC}/physnet.cc ${QFIT_SRC}/decode.cc ${QFIT_SRC}/route.cc)
target_include_directories(qfit_core PUBLIC ${QFIT_SRC} ${MISTRAL_ROOT}/libmistral)
target_link_libraries(qfit_core PUBLIC mistral lzma)

# Everything except main(): readers, formats, device model, stage commands.
# Every .cc under src/ except main.cc is part of the library, found by glob so
# that packages add files without editing this list. Rerun cmake (build.sh
# does) after adding a file.
file(GLOB_RECURSE QCV_SRC CONFIGURE_DEPENDS src/*.cc)
list(FILTER QCV_SRC EXCLUDE REGEX "/src/main\\.cc$")
add_library(qcv_core STATIC ${QCV_SRC})
target_include_directories(qcv_core PUBLIC src)
target_link_libraries(qcv_core PUBLIC qfit_core)
target_compile_options(qcv_core PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-deprecated-declarations)

add_executable(qcvfitter src/main.cc)
target_link_libraries(qcvfitter PRIVATE qcv_core)

enable_testing()
add_subdirectory(tests)
