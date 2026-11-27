cmake_minimum_required(VERSION 3.16)
project(qfit CXX)

# qfit: incremental fitter on top of a Quartus base fit (see README.md).
# MISTRAL_ROOT is the Mistral source tree (Cyclone V bitstream database);
# nix/qfit.nix pins the same revision nextpnr-mistral uses.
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

add_executable(qfit src/main.cc src/physnet.cc src/decode.cc src/route.cc src/eco.cc)
target_include_directories(qfit PRIVATE ${MISTRAL_ROOT}/libmistral)
target_link_libraries(qfit PRIVATE mistral lzma)
