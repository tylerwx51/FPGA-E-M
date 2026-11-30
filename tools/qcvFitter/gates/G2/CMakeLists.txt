cmake_minimum_required(VERSION 3.16)
project(g2tiles CXX)

# G2 gate: tile translation signatures on Mistral's Cyclone V routing graph.
# MISTRAL_ROOT is the Mistral source tree (same revision as tools/qfit).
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

add_executable(g2tiles g2tiles.cc)
target_include_directories(g2tiles PRIVATE ${MISTRAL_ROOT}/libmistral)
target_link_libraries(g2tiles PRIVATE mistral lzma)
