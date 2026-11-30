cmake_minimum_required(VERSION 3.16)
project(shellbits CXX)

# qcvFitter gate G3: bit ownership and diff of Cyclone V bitstreams.
# MISTRAL_ROOT: Mistral source at the revision qfit pins (ebfc0dd).
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(NOT MISTRAL_ROOT)
  message(FATAL_ERROR "set -DMISTRAL_ROOT=<mistral source>")
endif()
add_compile_options("SHELL:-include array" "SHELL:-include cstdint")
set(MISTRAL_DONT_INSTALL ON)
add_subdirectory(${MISTRAL_ROOT} ${CMAKE_BINARY_DIR}/mistral)

add_executable(shellbits shellbits.cc)
target_include_directories(shellbits PRIVATE ${MISTRAL_ROOT}/libmistral)
target_link_libraries(shellbits PRIVATE mistral lzma)
