# control.plugin.wasm: the toolkit's blocks as the engine's WebAssembly host plugin (plugin ABI 1), so Simplicial loads
# them without a compiler on the user's machine. Built by wasm/build.sh in paperboat's pinned build image, against the
# engine's WebAssembly SDK there (PAPERBOAT_SDK) with its flags, offline: mpc, lp_step and nmpc solve with the
# optimization toolkit's sources (OPTIMIZATION), with OSQP and QDLDL from their tarballs and the image's NLopt.
cmake_minimum_required(VERSION 3.25)
project(control_wasm LANGUAGES C CXX)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "WASI")
  message(FATAL_ERROR "control.plugin.wasm is WebAssembly: configure with wasi-sdk's toolchain (wasm/build.sh)")
endif()
set(PAPERBOAT_SDK "" CACHE PATH "The engine's WebAssembly SDK (the build image's PAPERBOAT_SDK)")
set(OPTIMIZATION "" CACHE PATH "The optimization toolkit's folder (engine/toolkit/optimization)")
set(OSQP_TARBALL "" CACHE FILEPATH "OSQP v1.0.0's source tarball")
set(QDLDL_TARBALL "" CACHE FILEPATH "QDLDL v0.1.8's source tarball")
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE BOTH)  # the SDK is outside wasi-sdk's sysroot
find_package(Paperboat CONFIG REQUIRED PATHS "${PAPERBOAT_SDK}" NO_DEFAULT_PATH)

# No path of the machine that built it in the module, and OSQP's C with the engine's float rule too.
get_filename_component(toolkit "${CMAKE_CURRENT_SOURCE_DIR}/../engine/toolkit/control" ABSOLUTE)
add_compile_options(-ffp-contract=off "-ffile-prefix-map=${toolkit}=/control"
  "-ffile-prefix-map=${OPTIMIZATION}=/optimization" "-ffile-prefix-map=${CMAKE_BINARY_DIR}=/build")

# OSQP as optimization's wasm/CMakeLists.txt builds it
include(FetchContent)
set(OSQP_BUILD_SHARED_LIB OFF CACHE BOOL "" FORCE)
set(OSQP_BUILD_STATIC_LIB ON CACHE BOOL "" FORCE)
set(OSQP_BUILD_DEMO_EXE OFF CACHE BOOL "" FORCE)
set(OSQP_BUILD_UNITTESTS OFF CACHE BOOL "" FORCE)
set(OSQP_ENABLE_PRINTING ON CACHE BOOL "" FORCE)
set(OSQP_ENABLE_INTERRUPT OFF CACHE BOOL "" FORCE)  # signals: none in WASI
# Declared first, so OSQP's own declaration (a git clone of the tag) is not used
FetchContent_Declare(qdldl URL "${QDLDL_TARBALL}"
  URL_HASH SHA256=ecf113fd6ad8714f16289eb4d5f4d8b27842b6775b978c39def5913f983f6daa DOWNLOAD_EXTRACT_TIMESTAMP ON)
FetchContent_Declare(osqp URL "${OSQP_TARBALL}"
  URL_HASH SHA256=dd6a1c2e7e921485697d5e7cdeeb043c712526c395b3700601f51d472a7d8e48 DOWNLOAD_EXTRACT_TIMESTAMP ON)
FetchContent_MakeAvailable(osqp)
find_package(NLopt 2.11.0 EXACT CONFIG REQUIRED PATHS "${PAPERBOAT_SDK}" NO_DEFAULT_PATH)

file(GLOB blocks CONFIGURE_DEPENDS "${toolkit}/src/control/*/*.cpp")
paperboat_add_toolkit_plugin(control_plugin NAME control
  SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/plugin.cpp" "${toolkit}/src/register.cpp" ${blocks}
    "${OPTIMIZATION}/src/solver.cpp" "${OPTIMIZATION}/src/nlp.cpp"
  INCLUDE_DIRS "${toolkit}/include" "${toolkit}/src" "${OPTIMIZATION}/include" "${OPTIMIZATION}/src"
  LIBRARIES osqpstatic NLopt::nlopt)
