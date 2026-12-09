# CMake Cross-Compilation Toolchain for NVIDIA Jetson Orin NX (aarch64-linux-gnu, JetPack 6)
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

set(TOOLCHAIN_TRIPLE aarch64-linux-gnu)

find_program(CMAKE_C_COMPILER NAMES ${TOOLCHAIN_TRIPLE}-gcc clang)
find_program(CMAKE_CXX_COMPILER NAMES ${TOOLCHAIN_TRIPLE}-g++ clang++)

if(CMAKE_C_COMPILER MATCHES "clang$")
    set(CMAKE_C_COMPILER_TARGET aarch64-unknown-linux-gnu)
endif()
if(CMAKE_CXX_COMPILER MATCHES "clang\\+\\+$")
    set(CMAKE_CXX_COMPILER_TARGET aarch64-unknown-linux-gnu)
endif()

if(DEFINED ENV{JETPACK_SYSROOT} AND EXISTS "$ENV{JETPACK_SYSROOT}")
    set(CMAKE_SYSROOT "$ENV{JETPACK_SYSROOT}")
endif()

# JetPack 6 / Orin NX library & header search roots
list(APPEND CMAKE_PREFIX_PATH
    "/usr/aarch64-linux-gnu"
    "/usr/lib/aarch64-linux-gnu"
    "/usr/local/cuda"
)

set(CMAKE_CXX_FLAGS_INIT "-march=armv8.2-a+fp16+crypto -mcpu=cortex-a78ae")
set(CMAKE_C_FLAGS_INIT "-march=armv8.2-a+fp16+crypto -mcpu=cortex-a78ae")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
