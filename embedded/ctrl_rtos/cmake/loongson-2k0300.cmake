# CMake toolchain profile for Loongson 2K0300 / LA264.
#
# Supported compiler layouts include:
#   loongarch64-linux-gnu-gcc
#   loongarch64-newlib-elf-gcc
#
# The actual SDK may provide a different prefix. Override:
#   -DLOONGARCH_TRIPLE=...
#   -DLOONGARCH_TOOLCHAIN_ROOT=/path/to/sdk

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR loongarch64)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(LOONGARCH_TRIPLE
    "$ENV{LOONGARCH_TRIPLE}"
    CACHE STRING "LoongArch compiler prefix without the -gcc suffix")
set(LOONGARCH_TOOLCHAIN_ROOT
    "$ENV{LOONGARCH_TOOLCHAIN_ROOT}"
    CACHE PATH "LoongArch toolchain or SDK root")
set(LOONGARCH_SYSROOT
    "$ENV{LOONGARCH_SYSROOT}"
    CACHE PATH "Optional LoongArch sysroot")

set(_loongarch_bin "")
if(LOONGARCH_TOOLCHAIN_ROOT)
    if(EXISTS "${LOONGARCH_TOOLCHAIN_ROOT}/bin")
        set(_loongarch_bin "${LOONGARCH_TOOLCHAIN_ROOT}/bin")
    else()
        set(_loongarch_bin "${LOONGARCH_TOOLCHAIN_ROOT}")
    endif()
endif()

if(NOT LOONGARCH_TRIPLE)
    set(_loongarch_candidates
        loongarch64-linux-gnu
        loongarch64-newlib-elf
    )
else()
    set(_loongarch_candidates "${LOONGARCH_TRIPLE}")
endif()

set(_loongarch_compiler_names "")
foreach(_candidate IN LISTS _loongarch_candidates)
    list(APPEND _loongarch_compiler_names "${_candidate}-gcc")
endforeach()

find_program(
    CMAKE_C_COMPILER
    NAMES ${_loongarch_compiler_names}
    PATHS "${_loongarch_bin}"
    NO_DEFAULT_PATH
)
if(NOT CMAKE_C_COMPILER)
    find_program(
        CMAKE_C_COMPILER
        NAMES ${_loongarch_compiler_names}
    )
endif()
if(NOT CMAKE_C_COMPILER)
    message(FATAL_ERROR
        "LoongArch GCC not found. Set LOONGARCH_TRIPLE and/or "
        "LOONGARCH_TOOLCHAIN_ROOT.")
endif()

get_filename_component(_loongarch_compiler_dir "${CMAKE_C_COMPILER}" DIRECTORY)
get_filename_component(_loongarch_compiler_name "${CMAKE_C_COMPILER}" NAME)
string(REGEX REPLACE "-gcc$" "" _loongarch_prefix "${_loongarch_compiler_name}")

find_program(
    CMAKE_AR
    NAMES "${_loongarch_prefix}-ar"
    PATHS "${_loongarch_compiler_dir}"
    NO_DEFAULT_PATH
)
find_program(
    CMAKE_RANLIB
    NAMES "${_loongarch_prefix}-ranlib"
    PATHS "${_loongarch_compiler_dir}"
    NO_DEFAULT_PATH
)
find_program(
    CMAKE_OBJCOPY
    NAMES "${_loongarch_prefix}-objcopy"
    PATHS "${_loongarch_compiler_dir}"
    NO_DEFAULT_PATH
)
find_program(
    CMAKE_OBJDUMP
    NAMES "${_loongarch_prefix}-objdump"
    PATHS "${_loongarch_compiler_dir}"
    NO_DEFAULT_PATH
)

if(LOONGARCH_SYSROOT)
    set(CMAKE_SYSROOT "${LOONGARCH_SYSROOT}")
endif()

# Keep ISA/ABI selection explicit because the installed SDK decides whether
# the board image uses LP64D, LP64S, or a vendor-specific multilib variant.
set(LOONGARCH_ARCH_FLAGS
    "$ENV{LOONGARCH_ARCH_FLAGS}"
    CACHE STRING "Optional -march/-mabi flags for the 2K0300 build")
if(LOONGARCH_ARCH_FLAGS)
    set(CMAKE_C_FLAGS_INIT "${LOONGARCH_ARCH_FLAGS}")
endif()

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
