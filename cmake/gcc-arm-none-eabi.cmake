# -----------------------------------------------------------------------------
# File: gcc-arm-none-eabi.cmake
#
# GCC ARM embedded toolchain configuration for STM32 projects.
# This file only selects the cross-compiler; all target specific options
# (CPU/FPU flags, optimization, linker script, ...) are defined once in the
# top-level CMakeLists.txt.
#
# NOTE:
#   This file is generated only once,
#   User is free to modify the file as much as necessary.
#
#   Do NOT add -mcpu/-mfpu/-mfloat-abi or a -T <linker script> option here:
#   the top-level CMakeLists.txt already passes them. Duplicating them makes
#   GCC use two different linker scripts at the same time (memory regions are
#   then merged/redeclared and the link fails with "region ... overflowed").
# -----------------------------------------------------------------------------
set(CMAKE_SYSTEM_NAME               Generic)
set(CMAKE_SYSTEM_PROCESSOR          arm)

# Some default GCC settings
# arm-none-eabi- must be part of path environment
set(TOOLCHAIN_PREFIX                arm-none-eabi-)

set(CMAKE_C_COMPILER                ${TOOLCHAIN_PREFIX}gcc)
set(CMAKE_ASM_COMPILER              ${CMAKE_C_COMPILER})
set(CMAKE_CXX_COMPILER              ${TOOLCHAIN_PREFIX}g++)
set(CMAKE_LINKER                    ${TOOLCHAIN_PREFIX}g++)
set(CMAKE_OBJCOPY                   ${TOOLCHAIN_PREFIX}objcopy)
set(CMAKE_SIZE                      ${TOOLCHAIN_PREFIX}size)

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# Libraries required by the toolchain (used by cmake/stm32cubemx/CMakeLists.txt)
set(TOOLCHAIN_LINK_LIBRARIES "m")
