#此文件从模板自动生成! 请勿更改!
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_VERSION 1)
cmake_minimum_required(VERSION 4.4)

# specify cross-compilers and tools
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_AR arm-none-eabi-ar)
set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
set(CMAKE_OBJDUMP arm-none-eabi-objdump)
set(SIZE arm-none-eabi-size)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# project settings
project(27Heavy_Chassis C CXX ASM)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_C_STANDARD 11)

# Hardware floating point
add_compile_definitions(
        ARM_MATH_CM7
        ARM_MATH_MATRIX_CHECK
        ARM_MATH_ROUNDING
)

add_compile_options(-mfloat-abi=hard -mfpu=fpv4-sp-d16)
add_link_options(-mfloat-abi=hard -mfpu=fpv4-sp-d16)

# Software floating point
#add_compile_options(-mfloat-abi=soft)

add_compile_options(
        -mcpu=cortex-m7
        -mthumb
        -mthumb-interwork
)

add_compile_options(
        -ffunction-sections
        -fdata-sections
        -fno-common
        -fmessage-length=0
)

# uncomment to mitigate c++17 absolute addresses warnings
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-register")

# Enable assembler files preprocessing
add_compile_options(
        $<$<COMPILE_LANGUAGE:ASM>:-x$<SEMICOLON>assembler-with-cpp>
)

# Optimization settings
if ("${CMAKE_BUILD_TYPE}" STREQUAL "Release")
    message(STATUS "Maximum optimization for speed")
    add_compile_options(-Ofast)

elseif ("${CMAKE_BUILD_TYPE}" STREQUAL "RelWithDebInfo")
    message(STATUS "Maximum optimization for speed, debug info included")
    add_compile_options(-Ofast -g)

elseif ("${CMAKE_BUILD_TYPE}" STREQUAL "MinSizeRel")
    message(STATUS "Maximum optimization for size")
    add_compile_options(-Os)

else ()
    message(STATUS "Minimal optimization, debug info included")
    add_compile_options(-Og -g)

endif ()

# System include directories
include_directories(
        Core/Inc
        Drivers/STM32H7xx_HAL_Driver/Inc
        Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
        Drivers/CMSIS/Device/ST/STM32H7xx/Include
        Drivers/CMSIS/Include
        USB_DEVICE/App
        USB_DEVICE/Target
        Middlewares/ST/STM32_USB_Device_Library/Core/Inc
        Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
)

# User include_directories BEGIN

include_directories(
        User_File
        Middlewares/ST/ARM/DSP/Inc
)

# User include_directories END

# Preprocessor definitions
add_definitions(
        -DDEBUG
        -DUSE_PWR_LDO_SUPPLY
        -DUSE_HAL_DRIVER
        -DSTM32H723xx
)

# Source files
file(
        GLOB_RECURSE SOURCES

        "Core/*.*"
        "Middlewares/*.*"
        "Drivers/*.*"
        "USB_DEVICE/*.*"

        # User file BEGIN

        "User_File/*.*"

        # User file END
)

# Exclude duplicate USB CDC C source
# Keep the original C++ implementation
if (EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/USB_DEVICE/App/usbd_cdc_if.cpp")

    list(REMOVE_ITEM SOURCES
            "${CMAKE_CURRENT_SOURCE_DIR}/USB_DEVICE/App/usbd_cdc_if.c"
    )

endif ()

# Linker script
set(
        LINKER_SCRIPT
        ${CMAKE_SOURCE_DIR}/STM32H723VGTX_FLASH.ld
)

# Link options
add_link_options(
        -Wl,-gc-sections,--print-memory-usage,-Map=${PROJECT_BINARY_DIR}/${PROJECT_NAME}.map
)

add_link_options(
        -mcpu=cortex-m7
        -mthumb
        -mthumb-interwork
)

add_link_options(-T ${LINKER_SCRIPT})

# Executable target
add_executable(
        ${PROJECT_NAME}.elf
        ${SOURCES}
        ${LINKER_SCRIPT}
        User_File/2_Device/Remote/dr16.cpp
        User_File/2_Device/Remote/dr16.h
        User_File/3_Heavy/Debug.cpp
        User_File/3_Heavy/Debug.h
        User_File/3_Heavy/ChassisControl.cpp
        User_File/3_Heavy/ChassisControl.h
        User_File/3_Heavy/ChassisKinematics.cpp
        User_File/3_Heavy/ChassisKinematics.h
        User_File/3_Heavy/ChassisClimbingMotorControl.cpp
        User_File/3_Heavy/ChassisClimbingMotorControl.h
        User_File/2_Device/Radar/VL53L0X.cpp
        User_File/2_Device/Radar/VL53L0X.h
        User_File/3_Heavy/PowerControl.cpp
        User_File/3_Heavy/PowerControl.h
        User_File/3_Heavy/InterBoardCommunication.cpp
        User_File/3_Heavy/InterBoardCommunication.h
        User_File/3_Heavy/GimbalYaw.cpp
        User_File/3_Heavy/GimbalYaw.h
        User_File/2_Device/Motor/Motor_Ktech/dvc_motor_ktech.cpp
        User_File/2_Device/Motor/Motor_Ktech/dvc_motor_ktech.h
        User_File/3_Heavy/ChassisFSM.cpp
        User_File/3_Heavy/ChassisFSM.h
)

# User link_libraries BEGIN

target_link_libraries(
        ${PROJECT_NAME}.elf
        "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib/libarm_cortexM7lfsp_math.a"
)

# User link_libraries END

# Output files
set(HEX_FILE ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.hex)
set(BIN_FILE ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.bin)

# Generate HEX and BIN files
add_custom_command(
        TARGET ${PROJECT_NAME}.elf POST_BUILD

        COMMAND ${CMAKE_OBJCOPY}
        -Oihex
        $<TARGET_FILE:${PROJECT_NAME}.elf>
        ${HEX_FILE}

        COMMAND ${CMAKE_OBJCOPY}
        -Obinary
        $<TARGET_FILE:${PROJECT_NAME}.elf>
        ${BIN_FILE}

        COMMENT "Building ${HEX_FILE}
Building ${BIN_FILE}"
)

include(User_Config/STM32Flash.cmake)
stm32_add_flash_target(${PROJECT_NAME}.elf
        "${CMAKE_CURRENT_LIST_DIR}/User_Config/atk-hswldbg-stm32h723.cfg")
