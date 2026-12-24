cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME chaox)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# 编译期电机总开关（注入 Core/Src/motor.c 的 CHAOX_MOTOR_DISABLE）：
#   1 = 电机禁转测试版（默认，安全；电机输出函数只做 Motor_Stop）
#   0 = 正常输出电机
# 切换：cmake -S . -B build/Debug -DCHAOX_MOTOR_DISABLE=0（或 flash.py --motor / 勾选「启动马达」）
set(CHAOX_MOTOR_DISABLE "1" CACHE STRING "1 = 电机禁转测试版（默认）；0 = 正常输出电机")
if(NOT CHAOX_MOTOR_DISABLE MATCHES "^[01]$")
    message(FATAL_ERROR "CHAOX_MOTOR_DISABLE 只能是 0 或 1，当前值: '${CHAOX_MOTOR_DISABLE}'")
endif()

# 无视觉组按赛题三处数字选路，保持与 flash.py 的电机开关独立。
set(CHAOX_ROUTE "246" CACHE STRING "无视觉路线 [23][45][6789]")
if(NOT CHAOX_ROUTE MATCHES "^[23][45][6789]$")
    message(FATAL_ERROR "CHAOX_ROUTE 应为 [23][45][6789]，当前值 ${CHAOX_ROUTE}")
endif()
message(STATUS "CHAOX_ROUTE=${CHAOX_ROUTE}")
set_source_files_properties(Core/Src/mission.c PROPERTIES
    COMPILE_DEFINITIONS "CHAOX_ROUTE=${CHAOX_ROUTE}")

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # 用户手写模块：电机驱动、编码器、循迹、PID、视觉串口、MPU6050、运动原语、冒烟诊断、赛题任务状态机
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/encoder.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/track.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/PID.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/vision_uart.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/mpu6050.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/motion.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/mission_smoke.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/mission.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    # 电机总开关：来自上方 cache 变量（默认 1 = 电机禁转测试版；0 = 正常输出电机）
    CHAOX_MOTOR_DISABLE=${CHAOX_MOTOR_DISABLE}
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)