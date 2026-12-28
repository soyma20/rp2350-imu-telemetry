cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico2 CACHE STRING "Board type")

if(NOT DEFINED PICO_SDK_PATH OR "${PICO_SDK_PATH}" STREQUAL "")
    if(DEFINED ENV{PICO_SDK_PATH} AND NOT "$ENV{PICO_SDK_PATH}" STREQUAL "")
        set(PICO_SDK_PATH "$ENV{PICO_SDK_PATH}" CACHE PATH "Path to Pico SDK" FORCE)
    else()
        message(FATAL_ERROR
            "PICO_SDK_PATH is not set. Pass -DPICO_SDK_PATH=/path/to/pico-sdk or export PICO_SDK_PATH.")
    endif()
endif()

if(NOT DEFINED FREERTOS_KERNEL_PATH OR "${FREERTOS_KERNEL_PATH}" STREQUAL "")
    if(DEFINED ENV{FREERTOS_KERNEL_PATH} AND NOT "$ENV{FREERTOS_KERNEL_PATH}" STREQUAL "")
        set(FREERTOS_KERNEL_PATH "$ENV{FREERTOS_KERNEL_PATH}" CACHE PATH "Path to FreeRTOS-Kernel" FORCE)
    else()
        message(FATAL_ERROR
            "FREERTOS_KERNEL_PATH is not set. Pass -DFREERTOS_KERNEL_PATH=/path/to/FreeRTOS-Kernel or export FREERTOS_KERNEL_PATH.")
    endif()
endif()

include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)
include(${FREERTOS_KERNEL_PATH}/portable/ThirdParty/Community-Supported-Ports/GCC/RP2350_ARM_NTZ/FreeRTOS_Kernel_import.cmake)

project(rp2350_imu_telemetry C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

pico_sdk_init()

# Target 1: Main IMU + Horizon + Telemetry Node (Pico #1 / Wokwi)
add_executable(imu_telemetry
    firmware/main.cpp
)

target_include_directories(imu_telemetry PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/firmware"
    "${CMAKE_CURRENT_LIST_DIR}/core/include"
)

target_compile_definitions(imu_telemetry PRIVATE
    PICO_PRINTF_SUPPORT_FLOAT=0
)

set_source_files_properties(
    firmware/main.cpp
    PROPERTIES
    COMPILE_OPTIONS "-fno-exceptions;-fno-rtti;-fno-threadsafe-statics;-fno-use-cxa-atexit;-Wall;-Wextra;-Werror;-Wshadow;-Wconversion"
)

target_link_libraries(imu_telemetry PRIVATE
    pico_stdlib
    hardware_i2c
    hardware_uart
    FreeRTOS-Kernel
)

pico_enable_stdio_usb(imu_telemetry 1)
pico_enable_stdio_uart(imu_telemetry 1)
pico_add_extra_outputs(imu_telemetry)

# Target 1b: Wokwi Simulator build (adds WOKWI_SIM FPU workaround; real HW uses imu_telemetry)
add_executable(imu_telemetry_wokwi
    firmware/main.cpp
)

target_include_directories(imu_telemetry_wokwi PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/firmware"
    "${CMAKE_CURRENT_LIST_DIR}/core/include"
)

target_compile_definitions(imu_telemetry_wokwi PRIVATE
    WOKWI_SIM=1
    PICO_PRINTF_SUPPORT_FLOAT=0
)

target_link_libraries(imu_telemetry_wokwi PRIVATE
    pico_stdlib
    hardware_i2c
    hardware_uart
    FreeRTOS-Kernel
)

pico_enable_stdio_usb(imu_telemetry_wokwi 1)
pico_enable_stdio_uart(imu_telemetry_wokwi 1)
pico_add_extra_outputs(imu_telemetry_wokwi)

# Target 2: Pico #2 UART1 CRC-16 Receiver Node
add_executable(rx_receiver
    firmware/rx_receiver.cpp
)

target_include_directories(rx_receiver PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/core/include"
)

target_compile_definitions(rx_receiver PRIVATE
    PICO_PRINTF_SUPPORT_FLOAT=0
)

set_source_files_properties(
    firmware/rx_receiver.cpp
    PROPERTIES
    COMPILE_OPTIONS "-fno-exceptions;-fno-rtti;-fno-threadsafe-statics;-fno-use-cxa-atexit;-Wall;-Wextra;-Werror;-Wshadow;-Wconversion"
)

target_link_libraries(rx_receiver PRIVATE
    pico_stdlib
    hardware_uart
)

pico_enable_stdio_usb(rx_receiver 1)
pico_enable_stdio_uart(rx_receiver 1)
pico_add_extra_outputs(rx_receiver)
