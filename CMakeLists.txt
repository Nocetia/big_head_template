cmake_minimum_required(VERSION 3.22)

set(BOARD "h723_mc02" CACHE STRING "Target board")
if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE
        "${CMAKE_CURRENT_SOURCE_DIR}/boards/cubemx/${BOARD}/cmake/gcc-arm-none-eabi.cmake"
        CACHE FILEPATH "Board toolchain"
    )
endif()

project(embedded_framework LANGUAGES C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(ENABLE_TASK_DEBUG "Enable the 1 kHz TaskDebug thread" OFF)
option(ENABLE_ACQUISITION "Enable PNX high-speed acquisition" OFF)
option(ENABLE_ACQUISITION_TEST "Enable the PNX acquisition test producer" OFF)
option(ENABLE_AUTO_ID "Enable the Auto-ID experiment infrastructure" OFF)
set(ACQUISITION_CHANNEL_COUNT 2 CACHE STRING "PNX acquisition float channel count")

if(ENABLE_ACQUISITION_TEST AND NOT ENABLE_ACQUISITION)
    message(FATAL_ERROR "ENABLE_ACQUISITION_TEST requires ENABLE_ACQUISITION")
endif()
if(ENABLE_ACQUISITION_TEST AND NOT ENABLE_TASK_DEBUG)
    message(FATAL_ERROR "ENABLE_ACQUISITION_TEST requires ENABLE_TASK_DEBUG")
endif()
if(ENABLE_AUTO_ID AND NOT ENABLE_ACQUISITION)
    message(FATAL_ERROR "ENABLE_AUTO_ID requires ENABLE_ACQUISITION")
endif()
if(ENABLE_AUTO_ID AND ENABLE_ACQUISITION_TEST)
    message(FATAL_ERROR "ENABLE_AUTO_ID cannot share the acquisition producer with its test mode")
endif()
if(ENABLE_ACQUISITION AND NOT ACQUISITION_CHANNEL_COUNT MATCHES "^[1-9][0-9]*$")
    message(FATAL_ERROR "ACQUISITION_CHANNEL_COUNT must be a positive integer")
endif()

add_executable(${PROJECT_NAME})
target_compile_definitions(${PROJECT_NAME} PRIVATE
    ENABLE_TASK_DEBUG=$<BOOL:${ENABLE_TASK_DEBUG}>
    ENABLE_ACQUISITION=$<BOOL:${ENABLE_ACQUISITION}>
    ENABLE_ACQUISITION_TEST=$<BOOL:${ENABLE_ACQUISITION_TEST}>
    ENABLE_AUTO_ID=$<BOOL:${ENABLE_AUTO_ID}>
    ACQUISITION_CHANNEL_COUNT=${ACQUISITION_CHANNEL_COUNT}
)
add_subdirectory(boards)
add_subdirectory(libs)
add_subdirectory(bsp)
add_subdirectory(tools/acquisition)
add_subdirectory(tools/auto_id)
include(configs/scripts/generate_config.cmake)
add_subdirectory(devices)
add_subdirectory(modules)
target_link_libraries(${PROJECT_NAME} modules)

add_subdirectory(applications/test)
add_subdirectory(applications/big_head)
