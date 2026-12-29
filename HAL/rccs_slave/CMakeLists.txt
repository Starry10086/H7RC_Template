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
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME rccs_slave)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C CXX ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -Wl,-u,_printf_float
)

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")

# 工程四层源码
file(GLOB USER_BSP_SOURCES CONFIGURE_DEPENDS "${REPO_ROOT}/bsp/*.cpp")
file(GLOB_RECURSE USER_COMPONENT_SOURCES CONFIGURE_DEPENDS "${REPO_ROOT}/components/*.c")
file(GLOB_RECURSE USER_DEVICE_SOURCES CONFIGURE_DEPENDS "${REPO_ROOT}/devices/*.cpp")
file(GLOB_RECURSE USER_APP_SOURCES CONFIGURE_DEPENDS "${REPO_ROOT}/app/*.cpp")

set(USER_ALL_SOURCES
    ${USER_BSP_SOURCES}
    ${USER_COMPONENT_SOURCES}
    ${USER_DEVICE_SOURCES}
    ${USER_APP_SOURCES}
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${REPO_ROOT}/third_party/segger_rtt/RTT/SEGGER_RTT.c
    ${USER_ALL_SOURCES}
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${REPO_ROOT}
    ${REPO_ROOT}/bsp
    ${REPO_ROOT}/third_party/segger_rtt/RTT
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE 
    -Wno-unused-result
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

find_program(OPENOCD_EXE NAMES openocd)
if(OPENOCD_EXE)
    add_custom_target(flash
        COMMAND ${OPENOCD_EXE}
            -f ${REPO_ROOT}/openocd_daplink.cfg
            -c "program $<TARGET_FILE:${CMAKE_PROJECT_NAME}> verify reset exit"
        DEPENDS ${CMAKE_PROJECT_NAME}
        USES_TERMINAL
        COMMENT "Flashing $<TARGET_FILE_NAME:${CMAKE_PROJECT_NAME}> via DAPLink..."
    )
endif()

option(APP_ENABLE_MICROROS "Enable micro-ROS on USB CDC instead of UsbCli" ON)

if(APP_ENABLE_MICROROS)
    set(MICROROS_DIR "${REPO_ROOT}/third_party/micro_ros")

    target_include_directories(${CMAKE_PROJECT_NAME} SYSTEM PRIVATE "${MICROROS_DIR}/include")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE APP_ENABLE_MICROROS=1 CLOCK_MONOTONIC=0)
    target_link_libraries(${CMAKE_PROJECT_NAME} "${MICROROS_DIR}/libmicroros.a" m)
endif()