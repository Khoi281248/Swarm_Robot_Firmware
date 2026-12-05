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
set(CMAKE_PROJECT_NAME STM32_Swarm_Robot)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME} C ASM)
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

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
    # Add user sources here
    ${CMAKE_SOURCE_DIR}/../shared/src/software_crc.c
    ${CMAKE_SOURCE_DIR}/../shared/src/hardware_protocol.c
    ${CMAKE_SOURCE_DIR}/Core/Src/control_law.c
    ${CMAKE_SOURCE_DIR}/Core/Src/circle_demo.c
    ${CMAKE_SOURCE_DIR}/Core/Src/encoder.c
    ${CMAKE_SOURCE_DIR}/Core/Src/imu.c
    ${CMAKE_SOURCE_DIR}/Core/Src/interpolation.c
    ${CMAKE_SOURCE_DIR}/Core/Src/trajectory.c
    ${CMAKE_SOURCE_DIR}/Core/Src/motor.c
    ${CMAKE_SOURCE_DIR}/Core/Src/pid.c
    ${CMAKE_SOURCE_DIR}/Core/Src/protocol_slave.c
    ${CMAKE_SOURCE_DIR}/Core/Src/tracking.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_SOURCE_DIR}/../shared
    ${CMAKE_SOURCE_DIR}/../shared/inc
)

# Stand-alone circle test of the tracking controller, no ESP32 protocol
option(CIRCLE_DEMO "Drive a circle after reset instead of running the UART protocol" OFF)
option(PID_LOG "Log the PID test hook runs in RAM (pid_log)" OFF)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    $<$<BOOL:${CIRCLE_DEMO}>:CIRCLE_DEMO>
    $<$<BOOL:${PID_LOG}>:PID_LOG>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
    m
)

set(BIN_FILE ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.bin)
add_custom_command(
	TARGET ${PROJECT_NAME} POST_BUILD
	COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}> ${BIN_FILE}
	COMMENT "Building Binary for ${PROJECT_NAME}"
)
add_custom_command(
	TARGET ${PROJECT_NAME} POST_BUILD
	COMMAND ${CMAKE_OBJDUMP} -D $<TARGET_FILE:${PROJECT_NAME}> > $<TARGET_FILE:${PROJECT_NAME}>.asm
	COMMAND ${CMAKE_OBJDUMP} -h $<TARGET_FILE:${PROJECT_NAME}> > $<TARGET_FILE:${PROJECT_NAME}>.sections
	COMMENT "Adding debug information for ${PROJECT_NAME}"
)
