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
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Build type" FORCE)
endif()

# Set the project name
set(CMAKE_PROJECT_NAME c8t6_vvvf)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# STM32F103C8T6: the production die carries 128 KiB Flash / 20 KiB SRAM
# (same silicon as the 128 KiB CBT; the 64 KiB marking is conservative).
# The 18-sided DTC controller now fits comfortably within that 128 KiB.
# Respect the more aggressive Clang -Oz setting; do not accidentally override
# it with -Os. GCC does not support -Oz on all supported embedded toolchains,
# so keep -Os for GCC. Apply the same ABI/size flags to the application and HAL
# objects. GCC gained -Oz in 12.1; it is measurably smaller than -Os here.
if(CMAKE_C_COMPILER_ID MATCHES "Clang")
    set(C8T6_SIZE_OPT_FLAG -Oz)
elseif(CMAKE_C_COMPILER_VERSION VERSION_GREATER_EQUAL 12)
    set(C8T6_SIZE_OPT_FLAG -Oz)
else()
    set(C8T6_SIZE_OPT_FLAG -Os)
endif()

set(C8T6_SIZE_COMPILE_OPTIONS
    $<$<COMPILE_LANGUAGE:C>:${C8T6_SIZE_OPT_FLAG}>
    $<$<COMPILE_LANGUAGE:C>:-flto>
    $<$<COMPILE_LANGUAGE:C>:-fshort-enums>
    $<$<COMPILE_LANGUAGE:C>:-fno-math-errno>
    $<$<COMPILE_LANGUAGE:C>:-fmerge-all-constants>
    $<$<COMPILE_LANGUAGE:C>:-ffunction-sections>
    $<$<COMPILE_LANGUAGE:C>:-fdata-sections>
    $<$<COMPILE_LANGUAGE:C>:-fno-unwind-tables>
    $<$<COMPILE_LANGUAGE:C>:-fno-asynchronous-unwind-tables>
    $<$<COMPILE_LANGUAGE:C>:-fno-stack-protector>
    $<$<COMPILE_LANGUAGE:C>:-fomit-frame-pointer>
    $<$<COMPILE_LANGUAGE:C>:-fno-ident>
    $<$<COMPILE_LANGUAGE:C>:-fno-unroll-loops>
    # Measured on this target with LTO: tail merging duplicates the shared
    # UART / DTC helper tails and costs 64 bytes of FLASH. Disabling it keeps
    # the DTC scheduler and host-parameter layers inside the 64 KiB part.
    $<$<COMPILE_LANGUAGE:C>:-fno-tree-tail-merge>
)

target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE ${C8T6_SIZE_COMPILE_OPTIONS})
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -flto -flto-partition=none -Wl,--gc-sections)
if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -Wl,--relax)
endif()

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Apply the same size options to the separately compiled HAL driver objects.
target_compile_options(STM32_Drivers PRIVATE ${C8T6_SIZE_COMPILE_OPTIONS})

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/app_switchangle.c
    Core/Src/spwm.c
    Core/Src/dtc.c
    Core/Src/modifiy.c
    Core/Src/poly_model.c
    Core/Src/usart2_io.c
    Core/Src/wave_capture.c
    Core/Src/adc_measurement.c
    Core/Src/protection.c
    Core/Src/encoder.c
    Core/Src/uart_wave_stream.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    m  # Retained for original floating-point validation and waveform paths.

    # Add user defined libraries
)