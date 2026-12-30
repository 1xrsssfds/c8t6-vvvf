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

get_filename_component(C8T6_TOOLCHAIN_BIN "${CMAKE_C_COMPILER}" DIRECTORY)
find_program(C8T6_OBJCOPY_TOOL NAMES "${TOOLCHAIN_PREFIX}objcopy" HINTS "${C8T6_TOOLCHAIN_BIN}")
if(NOT C8T6_OBJCOPY_TOOL)
    message(FATAL_ERROR "objcopy not found near ${CMAKE_C_COMPILER}")
endif()

# 链接脚本分区补丁：STM32F103XX_FLASH.ld 为 CubeMX 生成文件，保持原样不改动；
# 配置阶段在构建目录生成补丁副本，追加 BOOTLOADER 区（0x08000000 起 8 KB）、
# .bootloader 段与 __flash_app_region_end 符号，并把工具链默认 -T 指向副本。
set(C8T6_APP_LD "${CMAKE_CURRENT_BINARY_DIR}/c8t6_app.ld")
file(READ "${CMAKE_SOURCE_DIR}/STM32F103XX_FLASH.ld" C8T6_LD_SRC)
string(REGEX REPLACE
    "FLASH \\(rx\\)[ \t]*: ORIGIN = 0x8000000, LENGTH = 128K"
    "BOOTLOADER (rx) : ORIGIN = 0x8000000, LENGTH = 8K\nFLASH (rx)      : ORIGIN = 0x8002000, LENGTH = 98K"
    C8T6_LD_SRC "${C8T6_LD_SRC}")
string(REGEX REPLACE
    "SECTIONS[ \t\r\n]*\{"
    "SECTIONS\n{\n  /* Bootloader image occupies the dedicated 8 KiB region at 0x08000000. */\n  .bootloader :\n  {\n    . = ALIGN(4);\n    KEEP(*(.bootloader))\n    . = ALIGN(4);\n  } >BOOTLOADER\n"
    C8T6_LD_SRC "${C8T6_LD_SRC}")
string(APPEND C8T6_LD_SRC "\n/* End of the App FLASH region, used by Flash_EndAddress(). */\nPROVIDE(__flash_app_region_end = ORIGIN(FLASH) + LENGTH(FLASH));\n")
if(NOT C8T6_LD_SRC MATCHES "BOOTLOADER \\(rx\\)")
    message(FATAL_ERROR "链接脚本补丁失败：未找到 FLASH 区域定义")
endif()
file(WRITE "${C8T6_APP_LD}" "${C8T6_LD_SRC}")
string(REPLACE "-T \"${CMAKE_SOURCE_DIR}/STM32F103XX_FLASH.ld\""
    "-T \"${C8T6_APP_LD}\"" CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")
if(CMAKE_EXE_LINKER_FLAGS MATCHES "STM32F103XX_FLASH\\.ld")
    message(FATAL_ERROR "链接脚本路径替换失败：CMAKE_EXE_LINKER_FLAGS 仍指向源链接脚本")
endif()

# 体积优化编译选项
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
    Core/Src/boot_meta.c
    Core/Src/flash_program.c
    Core/Src/swa_catalog.c
    Core/Src/swa_provision.c
    Core/Src/embedded_swa_tables.c
    Core/Src/app_switchangle.c
    Core/Src/device_config.c
    Core/Src/fixed_math.c
    Core/Src/spwm.c
    Core/Src/dtc.c
    Core/Src/modifiy.c
    Core/Src/modifiy_flash.c
    Core/Src/poly_model.c
    Core/Src/usart2_io.c
    Core/Src/wave_capture.c
    Core/Src/adc_measurement.c
    Core/Src/protection.c
    Core/Src/encoder.c
    Core/Src/uart_wave_stream.c
)

# 内嵌 bootloader：生成 .bootloader 外部对象并链接进 App ELF，
# 使 STM32CubeIDE / 调试器单次烧录 App 镜像即同时写入 0x08000000。
find_program(C8T6_PYTHON_EXECUTABLE NAMES python python3)
if(NOT C8T6_PYTHON_EXECUTABLE)
    message(FATAL_ERROR "未找到 python：构建需要它生成 bootloader 嵌入对象")
endif()
set(C8T6_BOOTLOADER_EMBED_OBJ "${CMAKE_CURRENT_BINARY_DIR}/c8t6_bootloader_embed.o")
set(C8T6_BOOTLOADER_DEPENDS
    Bootloader/build_bootloader.py
    Bootloader/bootloader.c
    Bootloader/bootloader.h
    Bootloader/boot_hw.h
    Bootloader/bootloader.ld
    Bootloader/startup_stm32f103xb.s
    Bootloader/system_stm32f1xx.c
    Core/Src/boot_meta.c
    Core/Src/flash_program.c
    Core/Src/swa_catalog.c
    Core/Inc/boot_meta.h
    Core/Inc/swa_catalog.h
)
list(TRANSFORM C8T6_BOOTLOADER_DEPENDS PREPEND "${CMAKE_CURRENT_SOURCE_DIR}/")
add_custom_command(
    OUTPUT "${C8T6_BOOTLOADER_EMBED_OBJ}"
    COMMAND "${C8T6_PYTHON_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Bootloader/build_bootloader.py"
            --embed-out "${C8T6_BOOTLOADER_EMBED_OBJ}"
    DEPENDS ${C8T6_BOOTLOADER_DEPENDS}
    COMMENT "构建 bootloader 并生成 .bootloader 嵌入对象"
    VERBATIM
)
set_source_files_properties("${C8T6_BOOTLOADER_EMBED_OBJ}" PROPERTIES
    EXTERNAL_OBJECT TRUE GENERATED TRUE)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE "${C8T6_BOOTLOADER_EMBED_OBJ}")
# fixed_math.c 提供 EABI 除法辅助符号（naked 函数与裸汇编入口不参与 LTO）
set_source_files_properties(Core/Src/fixed_math.c PROPERTIES COMPILE_OPTIONS "-fno-lto")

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
    m  # 浮点运算库

    # Add user defined libraries
)

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND "${C8T6_OBJCOPY_TOOL}" -O binary
        "$<TARGET_FILE:${CMAKE_PROJECT_NAME}>"
        "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin"
    COMMAND "${C8T6_OBJCOPY_TOOL}" -O ihex
        "$<TARGET_FILE:${CMAKE_PROJECT_NAME}>"
        "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex"
    COMMENT "Generating BIN and Intel HEX images"
    VERBATIM
)

