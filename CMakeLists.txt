cmake_minimum_required(VERSION 3.16)

# 指定编译平台/架构与语言标准, 推荐指定Ninja为构建工具,可以加快编译速度(相比make)
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# 指定工具链
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
set(CMAKE_OBJDUMP arm-none-eabi-objdump)
set(SIZE arm-none-eabi-size)
set(CMAKE_C_STANDARD 11)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 指定工程名称和语言类型
project(basic_framework C ASM)

# 选择构建类型
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

set(BOARD chassis CACHE STRING "TMNT board: chassis or gimbal")
set_property(CACHE BOARD PROPERTY STRINGS chassis gimbal)
if(NOT BOARD MATCHES "^(chassis|gimbal)$")
    message(FATAL_ERROR "BOARD must be chassis or gimbal")
endif()

# EIDE 在源文件中选择板型。CMake 只替换构建目录副本中的板型定义。
set(ROBOT_DEF "${CMAKE_CURRENT_SOURCE_DIR}/application/robot_def.h")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${ROBOT_DEF}")
file(READ "${ROBOT_DEF}" BOARD_HEADER)
file(STRINGS "${ROBOT_DEF}" BOARD_DEFINITIONS
    REGEX "^[ \t]*#[ \t]*define[ \t]+(CHASSIS|GIMBAL|ONE)_BOARD([ \t]|$)" ENCODING UTF-8)
list(LENGTH BOARD_DEFINITIONS BOARD_COUNT)
if(NOT BOARD_COUNT EQUAL 1)
    message(FATAL_ERROR "Expected exactly one board definition in ${ROBOT_DEF}")
endif()
string(TOUPPER "${BOARD}" BOARD_NAME)
list(GET BOARD_DEFINITIONS 0 ACTIVE_BOARD)
string(REPLACE "\n${ACTIVE_BOARD}\n" "\n#define ${BOARD_NAME}_BOARD\n" BOARD_HEADER "${BOARD_HEADER}")
set(GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
file(GENERATE OUTPUT "${GENERATED_DIR}/robot_def.h" CONTENT "${BOARD_HEADER}")
include_directories(BEFORE "${GENERATED_DIR}")
# robot.c 与原始头文件同目录，双引号包含会优先搜索该目录。
set_source_files_properties(application/robot.c PROPERTIES
    COMPILE_OPTIONS "-include;${GENERATED_DIR}/robot_def.h")

# board specific settings, arch/fpu/instruction
set(MCU_FLAGS -mcpu=cortex-m4 -mthumb -mthumb-interwork -mfloat-abi=hard -mfpu=fpv4-sp-d16)
set(LINKER_SCRIPT "${CMAKE_SOURCE_DIR}/STM32F407IGHx_FLASH.ld") # 指定链接脚本
set(AHRS_LIB "${CMAKE_SOURCE_DIR}/modules/algorithm/AHRS.lib")
set(DSP_LIB "${CMAKE_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib/libarm_cortexM4lf_math.a")

# Generic compiler settings for optimization and basic link lib
add_compile_options(-pipe ${MCU_FLAGS} -Wall -fmessage-length=0 # basic options
    -ffunction-sections -fdata-sections -fno-common # optimize options
)
add_link_options(-pipe ${MCU_FLAGS} -T${LINKER_SCRIPT}  # close RWX warning
    -Wl,--gc-sections -specs=nano.specs -specs=nosys.specs # optimize options
    -Wl,-Map=${PROJECT_BINARY_DIR}/${BOARD}.map -Wl,--cref -Wl,--print-memory-usage # map options
) # if your executable is too large , try option '-s' to strip symbols

# add_compile_definitions() works for compile stage
# while add_definitions() works for both compile and link stage
add_definitions(
    -DUSE_HAL_DRIVER
    -DSTM32F407xx
    -DARM_MATH_CM4
) # need -D<macro> to define macro

# add inc
# 递归包含头文件的函数
function(include_sub_directories_recursively root_dir)
    if(IS_DIRECTORY ${root_dir}) # 当前路径是一个目录吗，是的话就加入到包含目录
        include_directories(${root_dir})
    endif()

    file(GLOB ALL_SUB RELATIVE ${root_dir} ${root_dir}/*) # 获得当前目录下的所有文件，让如ALL_SUB列表中

    foreach(sub ${ALL_SUB})
        if(IS_DIRECTORY ${root_dir}/${sub})
            include_sub_directories_recursively(${root_dir}/${sub}) # 对子目录递归调用，包含
        endif()
    endforeach()
endfunction()

include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/Drivers)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/Middlewares)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/bsp)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/modules)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/application)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/Inc)

# add source, only surfix .c
file(GLOB_RECURSE SOURCES CONFIGURE_DEPENDS
    "Drivers/*.c"
    "Src/*.c"
    "Middlewares/*.c"
    "bsp/*.c"
    "modules/*.c"
    "application/*.c"
)

# 与 .eide/eide.yml 的 Debug 源文件列表保持一致。
list(FILTER SOURCES EXCLUDE REGEX "/application/UI/|/modules/master_machine/seasky_protocol[.]c$")
# 旧版 USB 回调和板间 DMA 传参存在类型不匹配，仅在这两个文件保留为警告。
set_source_files_properties(application/test/robot_test.c application/comm/comm.c PROPERTIES
    COMPILE_OPTIONS "-Wno-error=incompatible-pointer-types")

# 汇编文件路径
# ENABLE_LANGUAGE(ASM)
set(ASM_SOURCES
    Startup/startup_stm32f407ighx.s
    Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_ASM_ARMv7M.s
)
set_source_files_properties(${ASM_SOURCES} PROPERTIES COMPILE_FLAGS "-x assembler-with-cpp")

# Build types
if("${CMAKE_BUILD_TYPE}" STREQUAL "Release")
    message(STATUS "Maximum optimization for speed")
    add_compile_options(-Ofast)
elseif("${CMAKE_BUILD_TYPE}" STREQUAL "RelWithDebInfo")
    message(STATUS "Maximum optimization for speed, debug info included")
    add_compile_options(-Ofast -g)
elseif("${CMAKE_BUILD_TYPE}" STREQUAL "MinSizeRel")
    message(STATUS "Maximum optimization for size")
    add_compile_options(-Os)
else()
    message(STATUS "Debug: ${BOARD}, EIDE optimization level 2")
    add_compile_options(-O2 -g -gdwarf-2)
    add_definitions(-DDEBUG)
endif()

# build binary and hex file
add_executable(${PROJECT_NAME}.elf ${SOURCES} ${ASM_SOURCES} ${LINKER_SCRIPT})
set_target_properties(${PROJECT_NAME}.elf PROPERTIES
    OUTPUT_NAME "${BOARD}.elf" LINK_DEPENDS "${LINKER_SCRIPT}")
target_link_libraries(${PROJECT_NAME}.elf PRIVATE "${DSP_LIB}" "${AHRS_LIB}" m)

add_custom_command(
    TARGET ${PROJECT_NAME}.elf POST_BUILD
    BYPRODUCTS ${BOARD}.hex ${BOARD}.bin ${BOARD}.map
    COMMAND ${CMAKE_OBJCOPY} -Oihex $<TARGET_FILE:${PROJECT_NAME}.elf> ${BOARD}.hex
    COMMAND ${CMAKE_OBJCOPY} -Obinary $<TARGET_FILE:${PROJECT_NAME}.elf> ${BOARD}.bin
    COMMAND ${SIZE} $<TARGET_FILE:${PROJECT_NAME}.elf>
    COMMENT "Building ${BOARD} firmware"
    VERBATIM
)
