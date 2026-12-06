## @file   arm-none-eabi-cortex-m4f.cmake
#
#  @brief  CMake toolchain file for Cortex-M4F targets such as the STM32G474
#
#  @date   2026-12-06
#  @author Aryan Kashem

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)

# No startup code or linker script here, so CMake test compiles must stop at a static library
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(CMAKE_C_FLAGS_INIT "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -ffunction-sections -fdata-sections")
