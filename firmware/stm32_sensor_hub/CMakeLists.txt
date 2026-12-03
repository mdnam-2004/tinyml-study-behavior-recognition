# GCC build of the sensor hub (CI and command-line builds).
# The Keil MDK project in MDK-ARM/ remains the reference IDE project.
cmake_minimum_required(VERSION 3.22)

set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/gcc/arm-none-eabi.cmake)
project(stm32_sensor_hub C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(HAL ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F1xx_HAL_Driver)
set(CMSIS ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS)

set(HAL_MODULES hal hal_cortex hal_dma hal_exti hal_flash hal_flash_ex hal_gpio
    hal_gpio_ex hal_i2c hal_pwr hal_rcc hal_rcc_ex hal_tim hal_tim_ex hal_uart)
set(HAL_SOURCES "")
foreach(m ${HAL_MODULES})
    list(APPEND HAL_SOURCES ${HAL}/Src/stm32f1xx_${m}.c)
endforeach()

file(GLOB APP_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/*.c
    ${CMAKE_CURRENT_SOURCE_DIR}/app/*.c
    ${CMAKE_CURRENT_SOURCE_DIR}/sensors/*.c)

add_executable(${PROJECT_NAME}.elf
    ${APP_SOURCES}
    ${HAL_SOURCES}
    gcc/syscalls.c
    ${CMSIS}/Device/ST/STM32F1xx/Source/Templates/gcc/startup_stm32f103xb.s)

target_compile_definitions(${PROJECT_NAME}.elf PRIVATE USE_HAL_DRIVER STM32F103xB)

target_include_directories(${PROJECT_NAME}.elf PRIVATE
    Core/Inc
    app
    sensors
    ${HAL}/Inc
    ${CMSIS}/Device/ST/STM32F1xx/Include
    ${CMSIS}/Include)

target_compile_options(${PROJECT_NAME}.elf PRIVATE
    $<$<COMPILE_LANGUAGE:C>:-Wall -Wextra -Os -g3>)

# Vendor code (ST HAL): keep -Wall, silence -Wextra noise
set_source_files_properties(${HAL_SOURCES} PROPERTIES COMPILE_OPTIONS "-Wno-unused-parameter")

target_link_options(${PROJECT_NAME}.elf PRIVATE
    -T${CMAKE_CURRENT_SOURCE_DIR}/gcc/STM32F103C8Tx_FLASH.ld
    -u _printf_float
    -Wl,-Map=${PROJECT_NAME}.map
    -Wl,--print-memory-usage
    -Wl,--no-warn-rwx-segments)

target_link_libraries(${PROJECT_NAME}.elf PRIVATE m)

add_custom_command(TARGET ${PROJECT_NAME}.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${PROJECT_NAME}.elf>)
