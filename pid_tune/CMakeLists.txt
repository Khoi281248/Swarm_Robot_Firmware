cmake_minimum_required(VERSION 3.22)
project(pid_tune C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

set(DUTY_PERCENT 100 CACHE STRING "Motor duty during the test, 0..100")
set(BASE_DUTY 0 CACHE STRING "Duty before the step, 0 = step from rest")
set(CLOSED_LOOP 0 CACHE STRING "0 = open loop, 1 = PID fixed gains, 2 = PID scheduled, 3 = report gains at 1 ms")

# HAL drivers, timer setup and startup code are shared with ../stm32
set(FW ${CMAKE_CURRENT_SOURCE_DIR}/../stm32)
set(HAL ${FW}/Drivers/STM32F1xx_HAL_Driver)

add_executable(${PROJECT_NAME}
    main.c
    ${FW}/Core/Src/tim.c
    ${FW}/Core/Src/stm32f1xx_hal_msp.c
    ${FW}/Core/Src/system_stm32f1xx.c
    ${FW}/Core/Src/syscalls.c
    ${FW}/Core/Src/sysmem.c
    ${FW}/startup_stm32f103xb.s
    ${HAL}/Src/stm32f1xx_hal.c
    ${HAL}/Src/stm32f1xx_hal_cortex.c
    ${HAL}/Src/stm32f1xx_hal_dma.c
    ${HAL}/Src/stm32f1xx_hal_gpio.c
    ${HAL}/Src/stm32f1xx_hal_gpio_ex.c
    ${HAL}/Src/stm32f1xx_hal_rcc.c
    ${HAL}/Src/stm32f1xx_hal_rcc_ex.c
    ${HAL}/Src/stm32f1xx_hal_tim.c
    ${HAL}/Src/stm32f1xx_hal_tim_ex.c
)

target_include_directories(${PROJECT_NAME} PRIVATE
    ${FW}/Core/Inc
    ${HAL}/Inc
    ${HAL}/Inc/Legacy
    ${FW}/Drivers/CMSIS/Device/ST/STM32F1xx/Include
    ${FW}/Drivers/CMSIS/Include
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
    USE_HAL_DRIVER
    STM32F103xB
    DUTY_PERCENT=${DUTY_PERCENT}
    BASE_DUTY=${BASE_DUTY}
    CLOSED_LOOP=${CLOSED_LOOP}
)

target_link_libraries(${PROJECT_NAME} m)
