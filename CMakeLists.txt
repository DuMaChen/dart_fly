cmake_minimum_required(VERSION 3.22)
project(fly1 VERSION 1.0 LANGUAGES C ASM)
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
option(FLY_HOST_TESTS "Build portable modules with a native compiler" OFF)
if(FLY_HOST_TESTS)
  enable_testing()
  foreach(test IN ITEMS attitude bmi088 servo openmv)
    add_executable(test_${test} tests/test_${test}.c App/Src/${test}.c)
    target_include_directories(test_${test} PRIVATE App/Inc)
    target_compile_options(test_${test} PRIVATE -Wall -Wextra -Werror -Wshadow)
    target_link_libraries(test_${test} PRIVATE m)
    add_test(NAME ${test} COMMAND test_${test})
  endforeach()
  add_executable(test_app tests/test_app.c App/Src/app.c App/Src/attitude.c
    App/Src/openmv.c App/Src/servo.c)
  target_include_directories(test_app PRIVATE tests/mocks App/Inc)
  target_compile_options(test_app PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow)
  target_link_libraries(test_app PRIVATE m)
  add_test(NAME app COMMAND test_app)
  add_executable(test_console_tx tests/test_console_tx.c Core/Src/console_tx.c)
  target_include_directories(test_console_tx PRIVATE Core/Inc)
  target_compile_options(test_console_tx PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow -UNDEBUG)
  add_test(NAME console_tx COMMAND test_console_tx)
  return()
endif()
set(HAL_DIR ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver)
set(CMSIS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS)
add_library(st_hal STATIC
  ${HAL_DIR}/Src/stm32f4xx_hal.c
  ${HAL_DIR}/Src/stm32f4xx_hal_cortex.c
  ${HAL_DIR}/Src/stm32f4xx_hal_dma.c
  ${HAL_DIR}/Src/stm32f4xx_hal_dma_ex.c
  ${HAL_DIR}/Src/stm32f4xx_hal_flash.c
  ${HAL_DIR}/Src/stm32f4xx_hal_flash_ex.c
  ${HAL_DIR}/Src/stm32f4xx_hal_gpio.c
  ${HAL_DIR}/Src/stm32f4xx_hal_iwdg.c
  ${HAL_DIR}/Src/stm32f4xx_hal_pwr.c
  ${HAL_DIR}/Src/stm32f4xx_hal_pwr_ex.c
  ${HAL_DIR}/Src/stm32f4xx_hal_rcc.c
  ${HAL_DIR}/Src/stm32f4xx_hal_rcc_ex.c
  ${HAL_DIR}/Src/stm32f4xx_hal_spi.c
  ${HAL_DIR}/Src/stm32f4xx_hal_tim.c
  ${HAL_DIR}/Src/stm32f4xx_hal_tim_ex.c
  ${HAL_DIR}/Src/stm32f4xx_hal_uart.c)
target_include_directories(st_hal PUBLIC Core/Inc ${HAL_DIR}/Inc ${HAL_DIR}/Inc/Legacy
  ${CMSIS_DIR}/Include ${CMSIS_DIR}/Device/ST/STM32F4xx/Include)
target_compile_definitions(st_hal PUBLIC STM32F411xE USE_HAL_DRIVER HSE_VALUE=25000000U)
set(MCU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)
target_compile_options(st_hal PUBLIC ${MCU_FLAGS} -ffunction-sections -fdata-sections)
target_compile_options(st_hal PRIVATE -Wall -Werror)
add_executable(fly1 Core/startup_stm32f411xe.s Core/Src/system_stm32f4xx.c
  Core/Src/main.c Core/Src/board.c Core/Src/console_tx.c Core/Src/syscalls.c
  App/Src/app.c App/Src/openmv.c
  App/Src/bmi088.c App/Src/attitude.c App/Src/servo.c)
set_target_properties(fly1 PROPERTIES SUFFIX .elf)
target_link_libraries(fly1 PRIVATE st_hal m)
target_include_directories(fly1 PRIVATE App/Inc)
target_compile_options(fly1 PRIVATE -Wall -Wextra -Werror -Wshadow -fstack-usage
  $<$<CONFIG:Debug>:-Og;-g3> $<$<CONFIG:Release>:-Os>)
target_link_options(fly1 PRIVATE ${MCU_FLAGS}
  -T${CMAKE_CURRENT_SOURCE_DIR}/STM32F411RE_FLASH.ld
  --specs=nano.specs --specs=nosys.specs
  -Wl,--gc-sections,-Map=${CMAKE_CURRENT_BINARY_DIR}/fly1.map,--print-memory-usage)
add_custom_command(TARGET fly1 POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:fly1> ${CMAKE_CURRENT_BINARY_DIR}/fly1.hex
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:fly1> ${CMAKE_CURRENT_BINARY_DIR}/fly1.bin
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:fly1>)

# Special assembly firmware: locks all 4 servo channels at 1500 us (0 deg neutral).
add_executable(fly1_servo_center Core/startup_stm32f411xe.s Core/Src/system_stm32f4xx.c
  Core/Src/main_servo_center.c Core/Src/board.c Core/Src/console_tx.c Core/Src/syscalls.c)
set_target_properties(fly1_servo_center PROPERTIES SUFFIX .elf)
target_link_libraries(fly1_servo_center PRIVATE st_hal m)
target_include_directories(fly1_servo_center PRIVATE App/Inc)
target_compile_options(fly1_servo_center PRIVATE -Wall -Wextra -Werror -Wshadow -fstack-usage
  $<$<CONFIG:Debug>:-Og;-g3> $<$<CONFIG:Release>:-Os>)
target_link_options(fly1_servo_center PRIVATE ${MCU_FLAGS}
  -T${CMAKE_CURRENT_SOURCE_DIR}/STM32F411RE_FLASH.ld
  --specs=nano.specs --specs=nosys.specs
  -Wl,--gc-sections,-Map=${CMAKE_CURRENT_BINARY_DIR}/fly1_servo_center.map,--print-memory-usage)
add_custom_command(TARGET fly1_servo_center POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:fly1_servo_center> ${CMAKE_CURRENT_BINARY_DIR}/fly1_servo_center.hex
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:fly1_servo_center> ${CMAKE_CURRENT_BINARY_DIR}/fly1_servo_center.bin
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:fly1_servo_center>)

# Flash target: builds fly1, then programs it with pyOCD.
# Works with CMSIS-DAP (v1/v2), ST-Link and J-Link probes.
find_program(PYTHON_EXECUTABLE NAMES python python3)
if(PYTHON_EXECUTABLE)
  add_custom_target(flash
    COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/flash.py $<TARGET_FILE:fly1>
    DEPENDS fly1
    USES_TERMINAL
    COMMENT "Flashing fly1 with pyOCD")
  add_custom_target(flash_servo_center
    COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/flash.py $<TARGET_FILE:fly1_servo_center>
    DEPENDS fly1_servo_center
    USES_TERMINAL
    COMMENT "Flashing fly1_servo_center with pyOCD")
endif()
