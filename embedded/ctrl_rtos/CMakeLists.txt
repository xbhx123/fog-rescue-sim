cmake_minimum_required(VERSION 3.16)
project(ctrl_rtos LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(TARGET_PORT "SIM" CACHE STRING "Build port: SIM (POSIX+UDP) or MCU (FreeRTOS/Real BSP template)")

add_library(ctrl_core STATIC
    src/core/proto.c
    src/core/ctrl_core.c
)
target_include_directories(ctrl_core PUBLIC include)
target_compile_options(ctrl_core PRIVATE -Wall -Wextra -Werror)
target_link_libraries(ctrl_core PUBLIC m)

if(TARGET_PORT STREQUAL "SIM")
    add_executable(ctrl_rtos_sim
        src/main.c
        ports/osal_posix.c
        ports/bsp_sim_udp.c
    )
    target_link_libraries(ctrl_rtos_sim PRIVATE ctrl_core pthread)
    target_compile_options(ctrl_rtos_sim PRIVATE -Wall -Wextra -Werror)
else()
    message(STATUS "TARGET_PORT=${TARGET_PORT}: link ports/osal_freertos_stub.c & ports/bsp_mcu_stub.c in your MCU toolchain.")
endif()
