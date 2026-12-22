cmake_minimum_required(VERSION 3.16)
project(ctrl_rtos LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(TARGET_PORT "SIM" CACHE STRING "Build port: SIM or MCU")
set_property(CACHE TARGET_PORT PROPERTY STRINGS SIM MCU)

add_library(ctrl_core STATIC
    src/core/proto.c
    src/core/ctrl_core.c
)
target_include_directories(ctrl_core PUBLIC include)
if(MSVC)
    target_compile_definitions(ctrl_core PRIVATE _CRT_SECURE_NO_WARNINGS)
    target_compile_options(ctrl_core PRIVATE /W4)
else()
    target_compile_options(ctrl_core PRIVATE -Wall -Wextra -Werror)
endif()

if(TARGET_PORT STREQUAL "SIM")
    if(WIN32)
        add_executable(ctrl_rtos_sim
            src/main.c
            ports/osal_win32.c
            ports/bsp_sim_udp_win32.c
        )
        target_link_libraries(ctrl_rtos_sim PRIVATE ctrl_core ws2_32)
    else()
        add_executable(ctrl_rtos_sim
            src/main.c
            ports/osal_posix.c
            ports/bsp_sim_udp.c
        )
        target_link_libraries(ctrl_rtos_sim PRIVATE ctrl_core pthread m)
    endif()
    if(MSVC)
        target_compile_definitions(ctrl_rtos_sim PRIVATE _CRT_SECURE_NO_WARNINGS)
        target_compile_options(ctrl_rtos_sim PRIVATE /W4)
    else()
        target_compile_options(ctrl_rtos_sim PRIVATE -Wall -Wextra -Werror)
    endif()
elseif(TARGET_PORT STREQUAL "MCU")
    set(MCU_OSAL "BAREMETAL" CACHE STRING "MCU OSAL: BAREMETAL or FREERTOS")
    set_property(CACHE MCU_OSAL PROPERTY STRINGS BAREMETAL FREERTOS)
    set(MCU_BSP_SOURCES "" CACHE STRING
        "Semicolon-separated real BSP sources; empty uses the compile-safe template")
    set(MCU_OSAL_SOURCES "" CACHE STRING
        "Semicolon-separated real OSAL sources; empty uses the selected template")
    set(MCU_EXTRA_INCLUDE_DIRS "" CACHE STRING
        "Semicolon-separated SDK include directories")
    set(MCU_EXTRA_COMPILE_OPTIONS "" CACHE STRING
        "Additional compiler options for the MCU target")
    set(MCU_EXTRA_LINK_OPTIONS "" CACHE STRING
        "Additional linker options for the MCU ELF target")
    set(MCU_STARTUP_SOURCES "" CACHE STRING
        "Semicolon-separated startup/vector-table sources")
    set(MCU_LINKER_SCRIPT "" CACHE FILEPATH
        "Optional linker script for MCU_BUILD_ELF")
    option(MCU_BUILD_ELF "Link a board ELF; requires startup and linker SDK inputs" OFF)

    if(MCU_BSP_SOURCES)
        set(_mcu_bsp_sources ${MCU_BSP_SOURCES})
    else()
        set(_mcu_bsp_sources ports/bsp_mcu_stub.c)
    endif()

    if(MCU_OSAL_SOURCES)
        set(_mcu_osal_sources ${MCU_OSAL_SOURCES})
    elseif(MCU_OSAL STREQUAL "FREERTOS")
        set(_mcu_osal_sources ports/osal_freertos_stub.c)
    elseif(MCU_OSAL STREQUAL "BAREMETAL")
        set(_mcu_osal_sources ports/osal_baremetal_template.c)
    else()
        message(FATAL_ERROR "MCU_OSAL must be BAREMETAL or FREERTOS")
    endif()

    add_library(ctrl_mcu_port STATIC
        src/core/proto.c
        src/core/ctrl_core.c
        ${_mcu_bsp_sources}
        ${_mcu_osal_sources}
    )
    target_include_directories(ctrl_mcu_port PUBLIC include ${MCU_EXTRA_INCLUDE_DIRS})
    target_compile_definitions(ctrl_mcu_port PRIVATE TARGET_MCU_REAL)
    target_compile_options(ctrl_mcu_port PRIVATE -Wall -Wextra -Werror)
    target_compile_options(ctrl_mcu_port PRIVATE ${MCU_EXTRA_COMPILE_OPTIONS})
    if(MCU_OSAL STREQUAL "FREERTOS")
        target_compile_definitions(ctrl_mcu_port PRIVATE USE_FREERTOS)
    endif()

    add_library(ctrl_mcu_app OBJECT ports/main_mcu.c)
    target_link_libraries(ctrl_mcu_app PRIVATE ctrl_mcu_port)
    target_include_directories(ctrl_mcu_app PRIVATE include ${MCU_EXTRA_INCLUDE_DIRS})
    target_compile_options(ctrl_mcu_app PRIVATE -Wall -Wextra -Werror)
    target_compile_options(ctrl_mcu_app PRIVATE ${MCU_EXTRA_COMPILE_OPTIONS})

    if(MCU_BUILD_ELF)
        if(NOT MCU_STARTUP_SOURCES OR NOT MCU_LINKER_SCRIPT)
            message(FATAL_ERROR
                "MCU_BUILD_ELF requires MCU_STARTUP_SOURCES and MCU_LINKER_SCRIPT")
        endif()
        add_executable(ctrl_rtos_mcu
            $<TARGET_OBJECTS:ctrl_mcu_app>
            ${MCU_STARTUP_SOURCES}
        )
        target_link_libraries(ctrl_rtos_mcu PRIVATE ctrl_mcu_port)
        target_link_options(ctrl_rtos_mcu PRIVATE
            "-T${MCU_LINKER_SCRIPT}"
            ${MCU_EXTRA_LINK_OPTIONS}
        )
    endif()
else()
    message(FATAL_ERROR "TARGET_PORT must be SIM or MCU")
endif()
