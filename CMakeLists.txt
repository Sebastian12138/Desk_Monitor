# Desk Environment Monitor - CSE 4607 project
cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2_w CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(desk_monitor C CXX ASM)

pico_sdk_init()

# Helper: one program = one .c file -> one .uf2 in build/
function(add_pico_program name source)
    add_executable(${name} ${source})
    target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_LIST_DIR})
    target_link_libraries(${name} pico_stdlib hardware_adc hardware_pwm m)
    # Extra compiler warnings for our own source file (not the SDK's files).
    set_source_files_properties(${source} PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra")
    pico_enable_stdio_usb(${name} 1)
    pico_enable_stdio_uart(${name} 0)
    pico_add_extra_outputs(${name})
endfunction()

# Main program (the VS Code "Run" button flashes this one, because it has the project's name)
add_pico_program(desk_monitor desk_monitor.c)
target_link_libraries(desk_monitor pico_multicore pico_flash hardware_flash)  # second core, queues, saved settings

# Hardware test programs: one part each, used while wiring and debugging
add_pico_program(light       tests/light.c)
add_pico_program(button_leds tests/button_leds.c)
add_pico_program(temp        tests/temp.c)
add_pico_program(buzzer      tests/buzzer.c)
