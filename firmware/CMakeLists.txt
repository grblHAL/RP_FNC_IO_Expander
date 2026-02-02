# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.2.0)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.2.0-a4)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================

option(ADD_BLUETOOTH "Add Bluetooth" OFF)

set(PICO_BOARD pico2_w CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(IO_Expander C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

add_executable(IO_Expander main.c uart.c pins.c ports.c)

if(ADD_BLUETOOTH)
    target_compile_definitions(IO_Expander PUBLIC BT_ENABLE=1)
    target_compile_definitions(IO_Expander PUBLIC NDEBUG)
    target_compile_definitions(IO_Expander PUBLIC CYW43_LWIP=0)
    target_compile_definitions(IO_Expander PUBLIC BLUETOOTH_DEVICE="grblHAL")
    target_compile_definitions(IO_Expander PUBLIC BLUETOOTH_SERVICE="grblHAL")
    target_sources(IO_Expander PRIVATE bt.c)
    target_include_directories(IO_Expander PRIVATE ${PICO_SDK_PATH}/lib/btstack/src)
    target_link_libraries(IO_Expander PRIVATE
     pico_btstack_classic 
     pico_btstack_ble
     pico_btstack_cyw43
     pico_cyw43_arch_poll
    )
endif()

pico_set_program_name(IO_Expander "IO_Expander")
pico_set_program_version(IO_Expander "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(IO_Expander 0)
pico_enable_stdio_usb(IO_Expander 0)

# Add the standard library to the build
target_link_libraries(IO_Expander PRIVATE
  pico_stdlib
  hardware_dma
  hardware_uart
  hardware_pio
  hardware_gpio
  hardware_pwm
)

# Add the standard include files to the build
target_include_directories(IO_Expander PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

pico_add_extra_outputs(IO_Expander)

unset(ADD_BLUETOOTH CACHE)

