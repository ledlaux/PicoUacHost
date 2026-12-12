cmake_minimum_required(VERSION 3.13)

# Pico 2 by default; pass -DPICO_BOARD=pico for an RP2040 Pico.
if (NOT DEFINED PICO_BOARD)
    set(PICO_BOARD pico2)
endif()

include(pico_sdk_import.cmake)          # finds the SDK via PICO_SDK_PATH
include(pico_extras_import.cmake)       # finds pico-extras (pico_audio_i2s)
project(usb_audio_passthrough C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

# the library: three levels up from this example
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../.. pico_uac_host)

add_executable(usb_audio_passthrough main.cpp)
target_link_libraries(usb_audio_passthrough
    pico_stdlib pico_multicore pico_audio_i2s pico_uac_host)

# The USB port is the audio host: printf goes to UART0 (GP0 TX / GP1 RX, 115200).
pico_enable_stdio_usb(usb_audio_passthrough 0)
pico_enable_stdio_uart(usb_audio_passthrough 1)
# The SDK's default 2 KB stacks are tight with the USB interrupt plus printf of floats on core 0;
# each core has a 4 KB scratch bank for its stack, so use all of it.
target_compile_definitions(usb_audio_passthrough PRIVATE PICO_STACK_SIZE=0x1000 PICO_CORE1_STACK_SIZE=0x1000)
option(UAC_LOCK_STUBS "provide no-op malloc locks (only if the link fails without them)" OFF)
if (UAC_LOCK_STUBS)
    target_compile_definitions(usb_audio_passthrough PRIVATE UAC_LOCK_STUBS=1)
endif()
pico_add_extra_outputs(usb_audio_passthrough)
