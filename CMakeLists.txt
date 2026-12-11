# PicoUacHost as a pico-sdk library (the Arduino IDE ignores this file).
# In your project, after pico_sdk_init():
#   add_subdirectory(path/to/PicoUacHost pico_uac_host)
#   target_link_libraries(your_target pico_uac_host)
add_library(pico_uac_host INTERFACE)
target_sources(pico_uac_host INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/src/uac_host.cpp
    ${CMAKE_CURRENT_LIST_DIR}/src/uac_desc.c
)
target_include_directories(pico_uac_host INTERFACE ${CMAKE_CURRENT_LIST_DIR}/src)
target_link_libraries(pico_uac_host INTERFACE pico_stdlib hardware_irq hardware_resets)
