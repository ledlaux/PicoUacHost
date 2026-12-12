# Finds pico-extras (for pico_audio_i2s). Include after pico_sdk_import.cmake, before project().
# Looks in: PICO_EXTRAS_PATH (CMake or environment), <sdk>/pico-extras, <sdk>/../pico-extras,
# <sdk>/lib/pico-extras.

if (DEFINED ENV{PICO_EXTRAS_PATH} AND (NOT PICO_EXTRAS_PATH))
    set(PICO_EXTRAS_PATH $ENV{PICO_EXTRAS_PATH})
endif ()

if (NOT PICO_EXTRAS_PATH)
    foreach (cand "${PICO_SDK_PATH}/pico-extras" "${PICO_SDK_PATH}/../pico-extras" "${PICO_SDK_PATH}/lib/pico-extras")
        if (EXISTS "${cand}/post_init.cmake")
            set(PICO_EXTRAS_PATH "${cand}")
            break()
        endif ()
    endforeach ()
endif ()

if (NOT PICO_EXTRAS_PATH OR NOT EXISTS "${PICO_EXTRAS_PATH}/post_init.cmake")
    message(FATAL_ERROR "pico-extras not found. Get it with\n"
            "  git clone https://github.com/raspberrypi/pico-extras\n"
            "next to (or inside) your pico-sdk folder, or pass -DPICO_EXTRAS_PATH=/path/to/pico-extras")
endif ()

get_filename_component(PICO_EXTRAS_PATH "${PICO_EXTRAS_PATH}" REALPATH)
set(PICO_EXTRAS_PATH "${PICO_EXTRAS_PATH}" CACHE PATH "Path to pico-extras" FORCE)
message("Using pico-extras from ${PICO_EXTRAS_PATH}")
add_subdirectory(${PICO_EXTRAS_PATH} pico_extras)
