cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# The complete board registry links camera and display drivers into the audio
# image. Generate just the two codecs and their peripherals in the build tree.
set(audio_root "${CMAKE_BINARY_DIR}/audio_board")
set(audio_component "${audio_root}/components/gen_bmgr_codes")
set(selected_component "${CMAKE_CURRENT_LIST_DIR}/components/gen_bmgr_codes")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
             "${CMAKE_CURRENT_LIST_DIR}/audio_devices.py" "${selected_component}/gen_board_metadata.yaml")
execute_process(COMMAND "${PYTHON}" "${CMAKE_CURRENT_LIST_DIR}/audio_devices.py" "${audio_root}"
                RESULT_VARIABLE audio_result)
if(NOT audio_result EQUAL 0)
    message(FATAL_ERROR "Run idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3 before building")
endif()
idf_build_set_property(EXTRA_COMPONENT_EXCLUDE_DIRS "${selected_component}" APPEND)
list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../common/lcd43" "${audio_component}")
# idf.py supplies defaults via the environment unless -D was used. Preserve
# the application settings and any later echo or silicon revision overlay.
if(NOT SDKCONFIG_DEFAULTS)
    set(SDKCONFIG_DEFAULTS "$ENV{SDKCONFIG_DEFAULTS}")
endif()
list(REMOVE_ITEM SDKCONFIG_DEFAULTS "${selected_component}/board_manager.defaults"
     "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults" "sdkconfig.defaults")
list(INSERT SDKCONFIG_DEFAULTS 0 "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults"
     "${audio_component}/board_manager.defaults")
set(COMPONENTS main lcd43 gen_bmgr_codes)
project(i2s-es8311-example)
