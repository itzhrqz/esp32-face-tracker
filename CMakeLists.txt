cmake_minimum_required(VERSION 3.16)

# ESP-DL (v2.x, the one that has HumanFaceDetectMSR01/MNP01) and esp32-camera
# are expected as git submodules; "src" is registered as the app component.
set(EXTRA_COMPONENT_DIRS
    ${CMAKE_CURRENT_LIST_DIR}/src
    ${CMAKE_CURRENT_LIST_DIR}/submodules/esp-dl
    ${CMAKE_CURRENT_LIST_DIR}/submodules/esp32-camera
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp32-face-tracker)
