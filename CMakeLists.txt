# SafeNet root: the ESP32 on the Pi's USB, fixed root of the anchors' mesh.
# The mesh core (sn_esp_core) and the protocol come from common/ (safenet-common).
cmake_minimum_required(VERSION 3.22)

set(EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_LIST_DIR}/common/esp)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(safenet_root)
