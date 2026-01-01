# FOC Gimbal Controller - ESP-IDF Project
# Converted from Arduino SimpleFOC implementation
cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/components)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(foc_gimbal)
