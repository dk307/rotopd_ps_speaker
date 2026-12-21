cmake_minimum_required(VERSION 3.22)

# Override esp_driver_i2c and esp_driver_gpio with CMock-generated mocks on Linux
set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/mocks"
    "${CMAKE_CURRENT_LIST_DIR}/../.."
)

set(COMPONENTS main rotopd esp_driver_i2c esp_driver_gpio esp_rom unity cmock freertos log esp_system)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(rotopd_host_test)

option(ROTOPD_COVERAGE "Enable gcov code coverage instrumentation for rotopd" OFF)
if(ROTOPD_COVERAGE)
    idf_component_get_property(rotopd_lib rotopd COMPONENT_LIB)
    target_compile_options(${rotopd_lib} PRIVATE --coverage -O0)
    target_link_options(${CMAKE_PROJECT_NAME}.elf PRIVATE --coverage)
endif()
