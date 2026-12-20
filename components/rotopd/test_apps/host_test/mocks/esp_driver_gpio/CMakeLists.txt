set(include_dirs
    "${IDF_PATH}/components/esp_driver_gpio/include"
    "${IDF_PATH}/components/esp_driver_gpio/include/driver"
    "${IDF_PATH}/components/esp_hal_gpio/include"
    "${IDF_PATH}/components/esp_hal_gpio/linux/include"
)

idf_component_mock(
    INCLUDE_DIRS ${include_dirs}
    REQUIRES freertos hal soc esp_common
    MOCK_HEADER_FILES
        "${IDF_PATH}/components/esp_driver_gpio/include/driver/gpio.h"
)
