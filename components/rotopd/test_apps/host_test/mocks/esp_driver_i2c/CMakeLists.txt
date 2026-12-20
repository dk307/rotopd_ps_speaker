set(include_dirs
    "${IDF_PATH}/components/esp_driver_i2c/include"
    "${IDF_PATH}/components/esp_driver_i2c/include/driver"
    "${IDF_PATH}/components/esp_hal_i2c/include"
    "${IDF_PATH}/components/esp_hal_gpio/include"
    "${IDF_PATH}/components/esp_hal_gpio/linux/include"
)

idf_component_mock(
    INCLUDE_DIRS ${include_dirs}
    REQUIRES freertos hal soc esp_common
    MOCK_HEADER_FILES
        "${IDF_PATH}/components/esp_driver_i2c/include/driver/i2c_master.h"
)

target_compile_definitions(${COMPONENT_LIB} PUBLIC I2C_CLK_SRC_DEFAULT=0)
