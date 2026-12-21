idf_component_register(
    SRCS "test_rotopd_main.cpp"
         "ap33772s_mock.cpp"
    INCLUDE_DIRS "."
    REQUIRES rotopd unity cmock esp_driver_i2c esp_driver_gpio esp_rom freertos log
)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_23)
