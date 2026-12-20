idf_component_register(
    SRCS "test_app_main.cpp"
    INCLUDE_DIRS "."
    REQUIRES rotopd unity esp_driver_i2c esp_driver_gpio esp_timer esp_system freertos log
)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_23)
