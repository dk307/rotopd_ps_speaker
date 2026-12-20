idf_component_register(SRCS "main.cpp"
                            "EspRadio.cpp"
                       INCLUDE_DIRS "."
                       REQUIRES rotopd esp_driver_i2c esp_driver_gpio esp_timer esp_system)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_23)
