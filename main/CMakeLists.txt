idf_component_register(SRCS "main.cpp"
                            "EspRadio.cpp"
                            "PowerNegotiator.cpp"
                            "RotoPDController.cpp"
                            "ap33772s/Wire.cpp"
                            "ap33772s/AP33772S.cpp"
                       INCLUDE_DIRS "." "ap33772s"
                       REQUIRES esp_driver_i2c esp_driver_gpio esp_timer esp_system)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_23)
