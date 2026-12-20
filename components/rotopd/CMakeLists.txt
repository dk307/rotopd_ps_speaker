set(ROTOPD_REQUIRES esp_driver_i2c esp_driver_gpio esp_system freertos log)
if(NOT IDF_TARGET STREQUAL "linux")
    list(APPEND ROTOPD_REQUIRES esp_timer)
endif()

idf_component_register(SRCS "PowerNegotiator.cpp"
                            "RotoPDController.cpp"
                            "ap33772s/Wire.cpp"
                            "ap33772s/AP33772S.cpp"
                       INCLUDE_DIRS "." "ap33772s"
                       REQUIRES ${ROTOPD_REQUIRES})

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_23)
