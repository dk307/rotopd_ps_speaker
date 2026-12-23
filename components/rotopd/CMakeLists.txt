set(ROTOPD_SRCS "PowerNegotiator.cpp"
                "RotoPDController.cpp"
                "UartProtocol.cpp"
                "ap33772s/Wire.cpp"
                "ap33772s/AP33772S.cpp")
set(ROTOPD_REQUIRES esp_driver_i2c esp_driver_gpio esp_rom esp_system freertos log)
if(NOT IDF_TARGET STREQUAL "linux")
    list(APPEND ROTOPD_SRCS "UartControlService.cpp" "StatusLed.cpp")
    list(APPEND ROTOPD_REQUIRES esp_driver_uart esp_timer led_indicator)
endif()

idf_component_register(SRCS ${ROTOPD_SRCS}
                       INCLUDE_DIRS "." "ap33772s"
                       REQUIRES ${ROTOPD_REQUIRES})

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_23)
