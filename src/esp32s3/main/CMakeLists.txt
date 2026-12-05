set(wireless "../../esp32c3/main")
idf_component_register(
    SRCS "main.cpp" "${wireless}/bluetooth.cpp"
         "${wireless}/local_name.cpp" "${wireless}/network.cpp" "${wireless}/network_identity.cpp"
         "${wireless}/scpi_websocket.cpp" "${wireless}/scpi_trusted_hosts.cpp"
    INCLUDE_DIRS "." "${wireless}" "../../../include" "../../../coprocessor"
    REQUIRES bt bootloader_support esp_driver_gpio esp_driver_spi esp_event esp_http_server
             esp_hw_support esp_netif esp_psram esp_timer esp_wifi lwip nvs_flash)
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)
if(OPENOSC_FNIRSI_ESP_BOARD STREQUAL "xiao")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE OPENOSC_FNIRSI_XIAO_ESP32S3=1)
endif()
