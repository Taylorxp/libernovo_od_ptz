# USB Serial/JTAG 文本调试控制台接入层。
idf_component_register(
    SRCS
        "serial_console.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES
        actuator
        contracts
        domain
        esp_driver_usb_serial_jtag
        esp_system
        esp_timer
        freertos
        log
        logging
        quad_encoder
)
