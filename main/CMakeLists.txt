# main 组合根：仅负责有序启动各组件并注册任务水位读取回调。
idf_component_register(
    SRCS
        "app_main.c"
        "app_startup.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        actuator
        ble_nus
        contracts
        domain
        freertos
        logging
        storage
        tasks
        usb_console
)
