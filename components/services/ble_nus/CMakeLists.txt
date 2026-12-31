# NimBLE NUS 服务、广播、双页 RX 与通知上报（不直接依赖电机执行器或全局 NVS 初始化）。
idf_component_register(
    SRCS
        "stand_ble.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES
        bt
        domain
        esp_system
        esp_timer
        freertos
        logging
        stand_ble_protocol
        tasks
)
