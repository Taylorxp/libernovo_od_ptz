# main 组件构建脚本：注册应用入口、FOC 驱动与串口调试源文件。
idf_component_register(
    SRCS
        "app_main.c"
        "foc_config.c"
        "drivers/foc_pwm_driver.c"
        "drivers/as5600.c"
        "foc/foc_math.c"
        "foc/foc_motion.c"
        "foc/foc_pid.c"
        "foc/foc_motor.c"
        "ptz/ptz_motion.c"
        "debug/serial_console.c"
    INCLUDE_DIRS "."
                 "platform"
                 "drivers"
                 "foc"
                 "ptz"
                 "debug"
    PRIV_REQUIRES
        esp_driver_mcpwm
        esp_driver_i2c
        esp_driver_gpio
        esp_driver_usb_serial_jtag
        esp_timer
)
