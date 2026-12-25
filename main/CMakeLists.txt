# main 组件构建脚本：注册应用入口、FOC/有刷驱动与串口调试源文件。
idf_component_register(
    SRCS
        "app_main.c"
        "foc_config.c"
        "firmware_version.c"
        "drivers/foc_pwm_driver.c"
        "drivers/as5600.c"
        "drivers/brushed_driver.c"
        "brushed/brushed_encoder.c"
        "brushed/brushed_motor.c"
        "foc/foc_math.c"
        "foc/foc_motion.c"
        "foc/foc_pid.c"
        "foc/foc_motor.c"
        "ptz/ptz_motion.c"
        "stand/stand_frame.c"
        "stand/stand_motion.c"
        "ble/stand_ble.c"
        "debug/serial_console.c"
    INCLUDE_DIRS "."
                 "platform"
                 "drivers"
                 "brushed"
                 "foc"
                 "ptz"
                 "stand"
                 "ble"
                 "debug"
    PRIV_REQUIRES
        esp_driver_mcpwm
        esp_driver_i2c
        esp_driver_gpio
        esp_driver_usb_serial_jtag
        esp_driver_ledc
        esp_driver_pcnt
        esp_adc
        esp_timer
        bt
        nvs_flash
)

# 顶层 CMakeLists 从 VERSION 解析出的版本号与短提交号必须存在，避免静默生成空版本。
if(NOT OD_PTZ_VERSION MATCHES "^[0-9]+\\.[0-9]+\\.[0-9]+$")
    message(FATAL_ERROR "OD_PTZ_VERSION is not set; root CMakeLists.txt must read VERSION first")
endif()
target_compile_definitions(${COMPONENT_LIB} PRIVATE
    OD_PTZ_VERSION_STRING="${OD_PTZ_VERSION}"
    OD_PTZ_GIT_COMMIT_STRING="${OD_PTZ_GIT_COMMIT}"
)
