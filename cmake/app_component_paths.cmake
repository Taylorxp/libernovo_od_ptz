# 显式注册 OD-PTZ 全部自有组件根目录；层级目录本身不是组件。
set(APP_COMPONENT_PATHS
    components/application/access/usb_console
    components/application/domain
    components/application/tasks
    components/bsp
    components/common/contracts
    components/drivers/as5600
    components/drivers/foc_3pwm
    components/drivers/quad_encoder
    components/drivers/yf80_brushed
    components/hardware/actuator
    components/middleware/foc_core
    components/middleware/logging
    components/middleware/stand_ble_protocol
    components/middleware/storage
    components/services/ble_nus
)
