# 纯 C FOC 数学、PID 与轨迹规划核心（零 SDK 依赖，可主机单测）。
idf_component_register(
    SRCS
        "foc_math.c"
        "foc_motion.c"
        "foc_pid.c"
    INCLUDE_DIRS "include"
)
