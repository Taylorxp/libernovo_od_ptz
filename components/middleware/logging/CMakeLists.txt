# 统一日志接口：支持 ESP-IDF 与主机 NONE 双后端。
idf_component_register(
    INCLUDE_DIRS "include"
    REQUIRES
        log
)
