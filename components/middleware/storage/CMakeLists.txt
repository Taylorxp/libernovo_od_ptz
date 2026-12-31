# 全局 NVS 存储初始化端口。
idf_component_register(
    SRCS
        "storage_nvs.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES
        logging
        nvs_flash
)
