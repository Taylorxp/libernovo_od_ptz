#ifndef OD_PTZ_FIRMWARE_VERSION_H
#define OD_PTZ_FIRMWARE_VERSION_H

/**
 * @file firmware_version.h
 * @brief 固件版本信息接口：汇总根目录 VERSION 生成的版本号、编译时间与短提交号。
 *
 * 版本号由根目录 VERSION 文件在 CMake 配置阶段注入，禁止在其他位置硬编码版本字符串。
 */

#ifdef __cplusplus
extern "C" {
#endif

/** 固件版本信息快照，所有字符串由模块内部静态存储，调用方不得修改或释放。 */
typedef struct {
    const char* firmware_id; /*!< 固件标识，格式为 `od_ptz-dual-foc-<版本号>`。 */
    const char* version;     /*!< 语义化版本号，例如 `1.0.0`。 */
    const char* build_date;  /*!< 编译日期，格式 `YYYY-MM-DD`。 */
    const char* build_time;  /*!< 编译时间，格式 `HH:MM:SS`。 */
    const char* git_commit;  /*!< 构建时 Git 短提交号，无 Git 环境时为 `unknown`。 */
} firmware_version_info_t;

/**
 * @brief 获取固件版本信息。
 *
 * 首次调用时解析编译日期，返回的指针在程序生命周期内保持有效。
 * 建议在创建其他任务前完成首次调用，避免并发初始化。
 *
 * @return 指向静态版本信息结构的只读指针，永不返回 NULL。
 */
const firmware_version_info_t* firmware_version_get(void);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_FIRMWARE_VERSION_H */
