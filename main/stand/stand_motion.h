#ifndef OD_PTZ_STAND_MOTION_H
#define OD_PTZ_STAND_MOTION_H

/**
 * @file stand_motion.h
 * @brief v3 会话、运动组和通知。初始化后所有接口只由 stand 任务串行调用。
 */
#include "esp_err.h"
#include "stand_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化固定资源，重复调用保留零点和运行状态。 */
esp_err_t stand_motion_init(void);
/** @brief 切换订阅代次或处理同一订阅内的接收溢出。 */
void stand_motion_set_link(bool subscribed, bool overflow);
/** @brief 在一批写入前采集同一轮的三轴遥测。 */
void stand_motion_sample(void);
/**
 * @brief 按当前订阅和会话判断事务是否有资格参与顺序登记，不修改任何状态。
 * @param[in] frame 已验 CRC 的帧。
 * @return 属于当前控制端的事务返回 true，心跳及更新返回 false。
 */
bool stand_motion_owns_transaction(const stand_frame_t* frame);
/** @brief 对已登记顺序的合法 STOP 提前撤销活动输出，事务结果仍按到达顺序处理。 */
void stand_motion_preempt(const stand_frame_t* stop, int64_t received_us);
/** @brief 按接收时刻处理一条经 CRC 校验的写入。 */
void stand_motion_handle_frame(const stand_frame_t* frame, int64_t received_us);
/** @brief 在同轮所有控制帧处理完毕后推进各组，断链时仍执行停机确认。 */
void stand_motion_tick(int64_t now_us);
/** @brief 读取最高优先级事件，返回通知字节数，零表示没有事件。 */
size_t stand_motion_peek_event(stand_notification_t* out);
/** @brief 仅当本次通知已成功提交给协议栈时调用，解锁相应组的准备阶段。 */
void stand_motion_pop_event(void);
/** @brief 生成当前会话的 D1，未打开时返回零。 */
size_t stand_motion_build_feedback(stand_notification_t* out);

#ifdef __cplusplus
}
#endif
#endif /* OD_PTZ_STAND_MOTION_H */
