#ifndef APP_GAIT_H
#define APP_GAIT_H

/* ============================================================================
 * app_gait.h —— 步态编排（从 main.c 拆出，2026-11-29）
 *
 * 主循环只做一件事：不停调用 App_Tick()。一次 App_Tick = 一个控制周期，
 * 里面按优先级处理：[HB] 心跳 -> 调试模式抢占 -> 手柄映射 -> 跑一个步态周期 -> 打状态行。
 *
 * 为什么单独成文件：这段是「业务逻辑」，跟 CubeMX 生成的时钟/外设初始化
 * 完全无关。混在 main.c 里既让 main 长到 300 多行，又容易被 CubeMX 重新
 * 生成时误伤。
 * ==========================================================================*/

#include "leg_gait.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 步幅上限（cm / 度）。超过这两个数腿就开始打架 —— 步幅是照它们设计的。
 * 横移 GAIT_LAT_MAX 在 leg_gait.h 里，跟 GAIT_V_MAX 同尺度。 */
#define GAIT_V_MAX       20.0f
#define GAIT_TURN_MAX    10.0f

/* 步态工作区：必须 18 个元素（gait_init 只用前 9 个，leg_gait 要用满 18 个）。
 * 非 static：app_debug.c 的 STAND 命令要 Gait_StandPose 算好后从这里读角度。 */
extern GaitServo gait_list[];

/* 上电调一次：舵机/腿几何/PID 初始化 + 18 路归中位（约 1.2 秒） */
void App_GaitInit(void);

/* 主循环每轮调一次：内部可能阻塞约 1 秒（一个完整步态周期） */
void App_Tick(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_GAIT_H */
