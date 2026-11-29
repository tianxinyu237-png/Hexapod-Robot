#ifndef APP_DEBUG_CAL_H
#define APP_DEBUG_CAL_H

/* ============================================================================
 * app_debug_cal.h —— 逐舵机标定命令（从 app_debug.c 拆出，2026-11-29）
 *
 * 标定的目的：每颗 MG996R 装上去的中位都有偏差，dir 还可能反。
 * 这里维护的是「偏移量 off + 方向 dir」两张表，最终由 Servo_SetTickNow 换算。
 *
 * 子命令（angle 字段复用，号段不重叠）：
 *   1/2/3/4/5/6   off += +5/+1/-1/-5/+10/-10
 *   10            18 颗全摆到标定姿态（90°）
 *   11            单颗 offset 清零
 *   13            单颗方向翻转
 *   22            SAVE 写 Flash
 *   23            打印全部 18 颗的 off/dir/当前 tick
 *   24            LOAD 从 Flash 读
 *   25            RESET ALL（全清零）
 *   60~700        直接跳到指定 tick（一次到位，不用敲几十次 +5）
 * ==========================================================================*/

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 处理一条标定命令。id = 舵机 0~17，angle = 子命令或目标 tick */
void DebugCal_Handle(uint8_t id, uint16_t angle);

#ifdef __cplusplus
}
#endif

#endif /* APP_DEBUG_CAL_H */
