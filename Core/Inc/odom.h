#ifndef __ODOM_H
#define __ODOM_H

#include <stdint.h>
#include "leg_gait.h"

/* ================= 里程计（增量式） =================
 *
 * 分工：
 *   固件   = 只测量。累加"本拍沿朝向走了多远"，发送时原子取走并清零。
 *   上位机 = 做推算。用 Yaw / vYaw 把位移积成 x / y，做圆弧积分和蟹行补偿。
 *
 * 固件里没有三角函数、没有坐标变换 —— 那些都在上位机，
 * 改标定参数不用重烧程序，这是有意的分层。
 */

/* 每拍位移 = gait_v * ODOM_K_STRIDE / GAIT_N
 *   理论值 = 1 / (1 - GAIT_SWING_FRAC)
 *   （摆动相腾空时脚不推机身，只有支撑相那段时间机身真在走，
 *     所以实际速度 = gait_v / 支撑相占比）
 *   ★ 2026-11-28 SWING_FRAC 由 0.35 改 0.5，这里跟着从 1.538 改成 2.0
 *   （1/0.65 → 1/0.5）。同一个步幅下机器人现在快 30%，里程必须同步，
 *   否则里程计少报三成。
 *   ★ 2026-11-28 步幅缩放 0.6 之后：满杆 gait_v=20 每周期只走 12cm，
 *     odom 每周期累加 gait_v*K = 20*K，要等于 12 → K = 0.6。
 *     这个是理论值，实机量一段距离后按 K = L / (gait_v * N) 重标一次。 */
#define ODOM_K_STRIDE   0.60f

extern volatile float odom_ds;      /* 带符号位移增量 cm：前进为正、后退为负 */

void  Odom_Add(float ds);           /* 累加：步态任务每拍调用一次 */
float Odom_Take(void);              /* 取走并清零：发送任务每帧调用一次 */
void  Odom_Reset(void);             /* 手动复位（重新开始一段路径时调） */

#endif
