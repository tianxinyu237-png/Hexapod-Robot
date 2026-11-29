/* ============================================================================
 * jy61p_stub.h —— JY61P 姿态传感器的占位实现
 *
 * 为什么需要：six_robot 的 balance.c 要 Pitch/Roll（做姿态补偿），
 *             leg_gait.c 要 Yaw/vYaw（做航向闭环）。
 *             你手上没有 JY61P，所以这里全部给 0。
 *
 * 效果：
 *   - Yaw = 0, gait_yaw_target = 0 → YawPid() 输出恒 0 → 等价开环
 *   - Pitch = Roll = 0 → Level_Rotate() 是恒等变换 → 不做姿态补偿
 * 这两个都是"安全降级"，不影响步态本身跑起来。
 *
 * 以后接上传感器，删掉 stub、换真的 JY61P.c 即可。
 * ==========================================================================*/
#ifndef JY61P_STUB_H
#define JY61P_STUB_H

extern volatile float Yaw;
extern volatile float vYaw;
extern volatile float Pitch;
extern volatile float Roll;

void JY61P_Stub_Init(void);

#endif
