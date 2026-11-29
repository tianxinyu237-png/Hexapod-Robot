#ifndef APP_SELFTEST_H
#define APP_SELFTEST_H

#ifdef __cplusplus
extern "C" {
#endif

/* 上电扫角自检开关：
 *   0 = 不跑（当前就是 0，正常启动直接进步态）
 *   1 = 上电先跑第 5 关那套「写寄存器/读回/两轮扫角」，大约 20 秒
 * 打开它会上电狂甩 18 路舵机，装好腿以后别开。 */
#define PCA_SELFTEST   0

/* 上电把 0x40~0x47 挨个问一遍，看两块 PCA9685 在不在线 */
void I2C_ScanPrint(void);

/* 上面那个开关为 1 时才有实际动作，为 0 时是空函数 */
void SelfTest_Sweep(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_SELFTEST_H */
