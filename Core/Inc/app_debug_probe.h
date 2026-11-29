#ifndef APP_DEBUG_PROBE_H
#define APP_DEBUG_PROBE_H

/* ============================================================================
 * app_debug_probe.h —— 寄存器取证类调试命令（从 app_debug.c 拆出，2026-11-29）
 *
 * 这一组命令的共同点：只读/直接写 PCA9685 寄存器，完全绕开映射表和 IK。
 * 用途是「舵机动了没有 / 写没写进去 / 到底落到哪条通道」这类取证，
 * 而不是正常操控。
 *
 *   DBG_DUMP    两块板的 MODE1/PRESCALE + 18 路 OFF 寄存器全量回读
 *   DBG_SCAN41  0x41 的 16 通道 LED 块一次读全（64 字节）
 *   DBG_SWEEP   逐通道扫角：每路 120° -> 60° -> 90°，故意绕开 s_port 映射表
 *   DBG_RANGE   单通道行程扫描：tick 150 -> 600，每步 73us
 *
 * ★ 后两个是跨轮状态机（每路要停 900ms 等人看），所以拆成 Tick + Start：
 *   主循环每轮调 DebugProbe_Tick() 推进，收到命令时调 Start 起头。
 * ==========================================================================*/

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 主循环每轮调一次：推进正在进行的 SWEEP / RANGE 状态机（没有进行中的就立即返回） */
void DebugProbe_Tick(void);

void DebugProbe_StartSweep(uint8_t board);   /* board: 0 = 0x40, 1 = 0x41 */
void DebugProbe_StartRange(uint8_t id);      /* id: 0~17 */
void DebugProbe_Dump(void);
void DebugProbe_Scan41(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_DEBUG_PROBE_H */
