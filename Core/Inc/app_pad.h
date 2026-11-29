#ifndef APP_PAD_H
#define APP_PAD_H

/* ============================================================================
 * app_pad.h —— 手柄链路（从 main.c 拆出，2026-11-29）
 *
 * 协议（PC 端 bridge/protocol.py，小端序，50Hz）：
 *   偏移  长度  内容
 *    0     2    magic   'H' 'X'
 *    2     1    version 0x01=手柄包 16 字节 / 0x02=调试包 8 字节
 *    3     1    seq     0..255 循环
 *    4     1    flags   bit0=STOP  bit1=GAIT  bit2=HOME
 *    5     2    vx      int16  前后
 *    7     2    vy      int16  左右
 *    9     2    omega   int16  转向
 *   11     2    body    int16  机身高度
 *   13     1    speed   0..255
 *   14     1    gait    0=三角 1=波纹
 *   15     1    checksum = 前 15 字节异或
 *
 * ★ 解析状态机在 app_pad.c，接收由 UART 的 RxCplt 回调驱动（中断上下文）。
 *   这里只把「主循环要读的控制量」暴露出去。
 * ==========================================================================*/

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PAD_PKT_SIZE     16u
#define PAD_TIMEOUT_MS   500u      /* 超过这么久没收到好包 -> pad_link = 0，步态停 */

/* 归一化控制量，-1..1 */
extern volatile float    pad_nx, pad_nw;   /* 前后 / 转向 */
extern volatile float    pad_ny, pad_bh;   /* 横移 / 机身升降 */
extern volatile float    pad_spd;          /* 0..1 速度系数 */
extern volatile uint8_t  pad_stop;         /* 1 = 手柄按了急停（A） */
extern volatile uint8_t  pad_stand;        /* 1 = 手柄按了站立撑起（X） */
extern volatile uint32_t pad_tick;         /* 最后一次收到好包的时刻 */
extern volatile uint8_t  pad_link;         /* 1 = 链路正常 */

extern volatile uint32_t g_uart_err;       /* UART 出错次数：排查时看它有没有在涨 */

/* 上电时调一次，把第一个字节的接收中断挂上 */
void Pad_Start(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_PAD_H */
