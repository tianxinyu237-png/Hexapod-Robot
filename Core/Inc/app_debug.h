#ifndef APP_DEBUG_H
#define APP_DEBUG_H

/* ============================================================================
 * app_debug.h —— 调试模式（网页调试台）的协议与状态（从 main.c 拆出，2026-11-29）
 *
 * 数据流：网页按钮 -> WS -> bridge -> 串口 8 字节包(0x02 版) -> Pad_FeedByte
 *         -> 压进 g_q 队列 -> 主循环 Debug_Loop 取出来执行
 *
 * ★ 这里只放「协议常量 + 状态变量声明 + 入口原型」，
 *   执行逻辑在 app_debug.c，主循环和 Pad_FeedByte 都通过本头文件访问状态。
 * ==========================================================================*/

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * ★ 调试模式（网页调试台用）—— 绕过 IK，直接写单个舵机角度
 *
 *   点网页按钮 -> WS -> bridge -> 串口 8 字节包 -> 这里
 *
 *   为什么绕过 IK：调试的目的就是量真机（每个舵机 0/45/90/135/180 各停一次，
 *   记下腿的实际位置），经过 IK 反而混进了错的腿长参数。
 * ==========================================================================*/
#define DBG_PKT_SIZE    8u          /* 调试包长度 */

#define DBG_ALL_90      0x01u       /* 18 路全部到 90°（markwtech 机械基准） */
/* ★ 分批发脉冲：18 个 MG996R 同时起动峰值 7~13A，
 *   小电源会被拉塌 -> MCU 复位 -> gait_init 再拽一次 -> 看起来"停不下来"。
 *   每批只动 6 路，同时起动电流砍到 1/3。 */
#define SERVO_BATCH     6u
#define DBG_SET_ONE     0x02u       /* 单舵机：servo=0~17, angle=0~180 */
#define DBG_EXIT        0x03u       /* 退出调试，回 STAND */
#define DBG_PING        0x04u       /* 心跳：只续超时，一个舵机都不碰 */
#define DBG_DUMP        0x07u       /* 回读 PCA9685 寄存器，排查写没写进去 */
#define DBG_HB          0x08u       /* 健康心跳：只回一句 [HB]，不接管、不续超时、不动总闸 */
#define DBG_SWEEP       0x0Au       /* 通道扫描：servo=0 扫 0x40，=1 扫 0x41（不经映射表） */
#define DBG_SCAN41      0x0Bu       /* 全量取证：两块板 MODE1/MODE2/PRESCALE + 0x41 全部 16 通道 */
#define DBG_RANGE       0x0Cu       /* 行程扫描：servo=id，tick 150->600，每步 15 tick(73us) */
#define DBG_CAL         0x0Du       /* 逐舵机标定：servo=id, angle=子命令 */
#define DBG_STOP        0x05u       /* 急停：所有舵机立刻停在当前位置 */
#define DBG_STAND_SAVE  0x0Eu       /* 把当前 18 路位置记成站姿，写 Flash */

/* ★ 原来 30 秒。单腿调试时人要慢慢看、慢慢试，30 秒没点就自动退出，
 *   一退出主循环就把六条腿重新摆到 STAND —— 看着像"我只动了一条腿，
 *   其他腿也动了"，其实是被踢出调试模式后步态接管了。
 *   现在放宽到 10 分钟，前端每 5 秒发 DBG_PING 续命。 */
#define DBG_IDLE_MS     600000u     /* 10 分钟没调试包 -> 自动退出，防止失控 */

/* ★ 急停后"静默窗"：这段时间里到达的单舵机命令一律丢弃。
 *   原因：网页滑块 onChange 每动一格就发一条命令，按停止时管道（USB 缓冲 +
 *   串口 + MCU 接收缓冲）里还排着一串老命令，它们会在几百毫秒内陆续到达，
 *   每条都会解除急停并让某个舵机再动一下 —— 表现就是"按了停止还在动"。
 *   400ms 足够把管道排空，人手指来不及在 400ms 内再点一次滑块。 */
#define DBG_STALE_MS    400u

/* ============================================================================
 * 跨模块可见的调试状态
 * 定义在 app_debug.c；主循环用它判断该不该停步态，Pad_FeedByte 用它投递命令。
 * 全部 volatile：中断里写、主循环里读。
 * ==========================================================================*/
extern volatile uint8_t  dbg_mode;          /* 1 = 调试模式，步态完全停掉 */
extern volatile uint8_t  dbg_hold;          /* 1 = 急停锁定，一根线都不动 */
extern volatile uint32_t dbg_hold_tick;     /* 最后一次急停的时刻（判断静默窗） */
extern volatile uint8_t  dbg_cmd;           /* 待执行的命令 */
extern volatile uint8_t  dbg_servo;         /* 0~17 */
extern volatile uint16_t dbg_angle;         /* 0~270（3 号舵机范围） */
extern volatile uint8_t  dbg_dirty;         /* 1 = 有新命令待执行 */
extern volatile uint32_t dbg_tick;          /* 最后一次收到调试包的时刻 */
extern volatile uint8_t  dbg_last_srv;      /* 最近一次动过的舵机（打印用） */
extern volatile uint16_t dbg_last_ang;      /* 最近一次写过的角度（打印用） */
extern volatile uint8_t  hb_req;            /* 收到 0x08 -> 主循环回一句 [HB] */
extern volatile uint32_t g_dbg_over;        /* 队列溢出计数 */

#define DBG_Q_N 16u
typedef struct { uint8_t cmd, servo; uint16_t angle; } DbgJob;  /* angle 16 位 0~270 */
extern DbgJob g_q[DBG_Q_N];
extern volatile uint8_t g_q_wr, g_q_rd;

/* 主循环里调：从队列取一条调试命令执行 */
void Debug_Loop(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_DEBUG_H */
