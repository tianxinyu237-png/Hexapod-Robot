/* ============================================================================
 * leg_pca.h —— 18 路舵机驱动（2 × PCA9685，I2C）
 *
 * 这是 six_robot/User/leg.c 的替换版：
 *     原来：24 路总线舵机板，UART5 发 "#000P1500T0800!" 字符串
 *     现在：两块 PCA9685，I2C 直接写寄存器
 *
 * 上层 leg_gait.c / leg_angle.c 一行都不用改，只改 leg_gait.c 的 GaitSend()
 * 一个函数体（见 README）。
 * ==========================================================================*/

#ifndef LEG_PCA_H
#define LEG_PCA_H

#include "main.h"

/* ---------------------------------------------------------------------------
 * 硬件配置 —— 按你自己的板子改这里
 * -------------------------------------------------------------------------*/

/* 舵机行程：MG996R 是 180°，总行程角填 180；如果是 270° 总线舵机填 270
   ★ 加 #ifndef 保护：如果工程里还有 leg.h（SERVO_MAX_DEG=270），
     以本文件的值为准需要把 leg.h 的 270 改成 180，或者干脆删掉 leg.c/leg.h。 */
#ifndef SERVO_MAX_DEG
#define SERVO_MAX_DEG       270
#endif

/* 总舵机数：6 腿 × 3 关节 */
#define SERVO_NUM           18

/* 每块 PCA9685 用几个通道（18 个分两块：9 + 9） */
#define SERVO_PER_PCA       9

/* I2C 地址（7 位，函数内部会 <<1）
   第二块板把 A0 焊到 VCC 就是 0x41 */
#define PCA1_ADDR           0x40
#define PCA2_ADDR           0x41

/* ---------------------------------------------------------------------------
 * 脉宽安全范围（单位：PCA9685 tick，50Hz 下 1 tick = 4.88us）
 *
 *   ★ 不是教科书的 500~2500us（tick 102~512）。
 *   MG996R 实际机械行程普遍小于标称 180°，给到 610us / 2400us 会让它
 *   顶住限位继续出力 → 堵转 → 线圈发烫 → 烧毁。
 *   这是实测撞出来的：连续换三版固件不动，最后是电源极性 + 脉宽双杀。
 *
 *   184 tick = 898us   430 tick = 2100us   307 tick = 1498us（中位）
 * -------------------------------------------------------------------------*/
#define SERVO_TICK_MIN      184
#define SERVO_TICK_MAX      430

/* 插值步长（ms）。10ms 一步 = 100Hz 更新，舵机听着连续且不抖 */
/* ★ 最终写 PWM 前一定夹在这两个数里。
 *
 *   ★ 2026-11-30 收紧：原来 MIN=60 / MAX=700（0.29ms ~ 3.42ms）。
 *   问题：Servo_DegToTickFor() 用这两个数做最后钳位，而 deg 允许到
 *   SERVO_MAX_DEG(270)，算出来 270° → 553 tick = 2.70ms，直接超 MG996R
 *   的 2.50ms 上限 → 舵机顶住机械限位一直出力 → 堵转 → 齿轮磨平、
 *   电位器烧穿（症状就是「舵机在里面不停转」）。
 *
 *   现在按 MG996R 数据手册的真物理边界夹：
 *       0.50ms = 102 tick     2.50ms = 512 tick
 *
 *   MIN 60→102：防低端顶死（0.29ms 同样会堵转，只是另一头）。
 *   MAX 700→512：2.50ms 就是手册上限，再高全靠运气。
 *
 *   代价：offset ±100 在极端角度会被吃掉一部分（430+100=530 → 夹 512）。
 *   这是拿行程换安全 —— 已经烧过一颗舵机了，这笔账划算。
 * -------------------------------------------------------------------------*/
#define SERVO_CAL_TICK_MIN  102
#define SERVO_CAL_TICK_MAX  512

/* ---------------------------------------------------------------------------
 * ★ 逐舵机标定 —— 偏移模型（2026-11-28 重写，替换原来的三点标定）
 *
 *   原来每颗记 t0/t90/t180 三个 tick，做分段线性插值。实测有三个坑，全撞过：
 *     1. 两次标记打到同一个 tick（t0==t90）→ 那一段斜率变 0 → 关节冻结不动；
 *     2. t0/t180 没标时仍是出厂 184/430，可 t90 已经改了 → 六条腿的斜率
 *        互相差到 4.9 倍（实测 0.56 ~ 2.73 tick/度），三角步态必瘸；
 *     3. 18×3 个数没法一眼核对，错一个就是一条腿不动。
 *
 *   现在每颗只记一个数：偏移量 off（±100 tick）
 *       tick = 基准换算(deg, dir) + off
 *   基准换算是全场共用的同一条斜线（184→430 覆盖 0~180°，再往上线性外推），
 *   所以六条腿的行程比例天生一致，标定只负责「把这条腿挪正」。
 *   这是 rookidroid/hexapod 的做法（它的 offset 也限 ±100）。
 * -------------------------------------------------------------------------*/
#define SERVO_CAL_OFF_MAX   100     /* 单颗偏移上限 ±100 tick ≈ ±73° */

/* 有符号换算：基准斜线 + 该颗的偏移 + 方向。上层只用这一个入口 */
uint16_t Servo_DegToTickFor(uint8_t id, float deg);

/* 把所有颗的偏移清零、方向归正（= 回到出厂几何） */
void Servo_CalResetAll(void);

/* 单颗微调：偏移量 ± delta 并立即按「最后一次下发的角度」重算输出 */
void Servo_CalNudge(uint8_t id, int16_t delta);

/* 直接设一颗的偏移（会被夹在 ±SERVO_CAL_OFF_MAX） */
void Servo_CalSetOffset(uint8_t id, int16_t off);

/* 取一颗的标定：off + dir。成功返回 1 */
uint8_t Servo_CalGet(uint8_t id, int16_t *off, uint8_t *dir);

/* 方向：0=正向  1=反向 */
void Servo_CalSetDir(uint8_t id, uint8_t dir);

/* 18 颗一起摆到标定姿态（逻辑 90°），偏移已经算进去了 */
void Servo_CalPose(void);

/* 存 / 读 Flash（0x080E0000，sector 11）。Save 返回 0 表示成功 */
uint8_t Servo_CalSave(void);
uint8_t Servo_CalLoad(void);

/* ---- 站姿表（实测角度，覆盖 IK）----
 * 站立位不再信 IK：人把腿摆正 → Stand_SaveFromNow() 存 Flash → 
 * GaitPose(STAND) 直接读这张表。装歪哪条腿就改哪条，不用重算几何。 */
uint8_t Stand_Ready(void);              /* 1 = 表有效 */
float   Stand_Deg(uint8_t id);          /* 该舵机的站姿角 */
uint8_t Stand_Load(void);               /* 上电读一次 */
uint8_t Stand_SaveFromNow(void);        /* 把当前 18 路位置存成站姿，0 = 成功 */
void    Stand_Clear(void);              /* 丢弃表，回落 IK */

/* 偏移越界的颗数（正常恒 0，只在打印里出现，不拦输出） */
extern uint8_t g_cal_bad_n;
#define SERVO_STEP_MS       10

/* 最短动作时间，防止 ms=0 时除零 */
#define SERVO_MIN_MS        20

/* ---------------------------------------------------------------------------
 * 接口
 * -------------------------------------------------------------------------*/

/* 初始化两块 PCA9685（50Hz + 清 RESTART） */
/* 原样写一条通道（不经映射表）：pca_addr = 0x40/0x41, ch = 0~15 */
void Servo_SetTickRaw(uint8_t pca_addr, uint8_t ch, uint16_t tick);

/* 查询 id 对应的 (板地址, 通道) */
void Servo_GetPort(uint8_t id, uint8_t *addr, uint8_t *ch);

void Servo_Init(void);
/* 映射表自检：有没有两个舵机抢同一条 (板, 通道)。>0 就是有冲突 */
extern uint8_t g_map_dup_n;
extern uint8_t g_map_dup_a;
extern uint8_t g_map_dup_b;

/* 立即把一个逻辑舵机号（0~17）写到指定角度，不做插值。
   用途：上电归中位、急停。 */
void Servo_SetDegNow(uint8_t id, float deg);

/* 立即写一个 tick 值（内部接口，也开放给标定用） */
void Servo_SetTickNow(uint8_t id, uint16_t tick);

/* 单舵机：在 ms 毫秒内从当前位置线性插值转到 deg 度。
   ★ 阻塞，内部按 SERVO_STEP_MS 分步延时。 */
void Servo_MoveDeg(uint8_t id, float deg, uint16_t ms);

/* ★ 批量同步：n 个舵机同时从各自当前位置插值到目标角度。
   对应原来 GaitSend(list, n, ms) 的作用 —— 一次调用，n 个关节同步到位。 */
void Servo_SyncDeg(const uint8_t *id, const float *deg, uint8_t n, uint16_t ms);

/* 急停标志：串口中断置 1，正在跑的插值循环看到就立刻退出、停在当前位置。
 * 由 Servo_SyncDeg 内部清零，调用方不用管。 */
extern volatile uint8_t g_servo_abort;

/* 18 个舵机全部回中位（90°），立即生效 */
void Servo_AllCenter(void);

/* ★ 上电静默开关
   Servo_Arm()      收到第一条有效指令时调用，之后才开始真正输出 PWM
   Servo_IsArmed()  查当前是否已接管（0 = 上电后还没动过） */
void    Servo_Arm(void);
uint8_t Servo_IsArmed(void);

/* ★ 关闭总闸（2026-11-24）
   退出调试模式时调用：s_armed 清 0 后 Servo_SyncDeg 直接 return，
   PWM 保持最后写入的值，舵机不再被步态主循环重摆。
   下一次真正的手柄操作会通过 Servo_Arm() 重新接管。 */
void    Servo_Disarm(void);

/* 读一个寄存器（诊断用：读 PRESCALE=0xFE 判断芯片有没有掉压复位） */
uint8_t Servo_ReadReg(uint8_t pca_addr, uint8_t reg, uint8_t *out);

/* I2C write diagnostics (used by DBG_DUMP) */
extern volatile uint8_t  g_i2c_res;
extern volatile uint8_t  g_i2c_addr;
extern volatile uint8_t  g_i2c_base;
extern volatile uint16_t g_i2c_want;
extern volatile uint16_t g_i2c_got;
extern volatile uint8_t  g_i2c_id;
extern volatile uint16_t g_i2c_cur0;

uint16_t Servo_CurTick(uint8_t id);

extern volatile uint32_t g_sync_in;
extern volatile uint32_t g_sync_noarm;
extern volatile uint32_t g_sync_jan;
extern volatile uint8_t  g_sync_ready;
extern volatile uint16_t g_sync_tgt;
extern volatile uint32_t g_sync_wr;
extern volatile uint32_t g_sync_abrt;
extern volatile uint32_t g_sync_steps;
extern volatile uint8_t  g_servo_abort;

/* ---------------------------------------------------------------------------
 * 可供上层复用的换算函数
 * -------------------------------------------------------------------------*/
uint16_t Servo_DegToTick(float deg);

#endif /* LEG_PCA_H */
