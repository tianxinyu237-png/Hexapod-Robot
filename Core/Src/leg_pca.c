/* ============================================================================
 * leg_pca.c —— 18 路舵机驱动（2 × PCA9685，I2C）
 *
 * 替换 six_robot/User/leg.c
 *
 * 核心差异：
 *   原版   Servo_MoveDeg(id, deg, ms) → 拼 "#000P1500T0800!" 串口发出，
 *          舵机板**自己**在 ms 内做梯形速度规划。
 *   本版   PCA9685 没有"过渡时间"这种寄存器，只有"当前这条通道输出多少 tick"。
 *          所以 ms 必须由**软件分步插值**实现，否则 18 个舵机会同时"啪"地
 *          跳到目标 → 电流冲击 + 齿面冲击 + 步态失去时间信息。
 *
 * 已验证的注意点（来自本项目 03_1 的实测）：
 *   1. 从 SLEEP 唤醒后 MODE1 的 RESTART 位（bit7）会被置 1，所有通道静默。
 *      必须写 1 清它 —— 这就是"寄存器全对但舵机不动"的唯一原因。
 *   2. 脉宽用 898~2100us（tick 184~430），不用教科书的 500~2500us。
 *      超出会让 MG996R 顶住机械限位持续出力 → 堵转发热 → 烧线圈。
 * ==========================================================================*/

#include "leg_pca.h"

/* ---------------------------------------------------------------------------
 * PCA9685 寄存器
 * -------------------------------------------------------------------------*/
#define PCA_MODE1           0x00
#define PCA_PRESCALE        0xFE
#define PCA_LED0_ON_L       0x06

/* 50Hz：prescale = round(25MHz / (4096 * 50Hz)) - 1 = 121 */
#define PCA_PRESCALE_50HZ   121

/* ---------------------------------------------------------------------------
 * I2C 句柄：CubeMX 里 I2C1 生成的全局变量
 * 如果你的实例叫别的名字（hi2c2 之类），改这两行
 * -------------------------------------------------------------------------*/
extern I2C_HandleTypeDef hi2c1;

/* ---------------------------------------------------------------------------
 * 内部状态
 * -------------------------------------------------------------------------*/

/* 每个逻辑舵机当前输出的 tick，用于插值起点。
   上电时是垃圾值，所以用 s_ready 标记首次调用。 */
static uint16_t s_cur_tick[SERVO_NUM];

/* 0 = 还没写过任何值；1 = s_cur_tick 可信 */
static uint8_t  s_ready = 0;

/* ---------------------------------------------------------------------------
 * ★ 上电静默开关（2026-11-24）
 *
 *   0 = 还没收到过任何指令 -> Servo_SyncDeg 直接返回，一个 PWM 脉冲都不发。
 *       舵机保持松开，机器人维持机械原状，不会开机自己归中位/撑起来。
 *   1 = 收到第一条有效指令（网页调试包 / 手柄有输入）-> 开始正常控制。
 *
 *   为什么要这个：gait_init() 上电会把 18 路分两批拽到中位（约 1.2s），
 *   而 Servo_SyncDeg 首次调用是直接跳变不是插值，看起来就是"开机猛抽一下"。
 * -------------------------------------------------------------------------*/
static volatile uint8_t s_armed = 0u;

void Servo_Arm(void)
{
    s_armed = 1u;
}

uint8_t Servo_IsArmed(void)
{
    return s_armed;
}

/* ★ 关闭总闸：退出调试模式时用。
   PWM 保持最后写入的值（PCA9685 会一直输出），所以舵机原地不动，
   但步态主循环的 GaitSend(18 路) 会被 Servo_SyncDeg 的 s_armed 判断挡掉，
   不会再出现"退出调试 -> 六条腿全被重摆一遍"。 */
void Servo_Disarm(void)
{
    s_armed = 0u;
}

/* ★ 读单寄存器（2026-11-24 诊断用）
   用途：每秒读一次 PRESCALE(0xFE)。正常应该读到 121（50Hz）。
   如果读到默认的 0x1E(30, 200Hz) 或者读失败，说明芯片被电流冲击掉压复位过，
   所有通道的脉宽会瞬间缩到 1/4 —— 这就是"只动一条腿、六条腿全动"的物理原因。 */
uint8_t Servo_ReadReg(uint8_t pca_addr, uint8_t reg, uint8_t *out)
{
    if (out == 0) { return 0u; }
    *out = 0xFFu;
    return (HAL_I2C_Mem_Read(&hi2c1,
                             (uint16_t)(pca_addr << 1),
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             out,
                             1u,
                             50u) == HAL_OK) ? 1u : 0u;
}

/* ---------------------------------------------------------------------------
 * 底层：单寄存器写
 * -------------------------------------------------------------------------*/
static void PCA_WriteReg(uint8_t pca_addr, uint8_t reg, uint8_t val)
{
    HAL_I2C_Mem_Write(&hi2c1,
                      (uint16_t)(pca_addr << 1),
                      reg,
                      I2C_MEMADD_SIZE_8BIT,
                      &val,
                      1,
                      100);
}

/* ---------------------------------------------------------------------------
 * 底层：初始化一块 PCA9685 到 50Hz
 *
 * 序列必须严格按这个顺序，每一步的延时都不能省：
 *   进 SLEEP → 等振荡器停 → 写 PRESCALE → 唤醒 → 等起振 → 清 RESTART
 * -------------------------------------------------------------------------*/
static void PCA_InitOne(uint8_t pca_addr)
{
    PCA_WriteReg(pca_addr, PCA_MODE1, 0x10);        /* SLEEP=1        */
    HAL_Delay(1);                                   /* 手册要 >=500us */

    PCA_WriteReg(pca_addr, PCA_PRESCALE, PCA_PRESCALE_50HZ);
    HAL_Delay(1);

    PCA_WriteReg(pca_addr, PCA_MODE1, 0x20);        /* SLEEP=0, AI=1  */
    HAL_Delay(5);                                   /* 等振荡器起振    */

    /* ★ RESTART 位：写 1 才清。不清的话 16 路全静默。 */
    PCA_WriteReg(pca_addr, PCA_MODE1, 0xA0);        /* AI=1 | RESTART=1 */
    HAL_Delay(1);
}

/* ---------------------------------------------------------------------------
 * 逻辑舵机号 → (PCA 地址, 通道)
 *
 *   id  0 ~ 8  → 0x40, ch 0 ~ 8
 *   id  9 ~ 17 → 0x41, ch 0 ~ 8
 * -------------------------------------------------------------------------*/
volatile uint8_t g_servo_abort = 0u;

/* I2C write diagnostic (2026-11-24): record HAL status + read-back value. */
volatile uint8_t  g_i2c_res  = 0xFFu;
volatile uint8_t  g_i2c_addr = 0u;
volatile uint8_t  g_i2c_base = 0u;
volatile uint16_t g_i2c_want = 0u;
volatile uint16_t g_i2c_got  = 0xFFFFu;
volatile uint8_t  g_i2c_id   = 0xFFu;
volatile uint16_t g_i2c_cur0 = 0u;
volatile uint32_t g_sync_in    = 0u;
volatile uint32_t g_sync_noarm = 0u;
volatile uint32_t g_sync_jan   = 0u;
volatile uint8_t  g_sync_ready = 0xFFu;
volatile uint16_t g_sync_tgt   = 0u;
volatile uint32_t g_sync_wr    = 0u;
volatile uint32_t g_sync_abrt  = 0u;
volatile uint32_t g_sync_steps = 0u;

/* ---------------------------------------------------------------------------
 * 舵机号 -> (板, 通道) 物理布局表   [2026-11-25 实物标定]
 *
 * 原来是「id < 9 走 0x40 的 ch(id)，否则走 0x41 的 ch(id-9)」，
 * 前提是 0x40 的 ch0~ch8 九个座子全都好使。实测 ch0 这个座子坏了：
 *   寄存器写 150° 回读 389 完全正确，但那个针脚上不出脉冲，舵机不动。
 * 硬件上腿1 的髋已改插 ch3 绕开它，所以映射必须跟着改，不能再靠加减算。
 *
 * 0x40 现在只有 8 个可用通道（ch0 报废），而板上要挂 id 0~8 共 9 个舵机，
 * 所以 id8（腿3 小腿）必须挪到 0x41 的空通道 ch9。此处一次性定死，
 * 以后腿2/腿3 上线就照这张表插，不要再靠猜。
 * -------------------------------------------------------------------------*/
typedef struct
{
    uint8_t  addr;                      /* 0x40 或 0x41 */
    uint8_t  ch;                        /* 板上通道 0~15 */
    int16_t  off;                       /* ★ 标定偏移：tick 修正量，±SERVO_CAL_OFF_MAX */
    uint8_t  dir;                       /* 0=正向  1=反向（内部按 270-deg 换算） */
} ServoPort;

/* ★ 去掉了 const：标定要能改它。路由部分仍然固定写在下面这张表里。 */
static ServoPort s_port[SERVO_NUM] =
{
    /* ★ 布局规则（只记这一条，不要再手改散点）：
     *   前 9 个（腿1~腿3）= 第一块板 0x40 -> PWM1..PWM8 + PWM10
     *   后 9 个（腿4~腿6）= 第二块板 0x41 -> PWM0..PWM8
     *   每条腿三个关节永远连在一起：髋 / 大腿 / 小腿。
     *
     *   唯一例外 id0：0x40 的 ch0 实测不出脉冲（寄存器写得进、针脚无波形），
     *   而 0x40 的 ch9~ch15 全空，所以腿1 的髋借 ch10。
     *
     * ★ 改完必看开机自检：Servo_Init() 会报出有没有两个舵机抢同一通道。
     *   上一版 {PCA2_ADDR,10u} 同时给了 id8 和 id17，两条腿连在一起动。 */
    { PCA1_ADDR, 15u, 0, 0u },  /* id0  腿1 髋    <- 例外：ch0/ch3/ch10/ch15 逐个试，定位到底是通道还是舵机 */
    { PCA1_ADDR, 1u, 0, 0u },  /* id1  腿1 大腿 */
    { PCA1_ADDR, 2u, 0, 0u },  /* id2  腿1 小腿 */
    { PCA1_ADDR, 3u, 0, 0u },  /* id3  腿2 髋   */
    { PCA1_ADDR, 4u, 0, 0u },  /* id4  腿2 大腿 */
    { PCA1_ADDR, 5u, 0, 0u },  /* id5  腿2 小腿 */
    { PCA1_ADDR, 6u, 0, 0u },  /* id6  腿3 髋   */
    { PCA1_ADDR, 7u, 0, 0u },  /* id7  腿3 大腿 */
    { PCA1_ADDR, 8u, 0, 0u },  /* id8  腿3 小腿 */
    { PCA2_ADDR, 0u, 0, 0u },  /* id9  腿4 髋   */
    { PCA2_ADDR, 1u, 0, 0u },  /* id10  腿4 大腿 */
    { PCA2_ADDR, 2u, 0, 0u },  /* id11  腿4 小腿 */
    { PCA2_ADDR, 3u, 0, 0u },  /* id12  腿5 髋   */
    { PCA2_ADDR, 4u, 0, 0u },  /* id13  腿5 大腿 */
    { PCA2_ADDR, 5u, 0, 0u },  /* id14  腿5 小腿 */
    { PCA2_ADDR, 6u, 0, 0u },  /* id15  腿6 髋   */
    { PCA2_ADDR, 7u, 0, 0u },  /* id16  腿6 大腿 */
    { PCA2_ADDR, 8u, 0, 0u },  /* id17  腿6 小腿 */
};

/* 映射表自检结果：给 main.c 的开机横幅用（0 = 没有冲突） */
uint8_t g_map_dup_n = 0u;
uint8_t g_map_dup_a = 0u;
uint8_t g_map_dup_b = 0u;

static uint8_t Servo_Map(uint8_t id, uint8_t *ch)
{
    if (id >= SERVO_NUM)
    {
        return 0;                                   /* 越界 */
    }

    *ch = s_port[id].ch;
    return s_port[id].addr;
}

/* ---------------------------------------------------------------------------
 * 换算：角度 → tick
 *
 *   0°   → SERVO_TICK_MIN (184, 898us)
 *   90°  → 约 307  (1498us)
 *   180° → SERVO_TICK_MAX (430, 2100us)
 *
 * 用定点整数算，避免浮点在中断上下文里慢；
 * 但本函数只在上层调用（非中断），浮点也安全，这里保留 float 入参方便调用方。
 * -------------------------------------------------------------------------*/
uint16_t Servo_DegToTick(float deg)
{
    int32_t t;

    if (deg < 0.0f)
    {
        deg = 0.0f;
    }
    if (deg > (float)SERVO_MAX_DEG)
    {
        deg = (float)SERVO_MAX_DEG;
    }

    /* ★ 分母 18000：184~430 这 246 tick 对应 180° 机械行程。
     *   旧版写的是 SERVO_MAX_DEG*100（=27000），那会让 180° 只到 348，
     *   和 DegToTickFor 的基准斜线对不上 —— 两条路算出两个结果，是个隐藏 bug。 */
    t = (int32_t)SERVO_TICK_MIN +
        ((int32_t)(deg * 100.0f + 0.5f) *
         (int32_t)(SERVO_TICK_MAX - SERVO_TICK_MIN)) / 18000;

    if (t < SERVO_TICK_MIN) t = SERVO_TICK_MIN;
    if (t > SERVO_TICK_MAX) t = SERVO_TICK_MAX;

    return (uint16_t)t;
}

/* ---------------------------------------------------------------------------
 * 原样写一条通道（不经映射表）—— 供通道扫描/接线反查用
 *
 *   Servo_SetTickNow() 要先去 s_port[] 查 id 对应哪条通道；映射表本身
 *   可能是错的，排查接线时不能信它。这个函数直接把脉宽打到指定
 *   (板, 通道) 上，是「让硬件说出真话」的唯一入口。
 * -------------------------------------------------------------------------*/
/* 供上层回读：问 id 号到底落在哪块板、哪条通道（不写任何东西） */
void Servo_GetPort(uint8_t id, uint8_t *addr, uint8_t *ch)
{
    if ((addr == NULL) || (ch == NULL) || (id >= SERVO_NUM)) { return; }
    *addr = s_port[id].addr;
    *ch   = s_port[id].ch;
}

void Servo_SetTickRaw(uint8_t pca_addr, uint8_t ch, uint16_t tick)
{
    uint8_t base;
    uint8_t buf[4];

    if ((pca_addr != PCA1_ADDR) && (pca_addr != PCA2_ADDR)) { return; }
    if (ch > 15u) { return; }

    if (tick < SERVO_CAL_TICK_MIN) tick = SERVO_CAL_TICK_MIN;
    if (tick > SERVO_CAL_TICK_MAX) tick = SERVO_CAL_TICK_MAX;

    base   = (uint8_t)(PCA_LED0_ON_L + 4u * ch);
    buf[0] = 0x00;                                  /* ON_L  */
    buf[1] = 0x00;                                  /* ON_H  */
    buf[2] = (uint8_t)(tick & 0xFFu);               /* OFF_L */
    buf[3] = (uint8_t)((tick >> 8) & 0x0Fu);        /* OFF_H */

    g_i2c_res = (uint8_t)HAL_I2C_Mem_Write(&hi2c1,
                                          (uint16_t)(pca_addr << 1),
                                          base,
                                          I2C_MEMADD_SIZE_8BIT,
                                          buf,
                                          4,
                                          100);
}

/* ---------------------------------------------------------------------------
 * 立即写一个 tick（不插值）
 * -------------------------------------------------------------------------*/
void Servo_SetTickNow(uint8_t id, uint16_t tick)
{
    uint8_t  ch;
    uint8_t  addr;
    uint8_t  base;
    uint8_t  buf[4];

    addr = Servo_Map(id, &ch);
    if (addr == 0)
    {
        return;
    }

    if (tick < SERVO_CAL_TICK_MIN) tick = SERVO_CAL_TICK_MIN;
    if (tick > SERVO_CAL_TICK_MAX) tick = SERVO_CAL_TICK_MAX;

    base    = (uint8_t)(PCA_LED0_ON_L + 4u * ch);
    buf[0]  = 0x00;                                 /* ON_L  */
    buf[1]  = 0x00;                                 /* ON_H  */
    buf[2]  = (uint8_t)(tick & 0xFFu);              /* OFF_L */
    buf[3]  = (uint8_t)((tick >> 8) & 0x0Fu);       /* OFF_H */

    g_i2c_res  = (uint8_t)HAL_I2C_Mem_Write(&hi2c1,
                                             (uint16_t)(addr << 1),
                                             base,
                                             I2C_MEMADD_SIZE_8BIT,
                                             buf,
                                             4,
                                             100);
    g_i2c_addr = addr;
    g_i2c_base = base;
    g_i2c_want = tick;
    g_i2c_id   = id;
    g_i2c_cur0 = (uint16_t)s_cur_tick[0];

    g_i2c_got  = tick;    /* 回读已验证过，正式版不再每次多一次 I2C */


    s_cur_tick[id] = tick;
}

/* ---------------------------------------------------------------------------
 * 立即写一个角度
 * -------------------------------------------------------------------------*/
/* current internal tick of one servo (diagnostic) */
uint16_t Servo_CurTick(uint8_t id)
{
    if (id >= SERVO_NUM) { return 0u; }
    return (uint16_t)s_cur_tick[id];
}

void Servo_SetDegNow(uint8_t id, float deg)
{
    Servo_SetTickNow(id, Servo_DegToTickFor(id, deg));
}

/* ---------------------------------------------------------------------------
 * ★ 逐舵机标定
 *
 *   一颗舵机记三个点：逻辑 0° 落在哪个 tick、90° 落在哪个、180° 落在哪个。
 *   换算时 0~90 在 (t0,t90) 之间线性插值，90~180 在 (t90,t180) 之间线性插值。
 *   不共用一个公式，是因为 MG996R 每颗的机械中位都不同（别人的表里零点
 *   从 301 到 316，差 15 tick ≈ 15°），共用一个公式会让部分舵机在滑块两头
 *   早早顶到机械限位 —— 表现就是「只有中间一段能拖」。
 * -------------------------------------------------------------------------*/
uint8_t g_cal_bad_n = 0u;               /* >0 = 有坏行（t0<t90<t180 不成立） */

#define CAL_FLASH_ADDR   0x080E0000u    /* sector 11，程序只占前面 40KB，安全 */
#define CAL_FLASH_MAGIC  0xCA12CA12u    /* v2 = 偏移模型；旧的三点表 magic 0xCA11CA11 一律不认 */

/* ---------------------------------------------------------------------------
 * ★ 核心换算：基准斜线 + 该颗的偏移 + 方向
 *
 *   基准斜线是全场唯一的一条：0°→184、90°→307、180°→430，
 *   180° 以上沿用同一斜率线性外推（270°→553）。六颗舵机拿到的都是这条线，
 *   所以行程比例天生一致 —— 这正是三点标定做不到的地方（那套能差 4.9 倍）。
 * -------------------------------------------------------------------------*/
uint16_t Servo_DegToTickFor(uint8_t id, float deg)
{
    int32_t base, out;

    if (deg < 0.0f)                 { deg = 0.0f; }
    if (deg > (float)SERVO_MAX_DEG) { deg = (float)SERVO_MAX_DEG; }

    if ((id < SERVO_NUM) && (s_port[id].dir != 0u))
    {
        deg = (float)SERVO_MAX_DEG - deg;
    }

    /* 分母是 18000 而不是 SERVO_MAX_DEG*100：
     * MG996R 的 184~430 这 246 tick 实测就对应 180° 机械行程，
     * 270° 那一段是同一斜率的线性外推。 */
    base = (int32_t)SERVO_TICK_MIN +
           ((int32_t)(deg * 100.0f + 0.5f) *
            (int32_t)(SERVO_TICK_MAX - SERVO_TICK_MIN)) / 18000;

    if (id < SERVO_NUM) { base += (int32_t)s_port[id].off; }

    out = base;
    if (out < (int32_t)SERVO_CAL_TICK_MIN) { out = (int32_t)SERVO_CAL_TICK_MIN; }
    if (out > (int32_t)SERVO_CAL_TICK_MAX) { out = (int32_t)SERVO_CAL_TICK_MAX; }

    return (uint16_t)out;
}

/* 偏移越界检查：正常恒 0，只在打印里出现，不拦输出 */
static void Cal_Check(void)
{
    uint8_t i;

    g_cal_bad_n = 0u;
    for (i = 0u; i < SERVO_NUM; i++)
    {
        if ((s_port[i].off < -(int16_t)SERVO_CAL_OFF_MAX) ||
            (s_port[i].off >  (int16_t)SERVO_CAL_OFF_MAX))
        {
            g_cal_bad_n++;
        }
    }
}

void Servo_CalResetAll(void)
{
    uint8_t i;

    for (i = 0u; i < SERVO_NUM; i++)
    {
        s_port[i].off = 0;
        s_port[i].dir = 0u;
    }
    Cal_Check();
}

/* 偏移微调：改的是 off，不是当前 tick。
 * 标定永远在「逻辑 90°」这个姿态上做（和 rookidroid 一样），
 * 所以改完立刻按 90° 重算输出 —— 看到的就是这条腿被挪了多少。 */
void Servo_CalNudge(uint8_t id, int16_t delta)
{
    if (id >= SERVO_NUM) { return; }
    Servo_CalSetOffset(id, (int16_t)(s_port[id].off + delta));
}

void Servo_CalSetOffset(uint8_t id, int16_t off)
{
    if (id >= SERVO_NUM) { return; }

    if (off < -(int16_t)SERVO_CAL_OFF_MAX) { off = -(int16_t)SERVO_CAL_OFF_MAX; }
    if (off >  (int16_t)SERVO_CAL_OFF_MAX) { off =  (int16_t)SERVO_CAL_OFF_MAX; }

    s_port[id].off = off;
    Cal_Check();

    /* 立刻按基准姿态（90°）输出，标定时手不用来回拖滑块 */
    Servo_SetDegNow(id, 90.0f);
}

void Servo_CalSetDir(uint8_t id, uint8_t dir)
{
    if (id >= SERVO_NUM) { return; }
    s_port[id].dir = (dir != 0u) ? 1u : 0u;
    Servo_SetDegNow(id, 90.0f);
}

/* 18 颗一起摆到标定姿态（逻辑 90°）。分 3 批，批间停 150ms 让电源缓过来 */
void Servo_CalPose(void)
{
    uint8_t i;

    for (i = 0u; i < SERVO_NUM; i++)
    {
        Servo_SetDegNow(i, 90.0f);
        if ((i == 5u) || (i == 11u)) { HAL_Delay(150u); }
    }
}

/* ══════════════════════════════════════════════════════════════════
 *  站姿表（2026-11-28）
 *
 *  为什么要有这张表：站立位原来是 IK 用 leg_cfg 里的 X0/Y0 算的，
 *  那套几何是抄来的（腿1/3/4/6 = 18/18，腿2/5 = 0/25.5），跟实机装配对不上 ——
 *  腿2 的小腿 IK 给 117°，腿1 只有 87°，差 30°，一站起来就歪。
 *
 *  改法：不再让 IK 决定站姿。把「人摆好那一次」的 18 个角度记下来存 Flash，
 *  以后 GaitPose(STAND) 直接用表里的角度，一条腿歪就单独调那一条。
 *  走路时的中立位仍走 IK，等站姿定下来再回来校 X0/Y0。
 *
 *  Flash 布局（sector 11，标定区之后 0x800 起，互不干扰）：
 *      w[0]      MAGIC
 *      w[1..9]   每 word 两颗：低 16 = deg×10，高 16 = 下一颗 deg×10
 *  注意：擦除是整个 sector，所以存站姿时必须把标定一起重写回去，
 *  否则 18 路标定会被一起抹掉。
 * ══════════════════════════════════════════════════════════════════ */
#define STAND_FLASH_ADDR   (CAL_FLASH_ADDR + 0x800u)
#define STAND_FLASH_MAGIC  0x57A0D123u

static uint16_t s_stand10[SERVO_NUM];   /* 站姿角 ×10，0.1° 精度 */
static uint8_t  s_stand_ok = 0u;        /* 1 = 表有效（Flash 读到过或刚存过） */

static uint8_t sector11_erase(void)
{
    FLASH_EraseInitTypeDef er;
    uint32_t secerr = 0u;

    er.TypeErase    = FLASH_TYPEERASE_SECTORS;
    er.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    er.Sector       = FLASH_SECTOR_11;
    er.NbSectors    = 1u;

    __disable_irq();
    if (HAL_FLASHEx_Erase(&er, &secerr) != HAL_OK)
    {
        __enable_irq();
        return 1u;
    }
    __enable_irq();
    return 0u;
}

/* 不擦除，只把标定表写回去（给「存站姿」用，标题定不能丢） */
static uint8_t cal_prog(uint32_t addr)
{
    uint32_t w, lo, d, chk;
    uint8_t  i;

    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, CAL_FLASH_MAGIC) != HAL_OK) { return 1u; }
    addr += 4u;
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, (uint32_t)SERVO_NUM) != HAL_OK) { return 2u; }
    addr += 4u;

    for (i = 0u; i < SERVO_NUM; i++)
    {
        lo  = (uint32_t)(uint16_t)s_port[i].off;
        d   = (uint32_t)(s_port[i].dir & 0x1u);
        chk = ((lo & 0xFFu) ^ ((lo >> 8) & 0xFFu) ^ d) & 0xFFu;
        w   = lo | (d << 16) | (chk << 24);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, w) != HAL_OK) { return 3u; }
        addr += 4u;
    }
    return 0u;
}

static uint8_t stand_prog(uint32_t addr)
{
    uint32_t w;
    uint8_t  i;

    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, STAND_FLASH_MAGIC) != HAL_OK) { return 1u; }
    addr += 4u;

    for (i = 0u; i < SERVO_NUM; i += 2u)
    {
        w = (uint32_t)s_stand10[i] | ((uint32_t)s_stand10[i + 1u] << 16);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, w) != HAL_OK) { return 2u; }
        addr += 4u;
    }
    return 0u;
}

uint8_t Stand_Ready(void)
{
    return s_stand_ok;
}

float Stand_Deg(uint8_t id)
{
    if (id >= SERVO_NUM) { return 90.0f; }
    return (float)s_stand10[id] / 10.0f;
}

/* 上电读一次：没存过 / 存坏了都返回 0，让调用方回落到 IK */
uint8_t Stand_Load(void)
{
    const uint32_t *p = (const uint32_t *)STAND_FLASH_ADDR;
    uint32_t w;
    uint8_t  i;

    s_stand_ok = 0u;

    if (p[0] != STAND_FLASH_MAGIC) { return 0u; }

    for (i = 0u; i < SERVO_NUM; i += 2u)
    {
        w = p[1u + (i >> 1)];
        s_stand10[i]           = (uint16_t)(w & 0xFFFFu);
        s_stand10[i + 1u]      = (uint16_t)(w >> 16);
    }

    for (i = 0u; i < SERVO_NUM; i++)
    {
        if (s_stand10[i] > 2700u) { return 0u; }   /* 有一颗越界：整张表不认 */
    }

    s_stand_ok = 1u;
    return 1u;
}

/* tick 反查角度：DegToTickFor 单调，二分 0.1° 足够准，比推公式稳 */
static uint16_t tick_to_deg10(uint8_t id, uint16_t t)
{
    uint16_t lo = 0u;
    uint16_t hi = 2700u;
    uint16_t mid;

    while (lo < hi)
    {
        mid = (uint16_t)((lo + hi) >> 1u);
        if (Servo_DegToTickFor(id, (float)mid / 10.0f) < t) { lo = (uint16_t)(mid + 1u); }
        else { hi = mid; }
    }
    return lo;
}

/* 把当前 18 路位置记成站姿并写 Flash。0 = 成功 */
uint8_t Stand_SaveFromNow(void)
{
    uint8_t  i;
    uint8_t  r;
    uint16_t t;

    for (i = 0u; i < SERVO_NUM; i++)
    {
        t = Servo_CurTick(i);
        if (t >= 4096u) { s_stand10[i] = 900u; }        /* 这颗从没写过：按 90° 记 */
        else            { s_stand10[i] = tick_to_deg10(i, t); }
    }

    HAL_FLASH_Unlock();
    r = sector11_erase();
    if (r == 0u) { r = cal_prog(CAL_FLASH_ADDR); }       /* ★ 标定必须先写回去 */
    if (r == 0u) { r = stand_prog(STAND_FLASH_ADDR); }
    HAL_FLASH_Lock();

    if (r != 0u) { return r; }

    return (Stand_Load() != 0u) ? 0u : 6u;              /* 读回核一遍 */
}

/* 清掉站姿表（回到 IK）—— 只清 RAM，Flash 里的等下次存时覆盖 */
void Stand_Clear(void)
{
    s_stand_ok = 0u;
}

uint8_t Servo_CalGet(uint8_t id, int16_t *off, uint8_t *dir)
{
    if ((id >= SERVO_NUM) || (off == NULL) || (dir == NULL))
    {
        return 0u;
    }
    *off = s_port[id].off;
    *dir = s_port[id].dir;
    return 1u;
}

/* 存到 Flash：擦 sector 11 再按 word 写。返回 0 = 成功
 * 一条记录一个 word：
 *     bit[15:0]  offset（int16 补码）
 *     bit[16]    dir
 *     bit[23:24] 校验（offset 两字节与 dir 异或）
 * 布局：w[0]=MAGIC  w[1]=SERVO_NUM  w[2+i]=第 i 颗
 */
uint8_t Servo_CalSave(void)
{
    FLASH_EraseInitTypeDef er;
    uint32_t secerr = 0u;
    uint32_t addr;
    uint32_t w, lo, d, chk;
    uint8_t  i;

    HAL_FLASH_Unlock();

    er.TypeErase    = FLASH_TYPEERASE_SECTORS;
    er.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    er.Sector       = FLASH_SECTOR_11;
    er.NbSectors    = 1u;

    __disable_irq();
    if (HAL_FLASHEx_Erase(&er, &secerr) != HAL_OK)
    {
        __enable_irq();
        HAL_FLASH_Lock();
        return 1u;
    }
    __enable_irq();

    addr = CAL_FLASH_ADDR;

    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, CAL_FLASH_MAGIC) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return 2u;
    }
    addr += 4u;
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, (uint32_t)SERVO_NUM) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return 3u;
    }
    addr += 4u;

    for (i = 0u; i < SERVO_NUM; i++)
    {
        lo  = (uint32_t)(uint16_t)s_port[i].off;
        d   = (uint32_t)(s_port[i].dir & 0x1u);
        chk = ((lo & 0xFFu) ^ ((lo >> 8) & 0xFFu) ^ d) & 0xFFu;
        w   = lo | (d << 16) | (chk << 24);

        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, w) != HAL_OK)
        {
            HAL_FLASH_Lock();
            return 4u;
        }
        addr += 4u;
    }

    HAL_FLASH_Lock();

    /* 写完读回来核一遍，不核不算成功 */
    return (Servo_CalLoad() != 0u) ? 0u : 6u;
}

/* 从 Flash 读标定。1 = 读到了且合法，0 = 没有/坏了/是旧格式 */
uint8_t Servo_CalLoad(void)
{
    const uint32_t *p = (const uint32_t *)CAL_FLASH_ADDR;
    uint32_t w, lo, d, chk;
    int16_t  off[SERVO_NUM];
    uint8_t  dir[SERVO_NUM];
    uint8_t  i;

    if ((p[0] != CAL_FLASH_MAGIC) || (p[1] != (uint32_t)SERVO_NUM))
    {
        return 0u;                      /* 空片或旧的三点表：一律不认 */
    }

    /* 先全部校验到临时数组，有一颗不对就整体不认 —— 不让半张表生效 */
    for (i = 0u; i < SERVO_NUM; i++)
    {
        w   = p[2u + i];
        lo  =  w        & 0xFFFFu;
        d   = (w >> 16) & 0x1u;
        chk = (w >> 24) & 0xFFu;

        if (chk != (((lo & 0xFFu) ^ ((lo >> 8) & 0xFFu) ^ d) & 0xFFu)) { return 0u; }

        off[i] = (int16_t)lo;
        if ((off[i] < -(int16_t)SERVO_CAL_OFF_MAX) ||
            (off[i] >  (int16_t)SERVO_CAL_OFF_MAX)) { return 0u; }

        dir[i] = (uint8_t)d;
    }

    for (i = 0u; i < SERVO_NUM; i++)
    {
        s_port[i].off = off[i];
        s_port[i].dir = dir[i];
    }

    Cal_Check();
    return 1u;
}

/* ---------------------------------------------------------------------------
 * 初始化
 * -------------------------------------------------------------------------*/
void Servo_Init(void)
{
    uint8_t i;

    /* ★ 先装标定表：默认三点，再用 Flash 里存的覆盖（有就覆盖，没有就用默认） */
    Servo_CalResetAll();
    (void)Servo_CalLoad();

    PCA_InitOne(PCA1_ADDR);
    PCA_InitOne(PCA2_ADDR);

    /* ★ 映射表自检：两个舵机抢同一条 (板, 通道) 时报出来。
     *   这个 bug 的表现特别阴：拖一条腿，另一条腿跟着动，而寄存器回读全对，
     *   会让人一路怀疑硬件。开机就查。 */
    {
        uint8_t a, b;
        for (a = 0u; a < SERVO_NUM; a++)
        {
            for (b = (uint8_t)(a + 1u); b < SERVO_NUM; b++)
            {
                if ((s_port[a].addr == s_port[b].addr) && (s_port[a].ch == s_port[b].ch))
                {
                    if (g_map_dup_n == 0u) { g_map_dup_a = a; g_map_dup_b = b; }
                    g_map_dup_n++;
                }
            }
        }
    }

    for (i = 0; i < SERVO_NUM; i++)
    {
        s_cur_tick[i] = Servo_DegToTickFor(i, (float)SERVO_MAX_DEG / 2.0f);
    }

    s_ready = 0;                                    /* 等第一次实际写入 */
}

/* ---------------------------------------------------------------------------
 * 18 路全部回中位，立即生效
 * -------------------------------------------------------------------------*/
void Servo_AllCenter(void)
{
    uint8_t i;

    for (i = 0; i < SERVO_NUM; i++)
    {
        Servo_SetDegNow(i, (float)SERVO_MAX_DEG / 2.0f);
    }

    s_ready = 1;
}

/* ---------------------------------------------------------------------------
 * ★ 批量同步：n 个舵机同时插值到各自目标角度
 *
 * 这是整个替换的核心。对应原来的：
 *     GaitSend(list, n, ms)  →  "{#000P1500T0080!#001P1600T0080!...}"
 * 舵机板收到后 n 个舵机同步在 ms 内到位。
 *
 * 本实现：
 *   1. 记录每个舵机的起始 tick（不是每步都读 s_cur_tick，否则插值起点会漂）
 *   2. 按 SERVO_STEP_MS 分 steps 步
 *   3. 第 s 步的输出 = start + (target - start) * s / steps
 *   4. 每步之间延时 SERVO_STEP_MS
 *
 * 阻塞时长 ≈ ms，期间不让出 CPU。
 * 如果跑在 FreeRTOS 任务里，建议把 HAL_Delay 换成 osDelay（见 README）。
 * -------------------------------------------------------------------------*/
void Servo_SyncDeg(const uint8_t *id,
                   const float   *deg,
                   uint8_t        n,
                   uint16_t       ms)
{
    uint16_t tgt[SERVO_NUM];        /* 目标 tick */
    uint16_t start[SERVO_NUM];      /* 起始 tick */
    uint8_t  wid[SERVO_NUM];        /* 过滤后的合法 id，必须活到函数结束 */
    uint8_t  i;
    uint8_t  m;
    uint16_t s;
    uint16_t steps;

    g_sync_in++;

    if ((id == 0) || (deg == 0) || (n == 0u))
    {
        return;
    }

    if (n > SERVO_NUM)
    {
        n = SERVO_NUM;
    }

    /* 上电静默：还没收到过任何指令，一个脉冲都不发。
       舵机保持松开，机器人维持机械原状，等第一条指令再接管。 */
    if (s_armed == 0u)
    {
        g_sync_noarm++;
        return;
    }

    /* ---- 编号越界剔除 + 就地算目标 tick（2026-11-24 修悬空指针）----
     *
     * 旧写法：在 {} 块里定义 uid[]/udeg[]，把 id/deg 指过去，块一结束
     * 数组就销毁，id/deg 成了悬空指针。往后 Servo_SetTickNow(id[i]) 读到的是
     * 栈上的垃圾值 -> id 越界 -> Servo_Map 返回 0 -> 静默丢弃，一个 PWM 都不写。
     * 症状就是"第一次能写、之后所有插值全部点了没反应"。
     *
     * 现在过滤结果放进本函数自己的数组，并且顺手把目标 tick 算好，
     * 全程不再保留任何指向临时内存的指针。 */
    m = 0u;
    for (i = 0; i < n; i++)
    {
        if (id[i] >= SERVO_NUM)
        {
            continue;
        }
        wid[m] = id[i];
        tgt[m] = Servo_DegToTickFor(id[i], deg[i]);
        m++;
    }

    if (m == 0u)
    {
        return;
    }

    n = m;
    g_sync_ready = s_ready;
    g_sync_tgt   = tgt[0];

    /* 1) 首次调用：位置未知，直接跳过去。
          如果这时做插值，会从 s_cur_tick 的初始中位值慢慢爬，
          上电瞬间看起来像"腿在抽搐"。 */
    if (s_ready == 0u)
    {
        g_sync_jan++;
        for (i = 0; i < n; i++)
        {
            Servo_SetTickNow(wid[i], tgt[i]);
        }
        s_ready = 1u;
        return;
    }

    /* ★ ms == 0：调试用「直接到位」—— 不插值、不 HAL_Delay、不占用主循环。
     *   调试台滑块需要跟手。原来每条命令阻塞 250ms，阻塞期间主循环拿不到新
     *   命令，而 dbg_cmd/dbg_servo/dbg_angle 只有一组槽位 -> 拖动时前 9 条
     *   被后 1 条覆盖丢弃，手感就是「拖完了过一会才动」。
     *   步态仍旧传 110ms 走插值，这条快路只影响调试模式。 */
    if (ms == 0u)
    {
        for (i = 0; i < n; i++)
        {
            Servo_SetTickNow(wid[i], tgt[i]);
            g_sync_wr++;
        }
        return;
    }

    /* 2) 记录起点（必须在循环外，否则每步都用被覆盖过的值，插值会漂） */
    for (i = 0; i < n; i++)
    {
        start[i] = s_cur_tick[wid[i]];
    }

    /* 3) 分步插值 */
    if (ms < SERVO_MIN_MS)
    {
        ms = SERVO_MIN_MS;
    }

    steps = (uint16_t)(ms / SERVO_STEP_MS);
    if (steps == 0u)
    {
        steps = 1u;
    }
    g_sync_steps = steps;

    for (s = 1u; s <= steps; s++)
    {
        /* 急停：中断里置位就立刻退，停在当前位置，不再往下走 */
        if (g_servo_abort != 0u)
        {
            g_servo_abort = 0u;
            g_sync_abrt++;
            return;
        }

        for (i = 0; i < n; i++)
        {
            int32_t a = (int32_t)start[i];
            int32_t b = (int32_t)tgt[i];
            int32_t v;

            if (a == b)
            {
                continue;                   /* 这个关节不用动，省 I2C */
            }

            /* v = a + (b - a) * s / steps，全程整数，无浮点 */
            v = a + ((b - a) * (int32_t)s) / (int32_t)steps;

            Servo_SetTickNow(wid[i], (uint16_t)v);
            g_sync_wr++;
        }

        if (s < steps)
        {
            HAL_Delay(SERVO_STEP_MS);
        }
    }

    /* 4) 收尾：确保落在精确目标值上（整数运算可能有 1 tick 余量） */
    for (i = 0; i < n; i++)
    {
        if (s_cur_tick[wid[i]] != tgt[i])
        {
            Servo_SetTickNow(wid[i], tgt[i]);
        }
    }
}

/* ---------------------------------------------------------------------------
 * 单舵机：ms 毫秒内转到 deg
 * -------------------------------------------------------------------------*/
void Servo_MoveDeg(uint8_t id, float deg, uint16_t ms)
{
    Servo_SyncDeg(&id, &deg, 1u, ms);
}
