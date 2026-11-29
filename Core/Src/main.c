/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"


/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "leg_pca.h"    /* 18 路舵机驱动（2 x PCA9685，0x40 + 0x41） */
#include "leg_gait.h"   /* 三角步态（已内含 leg_angle.h / PID.h / balance.h / odom.h） */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ============================================================================
 * PCA_SELFTEST —— 上电跑不跑第 5 关的扫角自检
 *
 *   0 = 直接起步态（装 18 个舵机、腿已装配时必须为 0）
 *   1 = 先跑扫角自检（只装 1~2 个舵机、裸机调试时用）
 *
 * 为什么装腿后必须为 0：
 *   自检会把 16 个通道同时拉到 0° 和 180° 的机械极限，
 *   腿顶死 -> 堵转 2.5A x 9 -> 电源塌陷 + 齿轮崩。
 * ==========================================================================*/
#define PCA_SELFTEST   0

/* 默认步幅（cm）。手柄没接时的兜底值。负值 = 后退 */
#define GAIT_V_DEFAULT   12.0f

/* 手柄推满时的步幅上限（cm）。先小一点，走稳了再放大 */
#define GAIT_V_MAX       20.0f
#define GAIT_TURN_MAX    10.0f

/* 手柄链路超时（ms）。超过这个时间没收到新包 -> 立刻站住 */
#define PAD_TIMEOUT_MS   500u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
/* 步态工作区：必须 18 个元素（gait_init 只用前 9 个，leg_gait 要用满 18 个） */
static GaitServo gait_list[SERVO_NUM];

/* 当前模式 / 期望模式。leg_gait 只在 k==2 和 k==6 两个安全帧才切换 */
static volatile uint8_t mode_now  = STAND;
static volatile uint8_t mode_want = STAND;

/* 统计：跑了多少个步态周期，串口打出来看它有没有在转 */
static uint32_t gait_cycles = 0;

/* ---- 手柄链路（串口 16 字节包）---- */
#define PAD_PKT_SIZE   16u

/* 启动进度打印：卡在哪一步一眼看出来 */
#define TRACE(s)  do { const char _m[] = s; \
                       HAL_UART_Transmit(&huart2, (uint8_t *)_m, sizeof(_m) - 1, 500); } while (0)

static uint8_t  rx_byte;                    /* HAL_UART_Receive_IT 落地的字节 */
static uint8_t  rx_buf[PAD_PKT_SIZE];
static uint8_t  rx_len;

static volatile float    pad_nx, pad_nw;    /* 归一化 -1..1：前后 / 转向 */
static volatile float    pad_ny, pad_bh;    /* ★ 2026-11-28：横移 / 机身升降 */
static volatile float    pad_spd;           /* 0..1 速度系数 */
static volatile uint8_t  pad_stop;          /* 1 = 手柄按了急停（A） */
static volatile uint8_t  pad_stand;         /* 1 = 手柄按了站立撑起（X） */

/* 摇杆死区。XInput 的摇杆归中时不是精确 0，实测能漂 ±300~±1500，
 * 对应归一化 ±0.01~±0.05。没有死区的话：
 *   gait_v = pad_nx * 20 * spd 永远不等于 0.0f
 *   -> leg_gait 里 (gait_v == 0.0f) 判不出来 -> gait_hold 永远不清零
 *   -> 上电后六条腿一直原地迈步，看着像"失控"。
 * 0.08 对应 raw ±2600，推杆过一半才有输出，手感也不钝。 */
#define PAD_DEADZONE   0.08f
#define PAD_DZ(x)      (((x) > -PAD_DEADZONE && (x) < PAD_DEADZONE) ? 0.0f : (x))
static volatile uint32_t pad_tick;          /* 最后一次收到好包的时刻 */
static volatile uint8_t  pad_link;          /* 1 = 链路正常 */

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

static volatile uint8_t  dbg_mode;          /* 1 = 调试模式，步态完全停掉 */
static volatile uint8_t  dbg_hold;          /* 1 = 急停锁定，一根线都不动 */
static volatile uint32_t dbg_hold_tick;     /* ★ 最后一次急停的时刻（判断静默窗） */
static volatile uint8_t  dbg_cmd;           /* 待执行的命令 */
static volatile uint8_t  dbg_servo;         /* 0~17 */
static volatile uint16_t dbg_angle;         /* 0~270（3 屋坐机范围）*/
static volatile uint8_t  dbg_dirty;         /* 1 = 有新命令待执行 */
static volatile uint32_t dbg_tick;          /* 最后一次收到调试包的时刻 */
static volatile uint8_t  dbg_last_srv;      /* 最近一次动过的舵机（打印用） */
static volatile uint16_t dbg_last_ang;      /* 最近一次写过的角度（打印用） */

static uint8_t  rx_target;                  /* 本包应凑满的长度（16 或 8） */
static volatile uint8_t  hb_req    = 0u;    /* 收到 0x08 -> 主循环回一句 [HB] */
static volatile uint32_t g_uart_err = 0u;   /* UART 出错次数：排查时看它有没有在涨 */
/* ★ 丢命令计数：一条命令还没被主循环执行，下一条就把它覆盖了。
 *   「有时候不动 / 有时候延时动」的量化指标，`[ONE]` 行里的 ovf=N。 */
static volatile uint32_t g_dbg_over = 0u;

/* ★ 命令队列：单槽会被后一条覆盖，「有时候不动」的根因。16 深度吸收拖动突发。 */
#define DBG_Q_N 16u
typedef struct { uint8_t cmd, servo; uint16_t angle; } DbgJob;  /* angle 16 位０~270 */
static DbgJob g_q[DBG_Q_N];
static volatile uint8_t g_q_wr = 0u, g_q_rd = 0u;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ===========================================================================
 * 故障现场抓取（HardFault / MemManage / BusFault / UsageFault / NMI）
 * ---------------------------------------------------------------------------
 * 为什么要有这段：这些异常一崩，固件原来的处理是 while(1) 死循环 ——
 * CPU 卡住、主循环不跑、串口一个字不吐，从外面看就是「板子还通电但什么都不做」，
 * 只能靠复位救活。没有现场就查不出崩在哪，只能猜（比如猜是栈溢出）。
 *
 * 做法：
 *   1. 全程寄存器轮询 USART2，不用 HAL、不用 snprintf
 *      —— 故障态下 HAL 和 printf 都可能再崩一次，把现场二次破坏掉
 *   2. 异常发生时 CPU 会自动把 r0~r3/r12/lr/pc/xpsr 压到 MSP 上，
 *      但本函数自己的栈帧已经把 MSP 压下去了，所以从 MSP 往上扫 64 字节，
 *      用「pc 落在 flash 里 + xpsr 的 T 位为 1」这一对特征把栈帧认出来
 *   3. 顺手把 CFSR/HFSR/MMFAR/BFAR 打出来，这几组寄存器直接说明故障类型
 *
 * 输出形如：
 *   !!FAULT pc=0x08001A2E lr=0x08001B01 psr=0x61000000
 *   !!FAULT r0=.. r1=.. r2=.. r3=.. r12=..
 *   !!FAULT cfsr=0x00008200 hfsr=0x40000000 mmar=.. bfar=..
 * =========================================================================*/
static void Fault_PutChar(char c)
{
    uint32_t guard = 300000u;
    while (((USART2->SR & USART_SR_TXE) == 0u) && (guard != 0u))
    {
        guard--;
    }
    USART2->DR = (uint8_t)c;
}

static void Fault_Puts(const char *s)
{
    while (*s != '\0')
    {
        Fault_PutChar(*s);
        s++;
    }
}

static void Fault_Hex(uint32_t v)
{
    char     b[11];
    uint32_t i, nib;

    b[0] = '0';
    b[1] = 'x';
    for (i = 0u; i < 8u; i++)
    {
        nib = (v >> ((7u - i) * 4u)) & 0x0Fu;
        b[2u + i] = (char)((nib < 10u) ? ('0' + (char)nib) : ('A' + (char)(nib - 10u)));
    }
    b[10] = '\0';
    Fault_Puts(b);
}

void Fault_Report(uint32_t msp_v, uint32_t psp_v, uint32_t exc_lr)
{
    uint32_t *fr = 0;
    uint32_t  base;
    uint32_t  off;

    base = ((exc_lr & 0x4u) != 0u) ? psp_v : msp_v;      /* 用的哪个栈 */

    for (off = 0u; off <= 64u; off += 4u)                 /* 往上找被压的栈帧 */
    {
        uint32_t *f  = (uint32_t *)(base + off);
        uint32_t  pc = f[6];
        uint32_t  ps = f[7];

        if ((pc >= 0x08000000u) && (pc < 0x08100000u) && ((ps & 0x01000000u) != 0u))
        {
            fr = f;
            break;
        }
    }

    Fault_Puts("\r\n!!FAULT ");
    if (fr != 0)
    {
        Fault_Puts("pc=");   Fault_Hex(fr[6]);
        Fault_Puts(" lr=");  Fault_Hex(fr[5]);
        Fault_Puts(" psr="); Fault_Hex(fr[7]);
        Fault_Puts("\r\n!!FAULT r0=");  Fault_Hex(fr[0]);
        Fault_Puts(" r1=");             Fault_Hex(fr[1]);
        Fault_Puts(" r2=");             Fault_Hex(fr[2]);
        Fault_Puts(" r3=");             Fault_Hex(fr[3]);
        Fault_Puts(" r12=");            Fault_Hex(fr[4]);
    }
    else
    {
        Fault_Puts("frame not found msp="); Fault_Hex(msp_v);
        Fault_Puts(" psp=");                Fault_Hex(psp_v);
    }

    Fault_Puts("\r\n!!FAULT cfsr="); Fault_Hex(*(volatile uint32_t *)0xE000ED28u);
    Fault_Puts(" hfsr=");            Fault_Hex(*(volatile uint32_t *)0xE000ED2Cu);
    Fault_Puts(" mmar=");            Fault_Hex(*(volatile uint32_t *)0xE000ED34u);
    Fault_Puts(" bfar=");            Fault_Hex(*(volatile uint32_t *)0xE000ED38u);
    Fault_Puts("\r\n");
}

/* 下面这一段是第 5 关扫角时手抄的精简版 PCA 驱动，
 * 功能和 leg_pca.c（339 行完整版）重复。
 * 用 PCA_SELFTEST 包起来：值为 0 时整段不编译，
 * 避免「两份驱动都活着、分不清哪份在跑」。
 * 以后确认不再需要扫角自检，整段可以删掉。 */
#if PCA_SELFTEST
/* ================= PCA9685 驱动（文档 03_1 纯净版） ================= */
#define PCA_ADDR      0x40
#define PCA_MODE1     0x00
#define PCA_PRESCALE  0xFE
#define PCA_LED0_ON_L 0x06

static void PCA_Write(uint8_t reg, uint8_t val)
{
    HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(PCA_ADDR << 1), reg,
                      I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

static void PCA_Init(void)
{
    PCA_Write(PCA_MODE1, 0x10);      /* 进 SLEEP */
    HAL_Delay(1);                     /* 等振荡器停（手册要 >=500us） */
    PCA_Write(PCA_PRESCALE, 121);     /* 50Hz */
    HAL_Delay(1);
    PCA_Write(PCA_MODE1, 0x20);       /* 唤醒 + AI */
    HAL_Delay(5);                     /* 等振荡器起振 */

    /* ★ 关键：从 SLEEP 唤醒后 PWM 不会自动恢复输出，
       MODE1 的 RESTART 位（bit7）会被置 1，所有通道保持静默。
       必须写 1 清它：0x20(AI) | 0x80(RESTART) = 0xA0。
       这是"寄存器全对但舵机不动"的唯一原因。 */
    PCA_Write(PCA_MODE1, 0xA0);
    HAL_Delay(1);
}

static void PCA_SetAngle(uint8_t ch, uint8_t deg)
{
    /* ★ 安全范围 900~2100us，不是教科书上的 500~2500us。
       原因：MG996R 实际机械行程普遍小于标称 180°，给 610us 或 2400us
       会让它顶到限位还在出力 → 堵转 → 线圈发烫 → 烧毁。
       900us = tick 184，2100us = tick 430，1500us(中位) = tick 307。 */
    uint16_t tick = (uint16_t)(184 + (uint32_t)deg * (430 - 184) / 180);
    uint8_t base = PCA_LED0_ON_L + 4 * ch;
    uint8_t buf[4];
    buf[0] = 0;
    buf[1] = 0;
    buf[2] = (uint8_t)(tick & 0xFF);
    buf[3] = (uint8_t)(tick >> 8);
    HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(PCA_ADDR << 1), base,
                      I2C_MEMADD_SIZE_8BIT, buf, 4, 100);
}

static uint8_t PCA_Read(uint8_t reg, HAL_StatusTypeDef *st)
{
    uint8_t v = 0xFF;
    *st = HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(PCA_ADDR << 1), reg,
                           I2C_MEMADD_SIZE_8BIT, &v, 1, 100);
    return v;
}

static void UART_Printf_Byte(const char *label, uint8_t v)
{
    char b[64];
    int n = 0;
    while (*label) b[n++] = *label++;
    b[n++] = '0';
    b[n++] = 'x';
    b[n++] = "0123456789ABCDEF"[(v >> 4) & 0x0F];
    b[n++] = "0123456789ABCDEF"[v & 0x0F];
    b[n++] = '\r';
    b[n++] = '\n';
    HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 500);
}
/* ============== 驱动结束 ============== */
#endif /* PCA_SELFTEST */

/* ============================================================================
 * I2C 总线扫描 —— 上电把 0x40~0x47 挨个问一遍，谁应答就打印谁
 *
 * 用途：接第二块 PCA9685 时，一眼看出 0x41 到底通没通。
 *   只打印 FOUND 0x40        -> 第二块没接好 / A0 没短接
 *   FOUND 0x40 + FOUND 0x41  -> 两块都在线
 *   NO DEVICE                -> 第一块也掉了，先查 PB6/PB7
 * ==========================================================================*/
static void I2C_ScanPrint(void)
{
    uint8_t addr;
    uint8_t found = 0u;
    const char hex[] = "0123456789ABCDEF";
    char line[40];

    {
        const char hdr[] = "\r\n=== I2C1 SCAN 0x40-0x47 ===\r\n";
        HAL_UART_Transmit(&huart2, (uint8_t *)hdr, sizeof(hdr) - 1u, 500);
    }

    for (addr = 0x40u; addr <= 0x47u; addr++)
    {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)((uint16_t)addr << 1), 3u, 20u) == HAL_OK)
        {
            uint8_t n = 0u;
            line[n++] = 'F'; line[n++] = 'O'; line[n++] = 'U'; line[n++] = 'N';
            line[n++] = 'D'; line[n++] = ' ';
            line[n++] = '0'; line[n++] = 'x';
            line[n++] = hex[(addr >> 4) & 0x0Fu];
            line[n++] = hex[addr & 0x0Fu];
            line[n++] = '\r'; line[n++] = '\n';
            HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)n, 200);
            found++;
        }
    }

    if (found == 0u)
    {
        const char none[] = "NO DEVICE on 0x40-0x47\r\n";
        HAL_UART_Transmit(&huart2, (uint8_t *)none, sizeof(none) - 1u, 500);
    }
    else
    {
        const char ok[] = "SCAN PASSED\r\n";
        HAL_UART_Transmit(&huart2, (uint8_t *)ok, sizeof(ok) - 1u, 500);

        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(0x41u << 1), 3u, 20u) != HAL_OK)
        {
            const char warn[] = "WARN: 0x41 not found -> 2nd PCA9685 missing or A0 not bridged\r\n";
            HAL_UART_Transmit(&huart2, (uint8_t *)warn, sizeof(warn) - 1u, 500);
        }
    }
}


/* ============================================================================
 * 手柄链路：串口收 16 字节包 -> 校验 -> 写控制量
 *
 * 协议（PC 端 bridge/protocol.py 定义，小端序，50Hz）：
 *   偏移  长度  内容
 *    0     2    magic   'H' 'X'
 *    2     1    version 0x01
 *    3     1    seq     0..255 循环
 *    4     1    flags   bit0=STOP  bit1=GAIT  bit2=HOME
 *    5     2    vx      int16  前后  -32767..32767
 *    7     2    vy      int16  左右（本固件未用）
 *    9     2    omega   int16  转向  -32767..32767
 *   11     2    body    int16  身体高度（本固件未用）
 *   13     1    speed   0..255
 *   14     1    gait    0=三角 1=波纹
 *   15     1    checksum = 前 15 字节按字节异或
 *
 * 为什么用状态机而不是直接收满 16 字节：
 *   串口是字节流，中途插上线/掉一帧会导致错位。
 *   按 'H''X' 重新对齐，坏包丢掉、下一包自动接上。
 * ==========================================================================*/
static void Pad_FeedByte(uint8_t b)
{
    uint8_t i, chk;
    int16_t v;

    /* 第 0 字节：必须是 'H' */
    if (rx_len == 0u)
    {
        if (b == (uint8_t)'H') { rx_buf[rx_len++] = b; }
        return;
    }

    /* 第 1 字节：必须是 'X'；如果是 'H' 就当成新帧头再来 */
    if (rx_len == 1u)
    {
        if (b == (uint8_t)'X')      { rx_buf[rx_len++] = b; }
        else if (b != (uint8_t)'H') { rx_len = 0u; }
        return;
    }

    rx_buf[rx_len++] = b;

    /* ★ 第 3 字节（version）到了才知道这包多长：
     *   0x01 = 手柄包 16 字节
     *   0x02 = 调试包  8 字节
     * 两种包共用一个状态机，按 'H''X' 对齐的机制完全没变。 */
    if (rx_len == 3u)
    {
        if      (rx_buf[2] == 0x01u) { rx_target = PAD_PKT_SIZE; }
        else if (rx_buf[2] == 0x02u) { rx_target = DBG_PKT_SIZE; }
        else                         { rx_len = 0u; return; }   /* 不认识的版本，丢 */
    }
    if (rx_len < rx_target) { return; }

    /* 凑满，校验 */
    chk = 0u;
    for (i = 0u; i < (uint8_t)(rx_target - 1u); i++) { chk ^= rx_buf[i]; }

    if (chk == rx_buf[rx_target - 1u])
    {
        if (rx_buf[2] == 0x01u)
        {
            /* ---------- 手柄包 ---------- */
            v = (int16_t)((uint16_t)rx_buf[5] | ((uint16_t)rx_buf[6] << 8));
            pad_nx = PAD_DZ((float)v / 32767.0f);      /* 带死区 */

            v = (int16_t)((uint16_t)rx_buf[9] | ((uint16_t)rx_buf[10] << 8));
            pad_nw = PAD_DZ((float)v / 32767.0f);      /* 带死区 */

            /* ★ 2026-11-28：这两个字段以前收进来直接扔了（协议注释写着
             *   「本固件未用」），现在接上：vy 走横移，body 走机身升降。 */
            v = (int16_t)((uint16_t)rx_buf[7] | ((uint16_t)rx_buf[8] << 8));
            pad_ny = PAD_DZ((float)v / 32767.0f);      /* 横移，带死区 */

            v = (int16_t)((uint16_t)rx_buf[11] | ((uint16_t)rx_buf[12] << 8));
            pad_bh = PAD_DZ((float)v / 32767.0f);      /* 机身升降，带死区 */

            pad_spd   = (float)rx_buf[13] / 255.0f;
            pad_stop  = ((rx_buf[4] & 0x01u) != 0u) ? 1u : 0u;   /* bit0 A  急停 */
            pad_stand = ((rx_buf[4] & 0x08u) != 0u) ? 1u : 0u;   /* bit3 X  站立撑起 */

            pad_tick = HAL_GetTick();
            pad_link = 1u;

            /* ★ 只有"真的操作了"才算指令：摇杆出死区，或按了任意一个键。
             *   bridge 不管有没有人操作都按 50Hz 发居中包（相当于心跳），
             *   那不算指令 —— 否则一开 bridge 机器人就自己撑起来，
             *   违背"上电保持原状、等指令再动"。 */
            if ((pad_nx != 0.0f) || (pad_nw != 0.0f) || (pad_ny != 0.0f) || (rx_buf[4] != 0u))
            {
                Servo_Arm();
            }
        }
        else
        {
            /* ---------- 调试包 ---------- *
             *  3 cmd / 4 servo / 5 angle
             * 只在 ISR 里记标志，真正的舵机操作放到主循环做
             * （Servo_SyncDeg 是阻塞的，不能在中断里跑）。 */
            /* ★ 急停包：中断里只置标志，插值循环自己会退出来 */
            if (rx_buf[3] == DBG_STOP)
            {
                g_servo_abort = 1u;
                dbg_hold      = 1u;
                dbg_hold_tick = HAL_GetTick();      /* 记时刻 -> 开静默窗 */
            }
            else if ((rx_buf[3] == DBG_ALL_90) ||
                     (rx_buf[3] == DBG_SET_ONE) ||
                     (rx_buf[3] == DBG_CAL) ||
                     (rx_buf[3] == DBG_EXIT))
            {
                /* ★ 只有"真的动舵机"的命令才解除急停。
                 *   原来是 else 一把清 —— 前端每 5 秒发的 DBG_PING、
                 *   以及拖动滑块时排在管道里的老命令，都会把急停放掉，
                 *   表现就是"按了停止，过几秒自己又动了"。 */
                dbg_hold = 0u;
            }
            /* DBG_PING / 未知命令：不动 dbg_hold。心跳只续超时，不解除锁定。 */

            /* ★ 健康心跳（0x08）单独处理：到这里就返回，绝不碰
             *   dbg_dirty / dbg_tick / g_servo_abort ——
             *   它是「问一句你还在不在」，不是控制命令，不能让它接管机器人。 */
            if (rx_buf[3] == DBG_HB)
            {
                hb_req = 1u;
                rx_len = 0u;
                return;
            }

            /* ★ 入队：不再覆盖上一条。真正满了才计 ovf */
            {
                uint8_t nw = (uint8_t)((g_q_wr + 1u) % DBG_Q_N);
                if (nw == g_q_rd) { g_dbg_over++; }
                else
                {
                    g_q[g_q_wr].cmd   = rx_buf[3];
                    g_q[g_q_wr].servo = rx_buf[4];
                    /* ★ 角度升到 16 位：低字节 在 byte5，高字节 在 byte6（原“保留”位）。
                     *   旧版 bridge 把 byte6 写 0，所以向下兼容。 */
                    g_q[g_q_wr].angle = (uint16_t)rx_buf[5] | ((uint16_t)rx_buf[6] << 8);
                    g_q_wr = nw;
                }
            }
            /* ★★ 绝对不能在这里开总闸！（2026-11-24 根因修复）
             *
             * 这里原来直接调 Servo_Arm()。后果：中断一开总闸，返回后 CPU 落回
             * leg_gait() 的原地（一个步态周期阻塞 1.2 秒），它接着跑
             * GaitSend(list, 18, 110)，总闸已开 -> 18 路全部插值到站姿
             * -> 现象就是"我只点了一个舵机，六条腿全跟着动"。
             *
             * 正确顺序：这里只打断正在跑的插值，总闸等主循环真正拿到
             * 控制权（dbg_mode=1，见 while 循环头部）之后再开。 */
            /* ★★ 2026-11-29：DBG_HB 不能被当成"要接管"的命令。
             *
             *   bridge 每秒发一包 0x08 问「板子还活着吗」。如果这里不设防，
             *   每包都把 dbg_dirty 置 1 → 主循环顶部 dbg_mode=1 →
             *   此后永远走 Debug_Loop(); continue;，步态彻底停住、
             *   gait_cycles 不涨、cyc 状态行一个字都不发。
             *
             *   外表现就是「串口只剩 [HB]、板子像死了」，而且只要 bridge
             *   活着就永远恢复不了 —— 排查时极易误判成 I2C 死锁或供电。
             *   :127 的注释本来就是这么设计的（"不接管、不续超时、不动总闸"），
             *   这里只是把漏掉的排除补上：心跳既不打插值、也不置 dirty、
             *   也不动 dbg_tick。 */
            {
                uint8_t  c = rx_buf[3];
                uint16_t a = (uint16_t)rx_buf[5] | ((uint16_t)rx_buf[6] << 8);

                /* ★★ 2026-11-29：只读命令一律不接管。
                 *   问活着没（DBG_HB）、续超时（DBG_PING）、读标定表（DBG_CAL+23）
                 *   这三种一个舵机都不动，但以前照样置 dbg_dirty -> 主循环钉在
                 *   Debug_Loop 里整整 DBG_IDLE_MS(10 分钟) 出不来：步态停死、
                 *   gait_cycles 不涨、cyc 一个字不发、串口只剩 [HB]。
                 *   bridge 每秒发 DBG_HB，网页每次连上 WS 还自动发一条
                 *   DBG_CAL+sub23 拉标定 —— 两件事加起来就是"板子像死了"。 */
                if ((c == DBG_HB) || (c == DBG_PING) || ((c == DBG_CAL) && (a == 23u)))
                {
                    if (c == DBG_PING) { dbg_tick = HAL_GetTick(); }   /* 只续超时 */
                }
                else
                {
                    g_servo_abort = 1u;    /* 打断正在进行的那一帧插值 */
                    dbg_dirty = 1u;
                    dbg_tick  = HAL_GetTick();
                }
            }
        }
    }

    rx_len = 0u;    /* 不管校验过没过都重新对齐 */
}

/* ============================================================================
 * 调试模式主循环 —— 每 20ms 转一圈，不跑步态、不碰 IK
 *
 *   进来条件：收到任何一个 0x02 版本的调试包
 *   退出条件：收到 DBG_EXIT，或 30 秒没有新包
 * ==========================================================================*/
static void Debug_Loop(void)
{
    uint8_t k;
    static uint8_t  halt_n;             /* 急停心跳计数 */
    static uint32_t halt_tick;          /* 上次急停心跳时刻 */
    static uint8_t  sw_on, sw_board, sw_ch, sw_ph;  /* ★ 通道扫描状态机 */
    static uint8_t  rg_on, rg_id, rg_step;          /* ★ 行程扫描状态机 */
    static uint32_t rg_t;
    static uint32_t sw_t;
    uint8_t did;                        /* 这一圈是否真的执行了一条命令 */
    char    b[96];
    int     n;

    did = 0u;

    /* ★ 急停锁定中：不执行任何命令、不跑步态，就停在当前位置。
     *   这里持续续 dbg_tick，否则 10 分钟超时一退出，步态就把六条腿全摆一遍。 */
    if (dbg_hold != 0u)
    {
        dbg_tick  = HAL_GetTick();
        dbg_dirty = 0u;                 /* 丢掉急停期间排队的命令 */
        g_q_rd    = g_q_wr;             /* ★ 队列也清空 */

        /* ★ 1Hz 心跳：停住也要看得出它还活着。
         *   否则整条串口一片死寂，分不清「停住了」和「死机了」。 */
        if ((HAL_GetTick() - halt_tick) >= 1000u)
        {
            halt_tick = HAL_GetTick();
            halt_n++;
            n = snprintf(b, sizeof(b), "cyc=%u [HALT] 已停止\r\n", (unsigned)halt_n);
            if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200); }
        }

        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_6);
        HAL_Delay(20u);
        return;
    }
    halt_tick = HAL_GetTick() - 1000u;  /* 解除后复位，下次急停立刻就能报 */

    /* 超时保护：这么久没新命令，说明人走了/网页关了，回 STAND 别让它僵在那儿 */
    if ((HAL_GetTick() - dbg_tick) > DBG_IDLE_MS)
    {
        dbg_mode  = 0u;
        dbg_dirty = 0u;
        dbg_hold  = 0u;     /* ★ 退出调试必须解除急停锁，否则下一轮进来是锁的 */
        pad_link  = 0u;
        /* ★ 关总闸（2026-11-24）：不关的话步态主循环立刻用 GaitSend(18 路)
         *   把六条腿全重摆到 STAND 位 —— 表现就是"只动了一条腿，其他腿都动了"。 */
        Servo_Disarm();
        n = snprintf(b, sizeof(b), "dbg timeout -> idle (PWM hold)\r\n");
        HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);
        return;
    }

    /* ★ 通道扫描进行中：每路约 2 秒，先 120° 再 60°，最后归 90°。
     *   故意绕开 s_port 映射表 —— 映射表本身就是被怀疑的对象。
     *   串口会把当前通道号打出来（页面日志区能看见），人盯着舵机就行。 */
    if (sw_on != 0u)
    {
        uint8_t  saddr = sw_board ? PCA2_ADDR : PCA1_ADDR;
        uint32_t sel   = HAL_GetTick() - sw_t;

        if (sw_ph == 0u)
        {
            n = snprintf(b, sizeof(b), ">>> SWEEP %s ch%u\r\n",
                         sw_board ? "0x41" : "0x40", (unsigned)sw_ch);
            if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200); }
            Servo_SetTickRaw(saddr, sw_ch, Servo_DegToTick(120.0f));
            sw_ph = 1u;
            sw_t  = HAL_GetTick();
        }
        else if ((sw_ph == 1u) && (sel >= 900u))
        {
            Servo_SetTickRaw(saddr, sw_ch, Servo_DegToTick(60.0f));
            sw_ph = 2u;
            sw_t  = HAL_GetTick();
        }
        else if ((sw_ph == 2u) && (sel >= 900u))
        {
            Servo_SetTickRaw(saddr, sw_ch, Servo_DegToTick(90.0f));   /* 归中，别把舵机别住 */
            sw_ch++;
            sw_ph = 0u;
            sw_t  = HAL_GetTick();
            if (sw_ch >= 16u)
            {
                sw_on = 0u;
                n = snprintf(b, sizeof(b), ">>> SWEEP DONE\r\n");
                if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200); }
            }
        }
        dbg_tick = HAL_GetTick();       /* 扫描期间别让调试超时把总闸关掉 */
    }

    /* ★ 行程扫描（DBG_RANGE 启动）：只动 id 那一条通道，tick 150 -> 600，
     *   每步 15 tick(约 73us)、隔 300ms，共 31 步约 9 秒。
     *   人在旁边看：从哪一步开始动、到哪一步停 —— 这就是这颗舵机的真实行程。 */
    if (rg_on != 0u)
    {
        if ((HAL_GetTick() - rg_t) >= 300u)
        {
            uint8_t  pa = 0u, pc = 0u;
            uint16_t tk;

            Servo_GetPort(rg_id, &pa, &pc);
            tk = (uint16_t)(150u + (uint16_t)((uint16_t)rg_step * 15u));
            Servo_SetTickRaw(pa, pc, tk);

            n = snprintf(b, sizeof(b), "[RNG] %s ch%u tick=%u deg_eq=%u\r\n",
                         (pa == PCA2_ADDR) ? "0x41" : "0x40", (unsigned)pc,
                         (unsigned)tk,
                         (unsigned)((((int)tk - 184) * 180) / 246));
            HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);

            rg_step++;
            rg_t = HAL_GetTick();
            if (rg_step > 30u) { rg_on = 0u; }
        }
        dbg_tick = HAL_GetTick();
    }
    if (dbg_dirty != 0u)
    {
        dbg_dirty = 0u;

        /* ★ 出队：取一条执行。队列还有就保留 dbg_dirty，下圈接着执行。 */
        if (g_q_rd != g_q_wr)
        {
            dbg_cmd   = g_q[g_q_rd].cmd;
            dbg_servo = g_q[g_q_rd].servo;
            dbg_angle = g_q[g_q_rd].angle;
            g_q_rd = (uint8_t)((g_q_rd + 1u) % DBG_Q_N);
            if (g_q_rd != g_q_wr) { dbg_dirty = 1u; }
        }

        /* ★ 急停刚发生（静默窗内）：管道里排着拖动滑块的旧命令，全部丢掉。
         *   不丢的话每条老命令都会把 dbg_hold 解掉、再让一个舵机动一下。 */
        if ((dbg_hold == 0u) &&
            ((HAL_GetTick() - dbg_hold_tick) < DBG_STALE_MS))
        {
            HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_6);
            HAL_Delay(20u);
            return;
        }

        did = 1u;

        /* ★ 清掉可能残留的 abort：急停时如果插值循环已经跑完，这个标志会一直
         *   留在 1，下一条命令进 Servo_SyncDeg 第一帧就被它吞掉（点了没反应）。 */
        g_servo_abort = 0u;

        switch (dbg_cmd)
        {
        case DBG_RANGE:
        {
            if (dbg_servo < SERVO_NUM)
            {
                rg_id   = dbg_servo;
                rg_step = 0u;
                rg_on   = 1u;
                rg_t    = HAL_GetTick();
                n = snprintf(b, sizeof(b), ">>> RANGE START id%u (每步73us, 共9秒)\r\n",
                             (unsigned)rg_id);
                HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);
            }
            break;
        }
        case DBG_CAL:
        {
            uint8_t  cid = dbg_servo;
            uint8_t  sub = (uint8_t)dbg_angle;   /* CAL 子命令还是 8 位 */
            int16_t  coff = 0;
            uint8_t  cdir = 0u, cr;

            /* 全局子命令 */
            if (sub == 22u)
            {
                cr = Servo_CalSave();
                n = snprintf(b, sizeof(b), ">>> [CAL] SAVE %s (code=%u)\r\n",
                             (cr == 0u) ? "OK" : "FAIL", (unsigned)cr);
                HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 300);
                break;
            }
            if (sub == 24u)
            {
                cr = Servo_CalLoad();
                n = snprintf(b, sizeof(b), ">>> [CAL] LOAD %s bad=%u\r\n",
                             (cr != 0u) ? "OK" : "EMPTY", (unsigned)g_cal_bad_n);
                HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 300);
                break;
            }
            if (sub == 25u)
            {
                Servo_CalResetAll();
                n = snprintf(b, sizeof(b), ">>> [CAL] RESET ALL -> off=0 dir=0\r\n");
                HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 300);
                break;
            }
            if (sub == 23u)
            {
                uint8_t k;
                for (k = 0u; k < SERVO_NUM; k++)
                {
                    (void)Servo_CalGet(k, &coff, &cdir);
                    n = snprintf(b, sizeof(b), "[CAL] id%-2u off=%+d dir=%u cur=%3u\r\n",
                                 (unsigned)k, (int)coff,
                                 (unsigned)cdir, (unsigned)Servo_CurTick(k));
                    HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);
                }
                n = snprintf(b, sizeof(b), ">>> [CAL] bad=%u\r\n", (unsigned)g_cal_bad_n);
                HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 300);
                break;
            }
            if (sub == 10u)
            {
                Servo_CalPose();          /* 18 颗全摆到标定姿态（90°） */
                n = snprintf(b, sizeof(b), ">>> [CAL] POSE 18 x 90deg\r\n");
                HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 300);
                break;
            }

            if (cid >= SERVO_NUM)
            {
                n = snprintf(b, sizeof(b), ">>> [CAL] bad id %u\r\n", (unsigned)cid);
                HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);
                break;
            }

            /* ★ 直接跳到指定 tick：子命令只占 1~25，而 tick 从 60 起，号段不重叠。
             *   所以 dbg_angle >= 60 一律当成"跳到这个 tick"。
             *   用途：行程跨度大时一次到位，不用敲几十次 +5。
             *   上限卡 700（3.42ms）：再高就超出舵机常规脉宽，会顶死机械限位。 */
            if ((dbg_angle >= 60u) && (dbg_angle <= 700u))
            {
                Servo_SetTickNow(cid, (uint16_t)dbg_angle);
                n = snprintf(b, sizeof(b), ">>> [CAL] id%u JUMP tick=%u\r\n",
                             (unsigned)cid, (unsigned)dbg_angle);
                HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);
                break;
            }

            /* ★ 单颗子命令：全部改的是「偏移量 off」，不再直接改 tick */
            if      (sub ==  1u) { Servo_CalNudge(cid,   5); }
            else if (sub ==  2u) { Servo_CalNudge(cid,   1); }
            else if (sub ==  3u) { Servo_CalNudge(cid,  -1); }
            else if (sub ==  4u) { Servo_CalNudge(cid,  -5); }
            else if (sub ==  5u) { Servo_CalNudge(cid,  10); }
            else if (sub ==  6u) { Servo_CalNudge(cid, -10); }
            else if (sub == 11u) { Servo_CalSetOffset(cid, 0); }   /* 单颗偏移清零 */
            else if (sub == 13u)
            {
                (void)Servo_CalGet(cid, &coff, &cdir);
                Servo_CalSetDir(cid, (uint8_t)((cdir != 0u) ? 0u : 1u));
            }

            (void)Servo_CalGet(cid, &coff, &cdir);
            n = snprintf(b, sizeof(b),
                         "[CAL] id%u off=%+d dir=%u cur=%u bad=%u\r\n",
                         (unsigned)cid, (int)coff, (unsigned)cdir,
                         (unsigned)Servo_CurTick(cid), (unsigned)g_cal_bad_n);
            HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);
            break;
        }
        case DBG_SCAN41:
        {
            static uint8_t rb[64];
            uint8_t m1a=0u, m1b=0u, m2a=0u, m2b=0u, psa=0u, psb=0u;
            uint8_t k;
            uint32_t st;

            (void)Servo_ReadReg(PCA1_ADDR, 0x00u, &m1a);
            (void)Servo_ReadReg(PCA1_ADDR, 0x01u, &m2a);
            (void)Servo_ReadReg(PCA1_ADDR, 0xFEu, &psa);
            (void)Servo_ReadReg(PCA2_ADDR, 0x00u, &m1b);
            (void)Servo_ReadReg(PCA2_ADDR, 0x01u, &m2b);
            (void)Servo_ReadReg(PCA2_ADDR, 0xFEu, &psb);

            n = snprintf(b, sizeof(b),
                         ">>> 0x40 m1=0x%02X m2=0x%02X ps=%u | 0x41 m1=0x%02X m2=0x%02X ps=%u\r\n",
                         m1a, m2a, psa, m1b, m2b, psb);
            if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 300); }

            /* 0x41 的 16 条通道寄存器一次读全（0x06 起 64 字节） */
            st = HAL_I2C_Mem_Read(&hi2c1,
                                  (uint16_t)(PCA2_ADDR << 1),
                                  0x06u, I2C_MEMADD_SIZE_8BIT,
                                  rb, 64u, 300u);
            n = snprintf(b, sizeof(b), ">>> 0x41 LED 块读取 res=%u\r\n", (unsigned)st);
            if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 300); }

            for (k = 0u; k < 16u; k++)
            {
                uint16_t on  = (uint16_t)(rb[4u*k]     | ((uint16_t)(rb[4u*k+1u] & 0x0Fu) << 8));
                uint16_t off = (uint16_t)(rb[4u*k+2u]   | ((uint16_t)(rb[4u*k+3u] & 0x0Fu) << 8));
                n = snprintf(b, sizeof(b), "[41] ch%u on=%u off=%u\r\n",
                             (unsigned)k, (unsigned)on, (unsigned)off);
                if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200); }
            }
            break;
        }
        case DBG_SWEEP:
        {
            sw_board = (dbg_servo == 0u) ? 0u : 1u;
            sw_ch    = 0u;
            sw_ph    = 0u;
            sw_on    = 1u;
            sw_t     = HAL_GetTick();
            n = snprintf(b, sizeof(b), ">>> SWEEP START %s (ch0..ch15)\r\n",
                         sw_board ? "0x41" : "0x40");
            if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200); }
            break;
        }
        /* ★ 存站姿（2026-11-28）：人把腿摆正了，就把现在这 18 个角度记下来。
         *   擦的是整个 sector 11，函数里已经把标定一起写回去了。 */
        case DBG_STAND_SAVE:
        {
            uint8_t r = Stand_SaveFromNow();

            if (r == 0u)
            {
                n = snprintf(b, sizeof(b), ">>> [STANDSAVE] ok stand table saved\r\n");
            }
            else
            {
                n = snprintf(b, sizeof(b), ">>> [STANDSAVE] FAIL r=%u\r\n", (unsigned)r);
            }
            if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200); }

            for (k = 0u; k < SERVO_NUM; k++)
            {
                /* ★ 2026-11-29：原来是 snprintf("%.1f")，全固件最后一处浮点格式串。
                 *   MicroLIB 的浮点 snprintf 会把 _printf_fp_dec 拉进链接，链接器
                 *   吐出来的时候，主循环那条 cyc 状态行会静默一个字都不发 ——
                 *   板子在跑、串口只剩 [HB]，跟「主板坏了」长得一模一样。
                 *   改整数放大 10 倍，以后不用再猜。 */
                int v10 = (int)(Stand_Deg(k) * 10.0f + 0.5f);
                if (v10 < 0) { v10 = 0; }
                n = snprintf(b, sizeof(b), "    s%u=%d.%d\r\n",
                             (unsigned)k, v10 / 10, v10 % 10);
                if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200); }
            }
            break;
        }

        case DBG_ALL_90:
        {
            /* ★ 分 3 批、每批 6 路，批间停 150ms 让电源缓过来。
             *   原来 18 路一起上去，冲击电流把 3.3V 拉塌 -> MCU 复位
             *   -> 开机 gait_init 又把 18 路拽一次 -> 腿反复抽动停不下来。
             *
             * ★ 2026-11-28 改语义：这里是「站起」，不是「全 90°」。
             *   90° 只是舵机的机械中位，按下去机器人会塌成一团。
             *   真站姿必须用 X0/Y0/ZSTAND 过 IK 算，实测腿1 = 146/150/87。 */
            uint8_t id[SERVO_BATCH];
            float   dg[SERVO_BATCH];

            Gait_StandPose(gait_list);          /* 18 颗真站姿算好 */

            for (k = 0u; k < SERVO_NUM; k++)
            {
                if (dbg_hold != 0u) { break; }   /* ★ 急停：剩下的批次不走了 */

                id[k % SERVO_BATCH] = gait_list[k].id;
                dg[k % SERVO_BATCH] = gait_list[k].deg;
                if (((k % SERVO_BATCH) == (SERVO_BATCH - 1u)) || (k == (SERVO_NUM - 1u)))
                {
                    Servo_SyncDeg(id, dg, (uint8_t)((k % SERVO_BATCH) + 1u), 1000u);
                    n = snprintf(b, sizeof(b),
                                 ">>> [STAND] id=%u/%u deg=%.0f/%.0f\r\n",
                                 (unsigned)id[0], (unsigned)id[k % SERVO_BATCH],
                                 (double)dg[0], (double)dg[k % SERVO_BATCH]);
                    if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200); }
                    HAL_Delay(150u);
                }
            }
            dbg_last_srv = 0xFFu;              /* 0xFF = 表示"全部" */
            dbg_last_ang = 0u;                 /* 0 = 站姿（不是 90） */
            n = snprintf(b, sizeof(b), ">>> [STAND] pose applied (18 servos)\r\n");
            if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200); }
            break;
        }

        case DBG_SET_ONE:
            if (dbg_servo < SERVO_NUM)
            {
                static uint8_t  echo_id = 0xFFu;
                static uint32_t echo_t  = 0u;
                uint8_t pa = 0u, pc = 0u;
                uint32_t now = HAL_GetTick();

                if (dbg_angle > (uint16_t)SERVO_MAX_DEG)
                {
                    dbg_angle = (uint16_t)SERVO_MAX_DEG;
                }
                /* ★ 0ms = 直接到位。调试台要跟手，不要 250ms 插值：
                 *   插值阻塞期间主循环收不到下一条命令，单槽寄存器会把
                 *   中间的拖动全部覆盖掉 -> 「拖完过一会才动」。 */
                Servo_MoveDeg(dbg_servo, (float)dbg_angle, 0u);
                dbg_last_srv = dbg_servo;
                dbg_last_ang = dbg_angle;

                /* ★ 回显：换了舵机 或 离上次打印超过 400ms 才打一行，
                 *   避免拖动时每秒 50 行把串口刷爆。
                 *   拖滑块时对照这一行，就能确认「哪个滑块 -> 哪个 id -> 哪块板哪个通道」。 */
                if ((dbg_servo != echo_id) || ((now - echo_t) >= 400u))
                {
                    echo_id = dbg_servo;
                    echo_t  = now;
                    Servo_GetPort(dbg_servo, &pa, &pc);
                    n = snprintf(b, sizeof(b),
                                 ">>> [ONE] id=%u %s ch%u deg=%u tick=%u ovf=%lu i2c=%u\r\n",
                                 (unsigned)dbg_servo,
                                 (pa == PCA2_ADDR) ? "0x41" : "0x40",
                                 (unsigned)pc,
                                 (unsigned)dbg_angle,
                                 (unsigned)Servo_CurTick(dbg_servo),
                                 (unsigned long)g_dbg_over,
                                 (unsigned)g_i2c_res);
                    HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);
                }
            }
            break;

        case DBG_DUMP:
        {
            /* ===== 回读两块 PCA9685 的真实寄存器（2026-11-24 诊断）=====
             * 用来一刀切开两种"舵机不动"：
             *   写进去了 -> ch0 的值应该等于 184 + deg*(430-184)/180
             *   没写进去 -> ch0 还是 0 或者对不上
             * mode1 正常 0x20/0xA0，prescale 正常 121(50Hz)
             * =========================================================*/
            uint8_t m1 = 0xFFu, p1 = 0xFFu, lo1 = 0xFFu, hi1 = 0xFFu;
            uint8_t b1l = 0xFFu, b1h = 0xFFu;
            uint8_t b2l = 0xFFu, b2h = 0xFFu;
            uint8_t b3l = 0xFFu, b3h = 0xFFu;   /* id0 现落在 ch3 */
            uint8_t m2 = 0xFFu, p2 = 0xFFu, lo2 = 0xFFu, hi2 = 0xFFu;
            char    t[144];
            int     tn;

            (void)Servo_ReadReg(PCA1_ADDR, 0x00u, &m1);
            (void)Servo_ReadReg(PCA1_ADDR, 0xFEu, &p1);
            (void)Servo_ReadReg(PCA1_ADDR, 0x08u, &lo1);
            (void)Servo_ReadReg(PCA1_ADDR, 0x09u, &hi1);
            /* id0 已改插 ch3 -> OFF_L/H = 0x14/0x15；id1 = ch1；id2 = ch2 */
            (void)Servo_ReadReg(PCA1_ADDR, 0x0Cu, &b1l);
            (void)Servo_ReadReg(PCA1_ADDR, 0x0Du, &b1h);
            (void)Servo_ReadReg(PCA1_ADDR, 0x10u, &b2l);
            (void)Servo_ReadReg(PCA1_ADDR, 0x11u, &b2h);
            /* id0 现在落在 0x41 的 ch10；LEDn_ON_L=0x06+4n，OFF 在 +2：
             *   ON  = 0x2E/0x2F，OFF = 0x30/0x31。上一次写成 0x2E 是读错了寄存器，
             *   读到的永远是 0（ON 恒为 0），会误判成「写没落上」。 */
            (void)Servo_ReadReg(PCA1_ADDR, 0x44u, &b3l);   /* id0 -> 0x40 ch15，OFF_L=0x08+4*15=0x44 */
            (void)Servo_ReadReg(PCA1_ADDR, 0x45u, &b3h);
            (void)Servo_ReadReg(PCA2_ADDR, 0x00u, &m2);
            (void)Servo_ReadReg(PCA2_ADDR, 0xFEu, &p2);
            (void)Servo_ReadReg(PCA2_ADDR, 0x08u, &lo2);
            (void)Servo_ReadReg(PCA2_ADDR, 0x09u, &hi2);

            tn = snprintf(t, sizeof(t), "[DUMP] 40 m1=0x%02X ps=%u ch0=%u\r\n",
                          m1, (unsigned)p1, ((unsigned)hi1 << 8) | lo1);
            HAL_UART_Transmit(&huart2, (uint8_t *)t, (uint16_t)tn, 300);

            tn = snprintf(t, sizeof(t), "[DUMP] 41 m1=0x%02X ps=%u ch0=%u\r\n",
                          m2, (unsigned)p2, ((unsigned)hi2 << 8) | lo2);
            HAL_UART_Transmit(&huart2, (uint8_t *)t, (uint16_t)tn, 300);

            tn = snprintf(t, sizeof(t), "[DUMP] armed=%u last_s=%u last_a=%u\r\n",
                          (unsigned)Servo_IsArmed(),
                          (unsigned)dbg_last_srv, (unsigned)dbg_last_ang);
            HAL_UART_Transmit(&huart2, (uint8_t *)t, (uint16_t)tn, 300);

            /* 0/1/2 是舵机 id，不是通道号：id0->ch3, id1->ch1, id2->ch2 */
            tn = snprintf(t, sizeof(t), "[CH] 0=%u 1=%u 2=%u\r\n",
                          (unsigned)(((unsigned)b3h << 8) | b3l),
                          (unsigned)(((unsigned)b1h << 8) | b1l),
                          (unsigned)(((unsigned)b2h << 8) | b2l));
            HAL_UART_Transmit(&huart2, (uint8_t *)t, (uint16_t)tn, 300);

            /* ★ 18 路全量回读（2026-11-25 加）：按映射表逐个 id 读它那条通道
             *   的 OFF 寄存器，一行 6 个格式 id:ch=tick。
             *   目的：不再靠猜「到底写进哪去了」，一次 DUMP 看全。 */
            {
                uint8_t q;
                uint8_t line = 0u;
                size_t  pos  = 0u;

                for (q = 0u; q < SERVO_NUM; q++)
                {
                    uint8_t pa = 0u, pc = 0u, ol = 0u, oh = 0u;

                    Servo_GetPort(q, &pa, &pc);
                    (void)Servo_ReadReg(pa, (uint8_t)(0x08u + 4u * pc), &ol);
                    (void)Servo_ReadReg(pa, (uint8_t)(0x09u + 4u * pc), &oh);

                    pos += (size_t)snprintf(&t[pos], sizeof(t) - pos, "%u:%u=%u ",
                                            (unsigned)q, (unsigned)pc,
                                            (unsigned)(((unsigned)oh << 8) | ol));

                    if ((++line % 6u) == 0u)
                    {
                        tn = snprintf(&t[pos], sizeof(t) - pos, "\r\n");
                        HAL_UART_Transmit(&huart2, (uint8_t *)t, (uint16_t)(pos + (size_t)tn), 400);
                        pos  = 0u;
                        t[0] = 0;
                    }
                }
            }

            /* last Servo_SetTickNow I2C result: res=0 means HAL_OK,
               want = tick we tried to write, got = tick read back right after. */
            tn = snprintf(t, sizeof(t), "[I2C] res=%u a=0x%02X b=0x%02X want=%u got=%u\r\n",
                          (unsigned)g_i2c_res,
                          (unsigned)g_i2c_addr,
                          (unsigned)g_i2c_base,
                          (unsigned)g_i2c_want,
                          (unsigned)g_i2c_got);
            HAL_UART_Transmit(&huart2, (uint8_t *)t, (uint16_t)tn, 300);

            /* what the conversion itself produces, plus firmware-side belief */
            tn = snprintf(t, sizeof(t), "[CALC] cur0=%u lastid=%u in=%u noarm=%u jan=%u rdy=%u tgt=%u wr=%u abrt=%u steps=%u ab=%u\r\n",
                          (unsigned)g_i2c_cur0,
                          (unsigned)g_i2c_id,
                          (unsigned)g_sync_in,
                          (unsigned)g_sync_noarm,
                          (unsigned)g_sync_jan,
                          (unsigned)g_sync_ready,
                          (unsigned)g_sync_tgt,
                          (unsigned)g_sync_wr,
                          (unsigned)g_sync_abrt,
                          (unsigned)g_sync_steps,
                          (unsigned)g_servo_abort);
            HAL_UART_Transmit(&huart2, (uint8_t *)t, (uint16_t)tn, 300);
            break;
        }

        case DBG_PING:
            /* 只续命：dbg_tick 已在串口中断里刷新，这里一根线都不动 */
            break;

        case DBG_EXIT:
            dbg_mode = 0u;
            dbg_hold = 0u;      /* ★ 同上：退出即解锁 */
            pad_link = 0u;
            /* ★ 关总闸（2026-11-24）：退出调试后舵机保持当前位不动，
             *   等真正的手柄操作再通过 Servo_Arm() 接管。
             *   不加这一句，退出瞬间步态主循环会把 18 路全部重摆一遍。 */
            Servo_Disarm();
            n = snprintf(b, sizeof(b), "dbg exit -> idle (PWM hold)\r\n");
            HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);
            return;

        default:
            break;
        }
    }

    /* 心跳：20ms 一圈 -> 25Hz 翻转，肉眼是常亮偏暗；和步态模式区分得开 */
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_6);

    /* ★ 只在真的执行了一条命令之后回一行。
     *   原来每 20ms 无条件打印，2 秒刷 205 行，把 115200 的串口占满，
     *   命令一多就容易被挤丢。 */
    /* ★ 每条命令都打 20 字节 = 1.7ms，拖滑时把循环拖慢。限到 200ms 一行。 */
    if (did != 0u)
    {
        static uint32_t echo2_t = 0u;
        if ((HAL_GetTick() - echo2_t) < 200u) { return; }
        echo2_t = HAL_GetTick();
        n = snprintf(b, sizeof(b), "dbg %s s=%2d a=%3d\r\n",
                     (dbg_last_srv == 0xFFu) ? "ALL" : "ONE",
                     (dbg_last_srv == 0xFFu) ? -1 : (int)dbg_last_srv,
                     (int)dbg_last_ang);
        if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200); }
    }

    /* ★ 只有真空闲才睡。
     *   原来无条件 HAL_Delay(20) 。
     *   拖滑块 60 条/s，循环只能吞 45 条/s，
     *   多出来的全被覆盖 -> 「有时候不动」。
     *   现在：有活就不睡，把队列探干。 */
    if ((did == 0u) && (dbg_dirty == 0u))
    {
        HAL_Delay(2u);
    }
}

/* HAL 的弱函数，这里覆盖掉 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        Pad_FeedByte(rx_byte);
        HAL_UART_Receive_IT(&huart2, &rx_byte, 1);   /* 立刻重新挂上 */
    }
}

/* ★★ 这个回调缺了整个工程就有一个致命隐患（2026-11-25 排查确认）：
 *   UART 一旦出错（ORE 溢出 / FE 帧错 / NE 噪声 / PE 校验），HAL 的内部逻辑是
 *   把 ErrorCode 置位、**停止 IT 接收**，然后调这个回调。
 *   工程里没实现它 -> 回调是空的 -> 接收再也重新挂不上 ->
 *   板子还在跑、灯还亮、但**从此再也不认任何命令，只能复位**。
 *   症状：调一会儿突然不响应，复位就好，且没有任何 HardFault 现场。
 *
 *   修法：清掉错误标志 + 重新挂接收。这样出错只丢一帧，不会永久瘫掉。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        g_uart_err++;

        /* ORE 必须「先读 SR 再读 DR」才清得掉，否则会一直重复进中断。
         * HAL 的 __HAL_UART_CLEAR_OREFLAG 做的就是这两下。 */
        __HAL_UART_CLEAR_OREFLAG(huart);
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        huart->RxState   = HAL_UART_STATE_READY;

        rx_len = 0u;    /* 丢掉半截帧，别让解析状态机卡在错位的字节上 */
        (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  {
    /* 上电自检消息：证明 USART2 + CH340 通路活着 */
    const char hello[] = "\x0D\x0A\x0D\x0A=== hexapod_robot boot ===\x0D\x0A"
                          "UART2 ready @115200 8N1\x0D\x0A";
    HAL_UART_Transmit(&huart2, (uint8_t *)hello, sizeof(hello) - 1, 500);
  }
  /* ★ 复位原因：判断是掉电(BOR)、外部复位键(PIN)、还是软件/看门狗
   *   BOR   -> 舵机电流把 3.3V 拉塌了（供电问题，跟代码无关）
   *   PIN   -> 有人按了 NRST / 烧录器拉了复位
   *   SFT   -> 程序自己调的 NVIC_SystemReset
   *   IWDG  -> 看门狗（本工程没开）
   *   POR   -> 刚上电
   * 如果每次都是 BOR，那就是电源带不动，别再改代码了。 */
  {
    char rc[128];
    uint32_t csr = RCC->CSR;
    int n = snprintf(rc, sizeof(rc),
        "  RST: %s%s%s%s%s%s%s  CSR=0x%08lX\r\n",
        (csr & RCC_CSR_BORRSTF)  ? "BOR "  : "",
        (csr & RCC_CSR_PINRSTF)  ? "PIN "  : "",
        (csr & RCC_CSR_PORRSTF)  ? "POR "  : "",
        (csr & RCC_CSR_SFTRSTF)  ? "SFT "  : "",
        (csr & RCC_CSR_IWDGRSTF) ? "IWDG " : "",
        (csr & RCC_CSR_WWDGRSTF) ? "WWDG " : "",
        (csr & RCC_CSR_LPWRRSTF) ? "LPWR " : "",
        (unsigned long)csr);
    if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)rc, (uint16_t)n, 500); }
    __HAL_RCC_CLEAR_RESET_FLAGS();
  }
  {
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    g.Pin = GPIO_PIN_0;                                        HAL_GPIO_Init(GPIOE, &g);
    g.Pin = GPIO_PIN_9  | GPIO_PIN_10;                         HAL_GPIO_Init(GPIOF, &g);
    g.Pin = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15; HAL_GPIO_Init(GPIOD, &g);
    g.Pin = GPIO_PIN_0  | GPIO_PIN_1;                          HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;           HAL_GPIO_Init(GPIOC, &g);
    g.Pin = GPIO_PIN_6  | GPIO_PIN_7;                          HAL_GPIO_Init(GPIOA, &g);
  }
#if PCA_SELFTEST
		/* ---- 第 ⑤ 关：写入 + 读回验证 ---- */
	{
		const char msg[] = "\r\n=== PCA WRITE/READ VERIFY ===\r\n";
		HAL_UART_Transmit(&huart2, (uint8_t *)msg, sizeof(msg) - 1, 500);

		HAL_StatusTypeDef st;
		uint8_t v;

		/* 写之前先读一次，看默认值 */
		v = PCA_Read(0x00, &st);  UART_Printf_Byte("MODE1 before = ", v);
		v = PCA_Read(0xFE, &st);  UART_Printf_Byte("PRESCALE before = ", v);

		/* 初始化 */
		PCA_Init();

		/* 读回验证 */
		v = PCA_Read(0x00, &st);  UART_Printf_Byte("MODE1 after  = ", v);
		v = PCA_Read(0xFE, &st);  UART_Printf_Byte("PRESCALE after = ", v);

		/* 写通道 0 = 90°，再读回 OFF_L/OFF_H */
		PCA_SetAngle(0, 90);
		HAL_Delay(50);
		v = PCA_Read(0x08, &st);  UART_Printf_Byte("LED0_OFF_L = ", v);
		v = PCA_Read(0x09, &st);  UART_Printf_Byte("LED0_OFF_H = ", v);

		/* ===== 阶段 1：±60°，30/90/150 × 2 轮 ===== */

		{

			const char t1[] = "\x0D\x0A  STAGE 1  SWEEP +/-60 : 30/90/150 (x2)\x0D\x0A";

			HAL_UART_Transmit(&huart2, (uint8_t *)t1, sizeof(t1) - 1, 500);

		}

		for (int round = 0; round < 2; round++)

		{

			for (int ch = 0; ch < 16; ch++) PCA_SetAngle((uint8_t)ch, 30);

			HAL_Delay(800);

			for (int ch = 0; ch < 16; ch++) PCA_SetAngle((uint8_t)ch, 90);

			HAL_Delay(800);

			for (int ch = 0; ch < 16; ch++) PCA_SetAngle((uint8_t)ch, 150);

			HAL_Delay(800);

			for (int ch = 0; ch < 16; ch++) PCA_SetAngle((uint8_t)ch, 90);

			HAL_Delay(800);

		}



		/* ===== 阶段 2：全程 0/90/180 × 2 轮（184~430 tick = 898~2098us）===== */

		{

			const char t2[] = "\x0D\x0A  STAGE 2  FULL SWEEP 0/90/180 (x2)\x0D\x0A";

			HAL_UART_Transmit(&huart2, (uint8_t *)t2, sizeof(t2) - 1, 500);

		}

		for (int round = 0; round < 2; round++)

		{

			for (int ch = 0; ch < 16; ch++) PCA_SetAngle((uint8_t)ch, 0);

			HAL_Delay(900);

			for (int ch = 0; ch < 16; ch++) PCA_SetAngle((uint8_t)ch, 90);

			HAL_Delay(900);

			for (int ch = 0; ch < 16; ch++) PCA_SetAngle((uint8_t)ch, 180);

			HAL_Delay(900);

			for (int ch = 0; ch < 16; ch++) PCA_SetAngle((uint8_t)ch, 90);

			HAL_Delay(900);

		}



		/* 回中位停住 */

		for (int ch = 0; ch < 16; ch++) PCA_SetAngle((uint8_t)ch, 90);

		HAL_Delay(300);



		const char fin[] = "  VERIFY DONE\r\n";
		HAL_UART_Transmit(&huart2, (uint8_t *)fin, sizeof(fin) - 1, 500);
	}
#endif /* PCA_SELFTEST */

	/* ==========================================================================
	 * 步态初始化
	 * ==========================================================================*/
	{
		const char msg[] = "\r\n=== GAIT INIT ===\r\n";
		HAL_UART_Transmit(&huart2, (uint8_t *)msg, sizeof(msg) - 1, 500);
	}

	I2C_ScanPrint();     /* 先看 0x40 / 0x41 在不在线 */

	TRACE("  [a] Servo_Init ...\r\n");
	Servo_Init();        /* 两块 PCA9685（0x40 / 0x41）-> 50Hz + 清 RESTART */
	TRACE("  [a] ok\r\n");

	/* ★ 映射表自检：两个舵机抢同一条 (板, 通道) 时报出来。
	 *   上一版 id8 和 id17 都绑在 0x41 ch10，表现是拖一条腿另一条跟着动，
	 *   而寄存器回读全对 —— 这种 bug 只能靠这条自检抓，肉眼看表看不出。 */
	if (g_map_dup_n != 0u)
	{
		char dm[88];
		int  dn = snprintf(dm, sizeof(dm),
		                   "  !!MAP CONFLICT x%u: id%u / id%u 抢同一通道\r\n",
		                   (unsigned)g_map_dup_n,
		                   (unsigned)g_map_dup_a, (unsigned)g_map_dup_b);
		HAL_UART_Transmit(&huart2, (uint8_t *)dm, (uint16_t)dn, 200);
	}
	else
	{
		const char mm[] = "  [MAP] chk ok\r\n";
		HAL_UART_Transmit(&huart2, (uint8_t *)mm, sizeof(mm) - 1, 200);
	}

	TRACE("  [b] LEG_Init ...\r\n");
	LEG_Init();          /* 六条腿的几何参数（腿长 + 安装位置 + psi） */
	TRACE("  [b] ok\r\n");

	TRACE("  [c] PID_Init ...\r\n");
	PID_Init();          /* 转向环 Kp/Ki/Kd */
	TRACE("  [c] ok\r\n");

	mode_now  = STAND;
	mode_want = STAND;   /* 上电先站着，第一次进 while(1) 才切 MOVE */

	TRACE("  [d] gait_init (18 路归中位, 约 1.2s) ...\r\n");
	/* ★ 上电读站姿表：存过就用实测角，没存过返回 0，GaitPose 自动回落 IK */
	Stand_Load();

	gait_init(gait_list, &mode_want);   /* 18 路分批归中位，每组 600ms */
	TRACE("  [d] ok\r\n");

	gait_v      = 0.0f;                 /* ★ 上电步幅必须是 0：不推杆就不许走 */
	gait_turn   = 0.0f;                 /* 转弯 cm */
	gait_pid_en = 0u;                   /* 没接陀螺仪 -> 关掉航向闭环，纯开环 */
	gait_stop_req = 0u;
	pad_stop     = 0u;
	pad_stand    = 0u;

	{
		const char rdy[] = "  GAIT READY\r\n";
		HAL_UART_Transmit(&huart2, (uint8_t *)rdy, sizeof(rdy) - 1, 500);
	}
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* ★ 健康心跳：不管当前在步态还是调试模式，收到 0x08 就回一句。
     *   为什么要它：调试模式下主循环根本不打印 cyc=，串口静默是正常的，
     *   光看「有没有数据」分不清「闲着」和「死了」。有了 [HB] 回显，
     *   上层一问一答就能确定板子活着。 */
    if (hb_req != 0u)
    {
        char hb[32];
        int  hn;
        hb_req = 0u;
        hn = snprintf(hb, sizeof(hb), "[HB] ok err=%u\r\n", (unsigned)g_uart_err);
        if (hn > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)hb, (uint16_t)hn, 100); }
    }
    /* ======================================================================
     * ★ 调试模式优先
     *
     * 收到任何一个调试包就抢过控制权：把步态彻底停掉，
     * 之后所有舵机操作都由网页按钮决定，一条腿一个舵机慢慢调。
     * 退出（DBG_EXIT 或 30 秒超时）才回到下面的步态主循环。
     * ======================================================================*/
    if ((dbg_dirty != 0u) && (dbg_mode == 0u))
    {
        dbg_mode  = 1u;
        pad_link  = 0u;
        gait_v    = 0.0f;
        gait_turn = 0.0f;
        gait_lat  = 0.0f;
        gait_zoff = 0.0f;
        mode_want = STAND;

        /* ★ 接管的第一步才开总闸（说明见串口中断里的注释）。
         *   走到这里 leg_gait() 已经返回、步态彻底让出控制权，
         *   此时开闸只影响接下来调试命令要动的那个舵机。 */
        Servo_Arm();
    }
    if (dbg_mode != 0u)
    {
        Debug_Loop();
        continue;
    }

    /* ======================================================================
     * 步态主循环
     *
     * leg_gait() 一次调用 = 完整一个步态周期
     *   GAIT_N = 8 帧 x 125ms = 1000ms，内部阻塞
     *   每帧：Servo_SyncDeg 插值 110ms + osDelay 15ms
     * 所以 while(1) 每转一圈就是走了一秒。
     * ======================================================================*/
    /* ======================================================================
     * 一、手柄 -> 三个控制量
     *
     * speed 0..255 映射成 0.5~1.5 倍，128 是 1.0 倍（bridge 的默认值）。
     * ======================================================================*/
    if ((pad_link != 0u) && ((HAL_GetTick() - pad_tick) <= PAD_TIMEOUT_MS))
    {
        /* speed 字节 0..255 映射成 0.4~1.0 倍：
         *   0   -> 0.4 倍（低速微调）
         *   128 -> 0.7 倍
         *   255 -> 1.0 倍（全速）
         * 摇杆本身不再被 bridge 乘速度，缩放全部集中在这一处。 */
        float spd = 0.4f + 0.6f * pad_spd;

        gait_v    = pad_nx * GAIT_V_MAX * spd;
        gait_turn = pad_nw * GAIT_TURN_MAX * spd;
        gait_lat  = pad_ny * GAIT_LAT_MAX * spd;   /* ★ 横移 */

        /* ★ 横移和前后共用一份步幅预算：合成的平移速度超过 GAIT_V_MAX，
         *   腿就开始打架（步幅是照这个上限设计的）。等比缩，方向不变。 */
        {
            float mag2 = gait_v * gait_v + gait_lat * gait_lat;

            if (mag2 > (GAIT_V_MAX * GAIT_V_MAX))
            {
                float k = GAIT_V_MAX / sqrtf(mag2);

                gait_v   *= k;
                gait_lat *= k;
            }
        }

        /* ★ 机身升降：只平移脚端 Z，站位 X/Y 一点不动，所以不会影响
         *   步幅和腿的分工。上下限 GAIT_Z_RANGE（±2.5cm）。 */
        gait_zoff = pad_bh * GAIT_Z_RANGE;

        /* 钳位：bridge 的 speed 最大 255 -> spd 1.5 倍，
         * 不钳住会推出 30cm 步幅，超出步态设计范围（腿会打架）。 */
        if (gait_v >   GAIT_V_MAX)    { gait_v =   GAIT_V_MAX; }
        if (gait_v <  -GAIT_V_MAX)    { gait_v =  -GAIT_V_MAX; }
        if (gait_turn >   GAIT_TURN_MAX) { gait_turn =   GAIT_TURN_MAX; }
        if (gait_turn <  -GAIT_TURN_MAX) { gait_turn =  -GAIT_TURN_MAX; }

        /* X 键 = 主动回站姿：六腿归到 X0/Y0 支撑位，机身抬到 GAIT_Z_STAND。
         * A 键 = 急停：也回 STAND，但意念不同（丢控制权保命）。
         * 两个都按 -> 当急停处理。 */
        if ((pad_stop != 0u) || (pad_stand != 0u))
        {
            mode_want = STAND;
            gait_v    = 0.0f;      /* 别带着上一步的步幅切过去 */
            gait_turn = 0.0f;
            gait_lat  = 0.0f;
        }
        else if ((gait_v != 0.0f) || (gait_turn != 0.0f) || (gait_lat != 0.0f))
        {
            /* ★ 只有真的推了杆（死区之外）才进 MOVE。
             *   摇杆居中时 gait_v/gait_turn 被死区压成精确 0.0f，
             *   就不会再出现"手没碰杆腿一直在迈"的情况。 */
            mode_want = MOVE;
        }
        else
        {
            /* 摇杆居中 -> 六腿归位、撑起身体（GAIT_Z_STAND = 离地 60mm） */
            mode_want = STAND;
        }
    }
    else
    {
        /* 断链保命：没数据就站住。
         * 绝不允许「保持上一个速度继续走」——
         * 那是机器人走丢最常见的原因（拔线/电脑蓝屏/程序崩了）。 */
        gait_v    = 0.0f;
        gait_turn = 0.0f;
        gait_lat  = 0.0f;
        gait_zoff = 0.0f;
        mode_want = STAND;
        pad_link  = 0u;
        pad_stand = 0u;
        pad_stop  = 0u;
    }

    /* ======================================================================
     * 二、跑一个步态周期（内部阻塞约 1 秒）
     * ======================================================================*/
    leg_gait(gait_list, &mode_now, &mode_want);

    gait_cycles++;

    /* 心跳：一个步态周期（1 秒）翻一次 LED */
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_6);

    /* ======================================================================
     * 三、串口打一行状态
     * ======================================================================*/
    {
      char b[120];
      /* ★ 2026-11-28 这一行原来用 %+5.1f 打 v/w，MicroLIB 的浮点 snprintf
       *   在某些链接组合下会返回负数，n>0 不成立 → 整行 cyc 一个字节都发不出去，
       *   表现为「板子在跑但串口只有 [HB]」。改成整数，v/w 放大 10 倍显示。 */
      int  n = snprintf(b, sizeof(b),
                        "cyc=%lu %s %s v=%+d w=%+d L1=%3d,%3d,%3d\r\n",
                        (unsigned long)gait_cycles,
                        (pad_link != 0u) ? "[PAD]" : "[---]",
                        (mode_now == STAND) ? "STD" : "MOV",
                        (int)(gait_v * 10.0f),
                        (int)(gait_turn * 10.0f),
                        (int)gait_list[0].deg,
                        (int)gait_list[1].deg,
                        (int)gait_list[2].deg);
      if (n > 0)
      {
        HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);
      }
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */
  /* 手柄链路：接 USART2 接收中断，挂 1 字节非阻塞接收 */
  HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_RESET);

  /*Configure GPIO pin : PE0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
