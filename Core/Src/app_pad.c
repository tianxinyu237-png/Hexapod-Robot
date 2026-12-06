/* ===========================================================================
 * app_pad.c —— 手柄包解析 + UART 接收（从 main.c 拆出，2026-11-29）
 * ---------------------------------------------------------------------------
 * 为什么单独一个文件：这段是唯一跑在中断上下文里的业务逻辑
 * （UART RxCplt / Error 回调 -> Pad_FeedByte）。它必须无条件地快、
 * 不能阻塞、不能调用任何可能重入的东西。混在 main.c 里跟启动流程、
 * 步态编排搅在一起，改别的地方很容易顺手把这里弄坏。
 *
 * ★ 两个回调缺一不可：
 *   RxCplt 负责「收一个字节 -> 喂状态机 -> 立刻重新挂上中断」；
 *   Error  负责「清 ORE/FE/NE/PE + 重新挂上」，没有它 UART 一出错
 *           就永久不认任何命令，只能复位（2026-11-25 排查确认）。
 * =========================================================================*/

#include "main.h"
#include "leg_pca.h"
#include "app_debug.h"
#include "app_pad.h"

/* hi2c1 / huart1 / huart2 定义在 main.c，main.h 里没有 extern，这里自己声明 */
extern UART_HandleTypeDef huart2;   /* 有线：CH340 */
extern UART_HandleTypeDef huart1;   /* 无线：ESP32 */

/* ---- 手柄链路（串口 16 字节包）---- */
#define PAD_PKT_SIZE   16u


/* ---- 每路一份接收上下文 ----
 * ★ 必须分开：两路同时接收时，共享 rx_buf/rx_len 会互相「续包」，
 *   导致校验必失败、两路一起丢。详见知识库 §7 坑表第一条。 */
typedef struct
{
    uint8_t buf[PAD_PKT_SIZE];   /* 组包缓冲 */
    uint8_t len;                 /* 已收字节数 */
    uint8_t target;              /* 本包应凑满的长度（16 或 8） */
} PadRxCtx;

static uint8_t  rx_byte;                     /* USART2 落地的字节 */
static uint8_t  rx_byte1;                    /* USART1 落地的字节 */
static PadRxCtx ctx_wire;                    /* 有线：CH340 */
static PadRxCtx ctx_wifi;                    /* 无线：ESP32 */

volatile float pad_nx, pad_nw;    /* 归一化 -1..1：前后 / 转向 */
volatile float pad_ny, pad_bh;    /* ★ 2026-11-28：横移 / 机身升降 */
volatile float pad_spd;           /* 0..1 速度系数 */
volatile uint8_t pad_stop;          /* 1 = 手柄按了急停（A） */
volatile uint8_t pad_stand;         /* 1 = 手柄按了站立撑起（X） */

/* 摇杆死区。XInput 的摇杆归中时不是精确 0，实测能漂 ±300~±1500，
 * 对应归一化 ±0.01~±0.05。没有死区的话：
 *   gait_v = pad_nx * 20 * spd 永远不等于 0.0f
 *   -> leg_gait 里 (gait_v == 0.0f) 判不出来 -> gait_hold 永远不清零
 *   -> 上电后六条腿一直原地迈步，看着像"失控"。
 * 0.08 对应 raw ±2600，推杆过一半才有输出，手感也不钝。 */
#define PAD_DEADZONE   0.08f
#define PAD_DZ(x)      (((x) > -PAD_DEADZONE && (x) < PAD_DEADZONE) ? 0.0f : (x))
volatile uint32_t pad_tick;          /* 最后一次收到好包的时刻 */
volatile uint8_t  pad_link;                 /* 1 = 链路正常（非 static：app_debug.c 也要读） */

volatile uint32_t        g_uart_err = 0u;   /* UART 出错次数（两路合计，main 打印 [HB] 时读） */

static void Pad_FeedByte(PadRxCtx *c, uint8_t b)
{
    uint8_t i, chk;
    int16_t v;

    /* 第 0 字节：必须是 'H' */
    if (c->len == 0u)
    {
        if (b == (uint8_t)'H') { c->buf[c->len++] = b; }
        return;
    }

    /* 第 1 字节：必须是 'X'；如果是 'H' 就当成新帧头再来 */
    if (c->len == 1u)
    {
        if (b == (uint8_t)'X')      { c->buf[c->len++] = b; }
        else if (b != (uint8_t)'H') { c->len = 0u; }
        return;
    }

    c->buf[c->len++] = b;

    /* ★ 第 3 字节（version）到了才知道这包多长：
     *   0x01 = 手柄包 16 字节
     *   0x02 = 调试包  8 字节
     * 两种包共用一个状态机，按 'H''X' 对齐的机制完全没变。 */
    if (c->len == 3u)
    {
        if      (c->buf[2] == 0x01u) { c->target = PAD_PKT_SIZE; }
        else if (c->buf[2] == 0x02u) { c->target = DBG_PKT_SIZE; }
        else                         { c->len = 0u; return; }   /* 不认识的版本，丢 */
    }
    if (c->len < c->target) { return; }

    /* 凑满，校验 */
    chk = 0u;
    for (i = 0u; i < (uint8_t)(c->target - 1u); i++) { chk ^= c->buf[i]; }

    if (chk == c->buf[c->target - 1u])
    {
        if (c->buf[2] == 0x01u)
        {
            /* ---------- 手柄包 ---------- */
            v = (int16_t)((uint16_t)c->buf[5] | ((uint16_t)c->buf[6] << 8));
            pad_nx = PAD_DZ((float)v / 32767.0f);      /* 带死区 */

            v = (int16_t)((uint16_t)c->buf[9] | ((uint16_t)c->buf[10] << 8));
            pad_nw = PAD_DZ((float)v / 32767.0f);      /* 带死区 */

            /* ★ 2026-11-28：这两个字段以前收进来直接扔了（协议注释写着
             *   「本固件未用」），现在接上：vy 走横移，body 走机身升降。 */
            v = (int16_t)((uint16_t)c->buf[7] | ((uint16_t)c->buf[8] << 8));
            pad_ny = PAD_DZ((float)v / 32767.0f);      /* 横移，带死区 */

            v = (int16_t)((uint16_t)c->buf[11] | ((uint16_t)c->buf[12] << 8));
            pad_bh = PAD_DZ((float)v / 32767.0f);      /* 机身升降，带死区 */

            pad_spd   = (float)c->buf[13] / 255.0f;
            pad_stop  = ((c->buf[4] & 0x01u) != 0u) ? 1u : 0u;   /* bit0 A  急停 */
            pad_stand = ((c->buf[4] & 0x08u) != 0u) ? 1u : 0u;   /* bit3 X  站立撑起 */

            pad_tick = HAL_GetTick();
            pad_link = 1u;

            /* ★ 只有"真的操作了"才算指令：摇杆出死区，或按了任意一个键。
             *   bridge 不管有没有人操作都按 50Hz 发居中包（相当于心跳），
             *   那不算指令 —— 否则一开 bridge 机器人就自己撑起来，
             *   违背"上电保持原状、等指令再动"。 */
            if ((pad_nx != 0.0f) || (pad_nw != 0.0f) || (pad_ny != 0.0f) || (c->buf[4] != 0u))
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
            if (c->buf[3] == DBG_STOP)
            {
                g_servo_abort = 1u;
                dbg_hold      = 1u;
                dbg_hold_tick = HAL_GetTick();      /* 记时刻 -> 开静默窗 */
            }
            else if ((c->buf[3] == DBG_ALL_90) ||
                     (c->buf[3] == DBG_SET_ONE) ||
                     (c->buf[3] == DBG_CAL) ||
                     (c->buf[3] == DBG_EXIT))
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
            if (c->buf[3] == DBG_HB)
            {
                hb_req = 1u;
                c->len = 0u;
                return;
            }

            /* ★ 入队：不再覆盖上一条。真正满了才计 ovf */
            {
                uint8_t nw = (uint8_t)((g_q_wr + 1u) % DBG_Q_N);
                if (nw == g_q_rd) { g_dbg_over++; }
                else
                {
                    g_q[g_q_wr].cmd   = c->buf[3];
                    g_q[g_q_wr].servo = c->buf[4];
                    /* ★ 角度升到 16 位：低字节 在 byte5，高字节 在 byte6（原“保留”位）。
                     *   旧版 bridge 把 byte6 写 0，所以向下兼容。 */
                    g_q[g_q_wr].angle = (uint16_t)c->buf[5] | ((uint16_t)c->buf[6] << 8);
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
                /* ★ 局部变量改名 c → cmd：函数参数就叫 c（PadRxCtx*），
                 *   原来这里叫 c 会跟指针同名，编译直接报
                 *   "member reference type 'uint8_t' is not a pointer"。 */
                uint8_t  cmd = c->buf[3];
                uint16_t ang = (uint16_t)c->buf[5] | ((uint16_t)c->buf[6] << 8);

                /* ★★ 2026-11-29：只读命令一律不接管。
                 *   问活着没（DBG_HB）、续超时（DBG_PING）、读标定表（DBG_CAL+23）
                 *   这三种一个舵机都不动，但以前照样置 dbg_dirty -> 主循环钉在
                 *   Debug_Loop 里整整 DBG_IDLE_MS(10 分钟) 出不来：步态停死、
                 *   gait_cycles 不涨、cyc 一个字不发、串口只剩 [HB]。
                 *   bridge 每秒发 DBG_HB，网页每次连上 WS 还自动发一条
                 *   DBG_CAL+sub23 拉标定 —— 两件事加起来就是"板子像死了"。 */
                if ((cmd == DBG_HB) || (cmd == DBG_PING) || ((cmd == DBG_CAL) && (ang == 23u)))
                {
                    if (cmd == DBG_PING) { dbg_tick = HAL_GetTick(); }   /* 只续超时 */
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

    c->len = 0u;    /* 不管校验过没过都重新对齐 */
}

/* ============================================================================
 * 挂上第一个字节的接收中断。第一次必须由主循环主动调用一次，
 * 之后每收一个字节就在 RxCplt 里自己重新挂 —— 这是 HAL 的规矩。
 * ==========================================================================*/
void Pad_Start(void)
{
    /* 上下文清零再挂：万一以后加了「掉线重连」的重新调用，不清零会带着半截包继续 */
    ctx_wire.len = 0u;
    ctx_wifi.len = 0u;

    (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1);    /* 有线 */
    (void)HAL_UART_Receive_IT(&huart1, &rx_byte1, 1);   /* 无线 */
}

/* ---- HAL 弱函数覆盖 ---- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        Pad_FeedByte(&ctx_wire, rx_byte);
        HAL_UART_Receive_IT(&huart2, &rx_byte, 1);   /* 立刻重新挂上 */
    }
    else if (huart->Instance == USART1)
    {
        Pad_FeedByte(&ctx_wifi, rx_byte1);
        HAL_UART_Receive_IT(&huart1, &rx_byte1, 1);  /* 立刻重新挂上 */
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

        ctx_wire.len = 0u;  /* 丢掉半截帧，别让解析状态机卡在错位的字节上 */
        (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    }
    else if (huart->Instance == USART1)
    {
        g_uart_err++;

        __HAL_UART_CLEAR_OREFLAG(huart);
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        huart->RxState   = HAL_UART_STATE_READY;

        ctx_wifi.len = 0u;
        (void)HAL_UART_Receive_IT(&huart1, &rx_byte1, 1);
    }
}
