/* ===========================================================================
 * app_gait.c —— 步态编排与主循环（从 main.c 拆出，2026-11-29）
 * ---------------------------------------------------------------------------
 * 原来的 main.c 里，while(1) 那段有 160 多行：心跳、调试抢占、手柄映射、
 * 跑步态、打状态行全堆在一起。现在收成两个函数：
 *
 *   App_GaitInit()  上电初始化（舵机 -> 腿几何 -> PID -> 归中位）
 *   App_Tick()      一个控制周期，主循环不停调它
 *
 * ★ 调试模式优先级最高：只要收到过调试包，步态就彻底让出控制权，
 *   直到 DBG_EXIT 或超时。这条顺序不能动，否则调单个舵机时六条腿会一起动。
 * =========================================================================*/

#include "main.h"
#include "leg_pca.h"
#include "leg_gait.h"
#include "app_debug.h"
#include "app_pad.h"
#include "app_selftest.h"
#include "app_gait.h"

extern UART_HandleTypeDef huart2;

/* 启动进度打印：卡在哪一步一眼看出来 */
#define TRACE(s)  do { const char _m[] = s; \
                       HAL_UART_Transmit(&huart2, (uint8_t *)_m, sizeof(_m) - 1, 500); } while (0)

/* ---- 步态状态（原来定义在 main.c）---- */
volatile uint8_t mode_now  = STAND;
volatile uint8_t mode_want = STAND;
uint32_t         gait_cycles = 0;
GaitServo        gait_list[SERVO_NUM];

/* ============================================================================
 * 上电初始化
 * ==========================================================================*/
void App_GaitInit(void)
{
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
}

/* ============================================================================
 * 一个控制周期
 * ==========================================================================*/
void App_Tick(void)
{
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
        return;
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
