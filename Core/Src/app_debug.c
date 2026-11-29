/* ===========================================================================
 * app_debug.c —— 调试命令执行（从 main.c 拆出，2026-11-29）
 * ---------------------------------------------------------------------------
 * Debug_Loop() 原来是 main.c 里 583 行的巨型 switch，占了整个文件的 1/3。
 * 现在按命令性质再分一层：
 *
 *   本文件             队列调度 + 状态机骨架 + 操控类命令（站起/单舵机/存站姿/退出）
 *   app_debug_probe.c  寄存器取证（DUMP / SCAN41 / SWEEP / RANGE）
 *   app_debug_cal.c    逐舵机标定（CAL 的 20 多个子命令）
 *
 * ★ 骨架顺序不能动：急停 -> 超时 -> 取证状态机 -> 出队 -> 静默窗 -> 分派。
 *   尤其是「急停」必须在最前，否则锁着的时候队列还会被执行。
 *
 * ★ 这些命令全部绕过 IK、直接写单个舵机 —— 调试的目的就是量真机，
 *   经过 IK 反而把错的腿长参数混进来。
 * =========================================================================*/

#include "main.h"
#include "leg_pca.h"
#include "leg_gait.h"
#include "app_debug.h"
#include "app_debug_probe.h"
#include "app_debug_cal.h"

/* hi2c1 / huart2 定义在 main.c，main.h 里没有 extern，这里自己声明 */
extern I2C_HandleTypeDef  hi2c1;
extern UART_HandleTypeDef huart2;

/* 下面两个暂时还定义在 main.c（后面几步会搬走） */
extern volatile uint8_t pad_link;
extern GaitServo gait_list[];   /* STAND 命令要先 Gait_StandPose 算好再读回角度 */

/* ---- 调试状态定义（原来这些是 main.c 的 static）---- */
volatile uint8_t  dbg_mode;          /* 1 = 调试模式，步态完全停掉 */
volatile uint8_t  dbg_hold;          /* 1 = 急停锁定，一根线都不动 */
volatile uint32_t dbg_hold_tick;     /* ★ 最后一次急停的时刻（判断静默窗） */
volatile uint8_t  dbg_cmd;           /* 待执行的命令 */
volatile uint8_t  dbg_servo;         /* 0~17 */
volatile uint16_t dbg_angle;         /* 0~270（3 屋坐机范围）*/
volatile uint8_t  dbg_dirty;         /* 1 = 有新命令待执行 */
volatile uint32_t dbg_tick;          /* 最后一次收到调试包的时刻 */
volatile uint8_t  dbg_last_srv;      /* 最近一次动过的舵机（打印用） */
volatile uint16_t dbg_last_ang;      /* 最近一次写过的角度（打印用） */
volatile uint8_t  hb_req    = 0u;    /* 收到 0x08 -> 主循环回一句 [HB] */
volatile uint32_t g_dbg_over = 0u;

DbgJob g_q[DBG_Q_N];
volatile uint8_t g_q_wr = 0u, g_q_rd = 0u;

/* ---- Debug_Loop 本体 ---- */
void Debug_Loop(void)
{
    uint8_t k;
    static uint8_t  halt_n;             /* 急停心跳计数 */
    static uint32_t halt_tick;          /* 上次急停心跳时刻 */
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

    /* 取证类命令的跨轮状态机（通道扫描 / 行程扫描）在这里推进 */
    DebugProbe_Tick();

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
        case DBG_RANGE:   DebugProbe_StartRange(dbg_servo); break;
        case DBG_CAL:     DebugCal_Handle(dbg_servo, dbg_angle); break;
        case DBG_SCAN41:  DebugProbe_Scan41(); break;
        case DBG_SWEEP:   DebugProbe_StartSweep((dbg_servo == 0u) ? 0u : 1u); break;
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

        case DBG_DUMP:    DebugProbe_Dump(); break;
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
