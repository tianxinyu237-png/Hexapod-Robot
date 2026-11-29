/* ===========================================================================
 * app_debug.c —— 调试命令执行（从 main.c 拆出，2026-11-29）
 * ---------------------------------------------------------------------------
 * Debug_Loop() 原来是 main.c 里 583 行的巨型 switch，占了整个文件的 1/3。
 * 它的职责很单纯：从 g_q 队列取一条命令，按 cmd 分派给 leg_pca 去执行，
 * 再往串口吐一行结果。跟步态、手柄解析没有任何关系，所以单独成文件。
 *
 * ★ 这些命令全部绕过 IK、直接写单个舵机 —— 调试的目的就是量真机，
 *   经过 IK 反而把错的腿长参数混进来。
 * =========================================================================*/

#include "main.h"
#include "leg_pca.h"
#include "leg_gait.h"
#include "app_debug.h"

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
