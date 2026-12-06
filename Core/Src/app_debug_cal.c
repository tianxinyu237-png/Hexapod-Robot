/* ===========================================================================
 * app_debug_cal.c —— 逐舵机标定命令（从 app_debug.c 拆出，2026-11-29）
 * ---------------------------------------------------------------------------
 * 这是整套调试命令里最"有状态"的一块：改的是持久化到 Flash 的偏移表，
 * 而偏移表直接影响以后每一次 Servo_MoveDeg 的换算。
 *
 * ★ 两条铁律：
 *   1. 改完必须 SAVE（子命令 22），否则复位全丢；
 *   2. 号段复用 —— angle 1~25 是子命令，60~700 是目标 tick，
 *      所以判断顺序必须是「先全局子命令、再跳转、最后单颗微调」，
 *      顺序一乱就会把 tick 值当成子命令吃掉。
 * =========================================================================*/

#include <stdio.h>   /* snprintf */
#include "main.h"
#include "leg_pca.h"
#include "app_debug.h"
#include "app_debug_cal.h"

extern UART_HandleTypeDef huart2;

void DebugCal_Handle(uint8_t id, uint16_t angle)
{
    char    b[96];
    int     n;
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
            return;
        }
        if (sub == 24u)
        {
            cr = Servo_CalLoad();
            n = snprintf(b, sizeof(b), ">>> [CAL] LOAD %s bad=%u\r\n",
                         (cr != 0u) ? "OK" : "EMPTY", (unsigned)g_cal_bad_n);
            HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 300);
            return;
        }
        if (sub == 25u)
        {
            Servo_CalResetAll();
            n = snprintf(b, sizeof(b), ">>> [CAL] RESET ALL -> off=0 dir=0\r\n");
            HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 300);
            return;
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
            /* ★★ 读表是只读操作，一根舵机都没动。吐完就立即交还控制权，
             *   否则会钉在 Debug_Loop 里整整 DBG_IDLE_MS(10 分钟)：
             *   步态停死、cyc 不打、下一条指令也进不来。 */
            dbg_mode  = 0u;
            dbg_dirty = 0u;
            return;
        }
        if (sub == 10u)
        {
            Servo_CalPose();          /* 18 颗全摆到标定姿态（90°） */
            n = snprintf(b, sizeof(b), ">>> [CAL] POSE 18 x 90deg\r\n");
            HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 300);
            return;
        }

        if (cid >= SERVO_NUM)
        {
            n = snprintf(b, sizeof(b), ">>> [CAL] bad id %u\r\n", (unsigned)cid);
            HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);
            return;
        }

        /* ★ 直接跳到指定 tick：子命令只占 1~25，而 tick 从 SERVO_CAL_TICK_MIN 起，
         *   号段不重叠。所以 dbg_angle >= SERVO_CAL_TICK_MIN 一律当成"跳到这个 tick"。
         *   用途：行程跨度大时一次到位，不用敲几十次 +5。
         *   ★ 2026-11-30：上限从硬编码 700 改成 SERVO_CAL_TICK_MAX（现为 512 = 2.50ms），
         *   否则调试台能绕过安全钳位，把舵机顶到机械限位堵转。 */
        if ((dbg_angle >= SERVO_CAL_TICK_MIN) && (dbg_angle <= SERVO_CAL_TICK_MAX))
        {
            Servo_SetTickNow(cid, (uint16_t)dbg_angle);
            n = snprintf(b, sizeof(b), ">>> [CAL] id%u JUMP tick=%u\r\n",
                         (unsigned)cid, (unsigned)dbg_angle);
            HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);
            return;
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
        return;
}
