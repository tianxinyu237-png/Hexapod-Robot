/* ===========================================================================
 * app_debug_probe.c —— 寄存器取证类调试命令（从 app_debug.c 拆出，2026-11-29）
 * ---------------------------------------------------------------------------
 * 这几个命令原来占 Debug_Loop 的 switch 里 220 多行，而且跟"操控舵机"的
 * 命令混在一起。它们的性质完全不同：**只跟 PCA9685 寄存器打交道**，
 * 不看 s_port 映射表、不算 IK、不需要知道腿长。
 *
 * 拿去排查问题的典型顺序是：
 *   DUMP    先看 MODE1/PRESCALE 对不对、18 路 OFF 寄存器写没写进去
 *   SCAN41  0x41 整块读回来，验证第二块板在不在、通道有没有错位
 *   SWEEP   怀疑映射表本身错位时，绕开它逐通道扫，让人肉眼看是哪个舵机动
 *   RANGE   单颗舵机的真实行程：tick 150->600 一格一格推，记下从哪步开始动
 * =========================================================================*/

#include <stdio.h>   /* snprintf */
#include "main.h"
#include "leg_pca.h"
#include "app_debug.h"
#include "app_debug_probe.h"

extern I2C_HandleTypeDef  hi2c1;
extern UART_HandleTypeDef huart2;

/* ---- SWEEP / RANGE 跨轮状态机 ---- */
static uint8_t  sw_on, sw_board, sw_ch, sw_ph;   /* 通道扫描 */
static uint32_t sw_t;
static uint8_t  rg_on, rg_id, rg_step;           /* 行程扫描 */
static uint32_t rg_t;

/* ============================================================================
 * 每轮推进：SWEEP 和 RANGE 两个状态机（原来是 Debug_Loop 里两段独立的 if）
 * ==========================================================================*/
void DebugProbe_Tick(void)
{
    char b[96];
    int  n;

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

        n = snprintf(b, sizeof(b), "[RNG] %s ch%u tick=%u deg_eq=%d\r\n",
                     (pa == PCA2_ADDR) ? "0x41" : "0x40", (unsigned)pc,
                     (unsigned)tk,
                     /* ★ tick < 184 时换算出来是负数（舵机在 0° 以下），
                      *   原来强转 unsigned 会打成 4294967272 这种天文数字，
                      *   排查时还以为寄存器读错了。这里保留有符号。 */
                     (int)(((int)tk - 184) * 180 / 246));
        HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);

        rg_step++;
        rg_t = HAL_GetTick();
        if (rg_step > 30u) { rg_on = 0u; }
    }
    dbg_tick = HAL_GetTick();
    }   /* if (rg_on) */
}

/* ============================================================================
 * 启动通道扫描
 * ==========================================================================*/
void DebugProbe_StartSweep(uint8_t board)
{
    char b[96];
    int  n;

    sw_board = (board == 0u) ? 0u : 1u;
    sw_ch    = 0u;
    sw_ph    = 0u;
    sw_on    = 1u;
    sw_t     = HAL_GetTick();
    n = snprintf(b, sizeof(b), ">>> SWEEP START %s (ch0..ch15)\r\n",
                 sw_board ? "0x41" : "0x40");
    if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200); }
}

/* ============================================================================
 * 启动单通道行程扫描
 * ==========================================================================*/
void DebugProbe_StartRange(uint8_t id)
{
    char b[96];
    int  n;

    if (id < SERVO_NUM)
    {
        rg_id   = id;
        rg_step = 0u;
        rg_on   = 1u;
        rg_t    = HAL_GetTick();
        n = snprintf(b, sizeof(b), ">>> RANGE START id%u (每步73us, 共9秒)\r\n",
                     (unsigned)rg_id);
        HAL_UART_Transmit(&huart2, (uint8_t *)b, (uint16_t)n, 200);
    }
}

/* ============================================================================
 * 0x41 的 16 通道 LED 块一次读全
 * ==========================================================================*/
void DebugProbe_Scan41(void)
{
    char b[96];
    int  n;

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
        return;
}

/* ============================================================================
 * 两块 PCA9685 寄存器全量回读（最常用的排障入口）
 * ==========================================================================*/
void DebugProbe_Dump(void)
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
        return;
}
