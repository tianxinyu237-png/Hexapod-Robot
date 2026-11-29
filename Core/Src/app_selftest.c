/* ===========================================================================
 * app_selftest.c —— 上电自检 / 总线上电诊断（从 main.c 拆出，2026-11-29）
 * ---------------------------------------------------------------------------
 * 装三样东西：
 *   1. 精简版 PCA9685 裸驱动（PCA_Write/Init/SetAngle/Read + UART_Printf_Byte）
 *      —— 由 PCA_SELFTEST 开关控制，为 0 时整段不编译
 *   2. I2C_ScanPrint()：上电挨个问 0x40~0x47，看第二块 PCA9685 在不在
 *   3. SelfTest_Sweep()：第 5 关那套「写入 + 读回 + 两轮扫角」
 *
 * ★ 为什么单独一个文件：这三样都是「调试期才需要」的东西，
 *   平时一次都不跑（PCA_SELFTEST = 0），却占了 main.c 两百多行。
 *   它们的共同点是都用裸 I2C + 裸 UART，不能跟 leg_pca.c 那套带标定的
 *   驱动混着跑（两份驱动同时活着就分不清谁在控舵机）。
 * =========================================================================*/

#include "main.h"
#include "app_selftest.h"

/* hi2c1 / huart2 定义在 main.c，main.h 里没有 extern，这里自己声明 */
extern I2C_HandleTypeDef  hi2c1;
extern UART_HandleTypeDef huart2;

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
void I2C_ScanPrint(void)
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
 * 第 5 关那套自检：写寄存器 -> 读回 -> 两轮扫角（±60° 和全行程）
 * PCA_SELFTEST = 0 时整个函数体空掉，调用它没有任何副作用。
 * ==========================================================================*/
void SelfTest_Sweep(void)
{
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
#endif
}
