/* ===========================================================================
 * app_fault.c —— 故障现场抓取（从 main.c 拆出，2026-11-29）
 * ---------------------------------------------------------------------------
 * 为什么单独一个文件：这段是全程寄存器轮询、不走 HAL、不调用任何应用层
 * 全局量。它必须能在「别的模块已经崩了」的情况下照常工作，混在 main.c 里
 * 既占地方，又容易被主循环的改动牵连（比如不小心引了 printf）。
 *
 * 入口只有 Fault_Report()，声明留在 main.h —— stm32f4xx_it.c 的五个异常
 * 处理函数都 include main.h 直接调它。
 * =========================================================================*/

#include "main.h"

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
