/**
 * @file	bsp_dwt.c
 * @author  Wang Hongxi
 * @author modified by Neo with annotation
 * @version V1.1.0
 * @date    2022/3/8
 * @brief
 */

#include "bsp_dwt.h"
#include <stddef.h>

static uint32_t CPU_FREQ_Hz, CPU_FREQ_Hz_us;
static uint32_t last_cycle;
static uint64_t elapsed_cycles;

/* Sample at least once per CYCCNT wrap. Task and ISR callers share this clock. */
static uint64_t DWT_UpdateCycles(uint32_t *sample)
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = DWT->CYCCNT;
    elapsed_cycles += (uint32_t)(now - last_cycle);
    last_cycle = now;
    const uint64_t total = elapsed_cycles;
    __set_PRIMASK(irq);

    if (sample) *sample = now;
    return total;
}

void DWT_Init(uint32_t CPU_Freq_mHz)
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    CPU_FREQ_Hz = CPU_Freq_mHz * 1000000u;
    CPU_FREQ_Hz_us = CPU_Freq_mHz;
    last_cycle = 0;
    elapsed_cycles = 0;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __set_PRIMASK(irq);
}

float DWT_GetDeltaT(uint32_t *cnt_last)
{
    uint32_t now;
    DWT_UpdateCycles(&now);
    const uint32_t delta = now - *cnt_last;
    *cnt_last = now;
    return (float)delta / (float)CPU_FREQ_Hz;
}

double DWT_GetDeltaT64(uint32_t *cnt_last)
{
    uint32_t now;
    DWT_UpdateCycles(&now);
    const uint32_t delta = now - *cnt_last;
    *cnt_last = now;
    return (double)delta / (double)CPU_FREQ_Hz;
}

void DWT_SysTimeUpdate(void)
{
    DWT_UpdateCycles(NULL);
}

float DWT_GetTimeline_s(void)
{
    return (float)DWT_GetTimeline_us() * 1e-6f;
}

float DWT_GetTimeline_ms(void)
{
    return (float)DWT_GetTimeline_us() * 1e-3f;
}

uint64_t DWT_GetTimeline_us(void)
{
    return DWT_UpdateCycles(NULL) / CPU_FREQ_Hz_us;
}

void DWT_Delay(float Delay)
{
    uint32_t tickstart = DWT->CYCCNT;
    float wait         = Delay;

    while ((float)(DWT->CYCCNT - tickstart) < wait * (float)CPU_FREQ_Hz)
        ;
}
