/* timebase.h -- DWT cevrim sayaci ile mikro saniye zamanlama (kesme icinde de calisir) */
#ifndef TIMEBASE_H
#define TIMEBASE_H

#include <stdint.h>
#include "stm32f1xx.h"

static inline void tb_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}
static inline uint32_t tb_cycles(void) { return DWT->CYCCNT; }
static inline uint32_t tb_us_to_cycles(uint32_t us) { return us * (SystemCoreClock / 1000000u); }
static inline void tb_delay_us(uint32_t us)
{
    uint32_t t0 = DWT->CYCCNT, n = tb_us_to_cycles(us);
    while ((DWT->CYCCNT - t0) < n) { }
}

#endif
