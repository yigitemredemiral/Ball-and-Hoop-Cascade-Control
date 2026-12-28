/* encoder.c -- motor encoder with a 3 pole-pair magnet on a sensor made for 11 pole pairs.
 * A (PB6) and B (PB7) are only about 25 deg apart instead of 90, so the timer's quadrature
 * mode miscounts. Measured edges in one electrical cycle (A rise = 0 deg, in time order):
 *   forward : A rise 0, B rise   3, B fall 144, A fall 190
 *   backward: A rise 0, B rise  56, A fall 187, B fall 195
 * Direction: at the A fall from the level of B, at the A rise from how late B follows.
 * One count per A edge, 2 counts per cycle. Both edges interrupt (EXTI6/7), time = DWT. */
#include "encoder.h"
#include "timebase.h"
#include "stm32f1xx.h"

#define LATE(lag, ref)  ((lag) > (ref) / 8u)     /* between 3/170 and 56/170 of a half cycle */
#define IDLE_CYC        (SystemCoreClock / 2u)   /* no edge for 0.5 s: standing still */

static volatile int32_t  cnt;
static volatile int32_t  dir;                    /* direction of the last count */
static volatile uint32_t t_c[3];                 /* times of the last three counts, newest first */
static volatile uint32_t n_same;                 /* consecutive counts in the same direction */
static volatile uint32_t idle = 1;
static uint8_t  a, b, pend;
static int32_t  rise_dir;
static uint32_t t_rise, t_fall, lag;

static void count(int32_t d, uint32_t t)
{
    n_same = (d == dir && !idle) ? n_same + 1u : 1u;
    dir = d; cnt += d;
    t_c[2] = t_c[1]; t_c[1] = t_c[0]; t_c[0] = t;
    idle = 0;
}

void encoder_irq(void)
{
    uint32_t t = tb_cycles();
    EXTI->PR = (1u << 6) | (1u << 7);
    uint32_t in = GPIOB->IDR;
    uint8_t na = (in >> 6) & 1u, nb = (in >> 7) & 1u;

    if (na != a) {
        a = na;
        if (na) {
            uint32_t was_b = b;
            t_rise = t; lag = 0;
            if (was_b) { pend = 0; rise_dir = 1; count(1, t); }
            else pend = 1;                       /* decided when B rises */
        } else {
            if (pend) pend = 0;                  /* B never followed: A turned back, net zero */
            else {
                if (rise_dir == 1 && LATE(lag, t - t_rise)) cnt -= 2;    /* that rise was backward */
                count(nb ? -1 : 1, t);
            }
            t_fall = t;
        }
    }
    if (nb != b) {
        b = nb;
        if (nb && pend) {
            pend = 0;
            lag = t - t_rise;
            rise_dir = (idle || !LATE(lag, t_rise - t_fall)) ? 1 : -1;
            count(rise_dir, t);
        }
    }
}

void encoder_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;
    (void)RCC->APB2ENR;
    /* PB6, PB7: floating input (CNF=01, MODE=00), never driven */
    GPIOB->CRL = (GPIOB->CRL & ~(0xFFu << 24)) | (0x4u << 24) | (0x4u << 28);
    AFIO->EXTICR[1] = (AFIO->EXTICR[1] & ~0xFF00u) | 0x1100u;       /* EXTI6, EXTI7 = port B */
    EXTI->RTSR |= (1u << 6) | (1u << 7);
    EXTI->FTSR |= (1u << 6) | (1u << 7);
    uint32_t in = GPIOB->IDR;
    a = (in >> 6) & 1u; b = (in >> 7) & 1u;
    pend = 0; rise_dir = 0; cnt = 0; dir = 0; idle = 1;
    EXTI->PR   = (1u << 6) | (1u << 7);
    EXTI->IMR |= (1u << 6) | (1u << 7);
    NVIC_SetPriority(EXTI9_5_IRQn, 0);           /* above the control loop: edge order matters */
    NVIC_EnableIRQ(EXTI9_5_IRQn);
}

int32_t encoder_count(void) { return cnt; }

/* counts per second. Over a full cycle when possible (cancels the unequal high and low times). */
float encoder_speed(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    uint32_t now = tb_cycles(), t0 = t_c[0], t1 = t_c[1], t2 = t_c[2], n = n_same;
    int32_t  d = dir;
    if (!idle && now - t0 > IDLE_CYC) idle = 1;
    uint32_t still = idle;
    if (!pm) __enable_irq();
    if (still || n < 2u) return 0.0f;            /* just started or just reversed */
    float per = (n >= 3u) ? 0.5f * (float)(t0 - t2) : (float)(t0 - t1);
    float el  = (float)(now - t0);
    if (el > 1.3f * per) per = el;               /* slowing down: the next edge is overdue */
    return (float)d * (float)SystemCoreClock / per;
}

unsigned encoder_pins(void) { uint32_t i = GPIOB->IDR; return (unsigned)((((i >> 6) & 1u) << 1) | ((i >> 7) & 1u)); }
