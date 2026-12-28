/* as5600.c -- AS5600 magnetic angle sensor, software (bit-bang) I2C on PB6 (SCL) / PB7 (SDA).
 * Software I2C because the hardware I2C of the F103 was unreliable with module pull-ups
 * in an earlier project. Half period 1 us -> about 300 kHz, one angle read ~120 us. */
#include "as5600.h"
#include "timebase.h"
#include "stm32f1xx.h"

#define ADDR        0x36u
#define REG_STATUS  0x0Bu
#define REG_RAW     0x0Cu
#define REG_AGC     0x1Au

#define SCL_HI()  (GPIOB->BSRR = (1u << 6))
#define SCL_LO()  (GPIOB->BRR  = (1u << 6))
#define SDA_HI()  (GPIOB->BSRR = (1u << 7))
#define SDA_LO()  (GPIOB->BRR  = (1u << 7))
#define SCL_IN()  ((GPIOB->IDR >> 6) & 1u)
#define SDA_IN()  ((GPIOB->IDR >> 7) & 1u)

static uint32_t half_us = 1u;
static bool     stuck;
static uint32_t errs;

static void dly(void) { tb_delay_us(half_us); }

static void scl_release(void)
{
    SCL_HI();
    uint32_t t0 = tb_cycles(), to = tb_us_to_cycles(500u);
    while (!SCL_IN()) if ((tb_cycles() - t0) > to) { stuck = true; return; }
}

static void bus_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    GPIOB->BSRR = (1u << 6) | (1u << 7);
    /* PB6, PB7: open-drain output 50 MHz (CNF=01, MODE=11) */
    GPIOB->CRL = (GPIOB->CRL & ~(0xFFu << 24)) | (0x7u << 24) | (0x7u << 28);
    dly();
    for (int i = 0; i < 9 && !SDA_IN(); i++) { SCL_LO(); dly(); scl_release(); dly(); }
    SCL_LO(); dly(); SDA_LO(); dly(); scl_release(); dly(); SDA_HI(); dly();
}

static void start(void) { SDA_HI(); scl_release(); dly(); SDA_LO(); dly(); SCL_LO(); dly(); }
static void stop(void)  { SDA_LO(); dly(); scl_release(); dly(); SDA_HI(); dly(); }

static bool wbyte(uint8_t b)
{
    for (int i = 7; i >= 0; i--) {
        if (b & (1u << i)) SDA_HI(); else SDA_LO();
        dly(); scl_release(); dly(); SCL_LO();
    }
    SDA_HI(); dly(); scl_release(); dly();
    bool ack = !SDA_IN();
    SCL_LO(); dly();
    return ack;
}

static uint8_t rbyte(bool ack)
{
    uint8_t b = 0;
    SDA_HI();
    for (int i = 0; i < 8; i++) {
        dly(); scl_release(); dly();
        b = (uint8_t)((b << 1) | SDA_IN());
        SCL_LO();
    }
    if (ack) SDA_LO(); else SDA_HI();
    dly(); scl_release(); dly(); SCL_LO(); SDA_HI(); dly();
    return b;
}

static bool fail(void)
{
    stop();
    errs++;
    if (stuck) { stuck = false; bus_init(); }
    return false;
}

static bool read_regs(uint8_t reg, uint8_t *buf, int n)
{
    stuck = false;
    start();
    if (!wbyte(ADDR << 1)) return fail();
    if (!wbyte(reg)) return fail();
    start();                                  /* repeated start */
    if (!wbyte((ADDR << 1) | 1u)) return fail();
    for (int i = 0; i < n; i++) buf[i] = rbyte(i + 1 < n);
    stop();
    if (stuck) return fail();
    return true;
}

void as5600_init(void) { bus_init(); }

bool as5600_present(void)
{
    stuck = false;
    start();
    bool ack = wbyte(ADDR << 1);
    stop();
    return ack && !stuck;
}

bool as5600_read_raw(uint16_t *raw)
{
    uint8_t b[2];
    if (!read_regs(REG_RAW, b, 2)) return false;
    *raw = (uint16_t)(((b[0] & 0x0Fu) << 8) | b[1]);
    return true;
}

uint8_t as5600_status(void)
{
    uint8_t b = 0;
    read_regs(REG_STATUS, &b, 1);
    return b;
}

uint16_t as5600_agc(void)
{
    uint8_t b = 0;
    read_regs(REG_AGC, &b, 1);
    return b;
}

uint16_t as5600_magnitude(void)
{
    uint8_t b[2] = {0, 0};
    read_regs(0x1Bu, b, 2);
    return (uint16_t)(((b[0] & 0x0Fu) << 8) | b[1]);
}

uint32_t as5600_errors(void) { return errs; }
