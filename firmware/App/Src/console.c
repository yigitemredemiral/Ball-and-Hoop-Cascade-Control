/* console.c -- USART1 register seviyesinde surucu (HAL UART modulune gerek yok) */
#include "console.h"
#include "stm32f1xx.h"
#include <stdarg.h>

#define TX_SIZE 2048u   /* 2'nin kuvveti olmali */
#define RX_SIZE 256u

static volatile char     tx_buf[TX_SIZE];
static volatile uint32_t tx_head, tx_tail;
static volatile char     rx_buf[RX_SIZE];
static volatile uint32_t rx_head, rx_tail;

void console_init(uint32_t baud)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;

    /* PA9: AF push-pull 50 MHz (CNF=10, MODE=11) ; PA10: input pull-up (CNF=10, MODE=00) */
    GPIOA->CRH = (GPIOA->CRH & ~(0xFFu << 4)) | (0xBu << 4) | (0x8u << 8);
    GPIOA->ODR |= (1u << 10);

    USART1->CR1 = 0;
    USART1->BRR = (SystemCoreClock + baud / 2u) / baud;   /* APB2 = SYSCLK = 72 MHz */
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;

    NVIC_SetPriority(USART1_IRQn, 1);
    NVIC_EnableIRQ(USART1_IRQn);
}

void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        char c = (char)USART1->DR;              /* DR okumak ORE'yi de temizler */
        uint32_t n = (rx_head + 1u) & (RX_SIZE - 1u);
        if (n != rx_tail) { rx_buf[rx_head] = c; rx_head = n; }
    }
    if ((USART1->CR1 & USART_CR1_TXEIE) && (sr & USART_SR_TXE)) {
        if (tx_tail != tx_head) {
            USART1->DR = (uint8_t)tx_buf[tx_tail];
            tx_tail = (tx_tail + 1u) & (TX_SIZE - 1u);
        } else {
            USART1->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

void console_putc(char c)
{
    uint32_t n = (tx_head + 1u) & (TX_SIZE - 1u);
    if (n == tx_tail) return;                   /* tampon dolu: karakteri at (kontrolu bloklama) */
    tx_buf[tx_head] = c;
    tx_head = n;
    USART1->CR1 |= USART_CR1_TXEIE;
}

void console_write(const char *s)
{
    while (*s) console_putc(*s++);
}

void console_flush(void)
{
    while (tx_tail != tx_head) { }
    while (!(USART1->SR & USART_SR_TC)) { }
}

bool console_readline(char *buf, uint32_t maxlen)
{
    static char     line[96];
    static uint32_t len;
    while (rx_tail != rx_head) {
        char c = rx_buf[rx_tail];
        rx_tail = (rx_tail + 1u) & (RX_SIZE - 1u);
        if (c == '\r' || c == '\n') {
            if (len == 0) continue;
            line[len] = 0;
            uint32_t i;
            for (i = 0; i + 1u < maxlen && i <= len; i++) buf[i] = line[i];
            buf[maxlen - 1u] = 0;
            len = 0;
            return true;
        }
        if (c == 0x08 || c == 0x7F) { if (len) len--; continue; }
        if (len < sizeof(line) - 1u) line[len++] = c;
    }
    return false;
}

/* ---------------- mini printf ---------------- */
static void put_uint(uint32_t v, uint32_t base, int width)
{
    char tmp[12];
    int  n = 0;
    do { uint32_t d = v % base; tmp[n++] = (char)(d < 10 ? '0' + d : 'a' + d - 10); v /= base; } while (v);
    while (width-- > n) console_putc(' ');
    while (n) console_putc(tmp[--n]);
}

static void put_float(float f, int prec)
{
    if (f != f) { console_write("nan"); return; }
    if (f < 0) { console_putc('-'); f = -f; }
    if (f > 4.0e9f) { console_write("inf"); return; }
    float scale = 1.0f;
    for (int i = 0; i < prec; i++) scale *= 10.0f;
    f += 0.5f / scale;                           /* yuvarlama */
    uint32_t ip = (uint32_t)f;
    put_uint(ip, 10, 0);
    if (prec > 0) {
        console_putc('.');
        float fr = f - (float)ip;
        for (int i = 0; i < prec; i++) {
            fr *= 10.0f;
            int d = (int)fr;
            if (d > 9) d = 9;
            console_putc((char)('0' + d));
            fr -= (float)d;
        }
    }
}

void console_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    while (*fmt) {
        char c = *fmt++;
        if (c != '%') { console_putc(c); continue; }
        int width = 0, prec = 3;
        while (*fmt >= '0' && *fmt <= '9') width = width * 10 + (*fmt++ - '0');
        if (*fmt == '.') { fmt++; prec = 0; while (*fmt >= '0' && *fmt <= '9') prec = prec * 10 + (*fmt++ - '0'); }
        if (*fmt == 'l') fmt++;
        c = *fmt++;
        switch (c) {
        case 'd': case 'i': {
            int32_t v = va_arg(ap, int32_t);
            if (v < 0) { console_putc('-'); put_uint((uint32_t)(-v), 10, width ? width - 1 : 0); }
            else put_uint((uint32_t)v, 10, width);
        } break;
        case 'u': put_uint(va_arg(ap, uint32_t), 10, width); break;
        case 'x': put_uint(va_arg(ap, uint32_t), 16, width); break;
        case 's': console_write(va_arg(ap, const char *)); break;
        case 'c': console_putc((char)va_arg(ap, int)); break;
        case 'f': put_float((float)va_arg(ap, double), prec); break;
        case '%': console_putc('%'); break;
        default: break;
        }
    }
    va_end(ap);
}
