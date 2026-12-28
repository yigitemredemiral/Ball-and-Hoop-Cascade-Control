/* console.h -- USART1 (PA9/PA10) uzerinden FTDI konsolu, kesmeli halka tamponlar */
#ifndef CONSOLE_H
#define CONSOLE_H

#include <stdint.h>
#include <stdbool.h>

void console_init(uint32_t baud);
void console_write(const char *s);
void console_putc(char c);
/* Mini printf: %d %i %u %ld %lu %x %s %c %f %.Nf  (float icin heap/newlib kullanmaz) */
void console_printf(const char *fmt, ...);
/* Bir satir tamamlandiysa buf'a kopyalar ve true doner (CR/LF sonlandirmali). */
bool console_readline(char *buf, uint32_t maxlen);
/* TX tamponu bosalana kadar bekle */
void console_flush(void);

#endif
