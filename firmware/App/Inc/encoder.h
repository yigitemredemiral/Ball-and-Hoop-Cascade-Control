/* encoder.h -- motor encoder: A = PB6, B = PB7, edges decoded in software (see encoder.c) */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

void     encoder_init(void);
void     encoder_irq(void);      /* called from EXTI9_5_IRQHandler */
int32_t  encoder_count(void);    /* 2 counts per electrical cycle */
float    encoder_speed(void);    /* counts per second, signed */
unsigned encoder_pins(void);     /* bit1 = A, bit0 = B */

#endif
