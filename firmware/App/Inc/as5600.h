/* as5600.h -- AS5600 over software I2C on PB6 (SCL) / PB7 (SDA) */
#ifndef AS5600_H
#define AS5600_H

#include <stdint.h>
#include <stdbool.h>

void     as5600_init(void);
bool     as5600_present(void);
bool     as5600_read_raw(uint16_t *raw);     /* 0..4095, ~120 us */
uint8_t  as5600_status(void);                /* bit5 MD (magnet detected), bit4 ML (too weak), bit3 MH (too strong) */
uint16_t as5600_agc(void);
uint16_t as5600_magnitude(void);   /* CORDIC magnitude, 12 bit */
uint32_t as5600_errors(void);

#endif
