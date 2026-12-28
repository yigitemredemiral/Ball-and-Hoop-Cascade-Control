/* motor.h -- TB6612FNG channel A */
#ifndef MOTOR_H
#define MOTOR_H

void  motor_init(void);
void  motor_enable(int en);
void  motor_set(float duty);    /* -1..1, sign = direction */
void  motor_set_invert(int inv);
int   motor_get_invert(void);

#endif
