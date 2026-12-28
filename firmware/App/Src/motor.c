/* motor.c -- TB6612FNG channel A. TIM3 is set up by CubeMX as 72 MHz / 3600 = 20 kHz PWM (CH1 = PA6). */
#include "motor.h"
#include "app_config.h"
#include "main.h"

extern TIM_HandleTypeDef htim3;

#define PIN_IN1   GPIO_PIN_12   /* GPIOB */
#define PIN_IN2   GPIO_PIN_14   /* GPIOB */
#define PIN_STBY  GPIO_PIN_1    /* GPIOB */

static int inv;

void motor_init(void)
{
    GPIOB->BRR = PIN_IN1 | PIN_IN2 | PIN_STBY;
    TIM3->CCR1 = 0;
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    TIM3->CCMR1 &= ~TIM_CCMR1_OC1PE;    /* CCR writes take effect at once */
}

void motor_enable(int en)
{
    if (en) GPIOB->BSRR = PIN_STBY;
    else  { TIM3->CCR1 = 0; GPIOB->BRR = PIN_STBY; }
}

void motor_set_invert(int i) { inv = i ? 1 : 0; }
int  motor_get_invert(void)  { return inv; }

void motor_set(float duty)
{
    if (duty >  DUTY_MAX) duty =  DUTY_MAX;
    if (duty < -DUTY_MAX) duty = -DUTY_MAX;
    if (inv) duty = -duty;
    uint32_t top = TIM3->ARR + 1u;
    if (duty >= 0.0f) { GPIOB->BSRR = PIN_IN1; GPIOB->BRR = PIN_IN2; }
    else              { GPIOB->BRR = PIN_IN1; GPIOB->BSRR = PIN_IN2; duty = -duty; }
    TIM3->CCR1 = (uint32_t)(duty * (float)top + 0.5f);
}
