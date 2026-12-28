/*
 * app_config.h  --  EE407 Ball and Hoop: pins, constants, default parameters
 *
 * Motor  : 12 V geared DC motor, 175 rpm, with quadrature encoder
 * Sensor : USE_ENCODER 1 = motor encoder (EXTI, software decoder), 0 = AS5600 on the hoop axis (software I2C)
 * Driver : TB6612FNG, channel A
 * MCU    : STM32F103C8 "Blue Pill", 72 MHz
 * Link   : FTDI on USART1, 460800 baud (also used by the ST bootloader for flashing)
 *
 * Units inside the firmware: rad, rad/s, s, duty in [-1, 1].
 *
 * Pins
 *   PA6  TIM3_CH1 -> TB6612 PWMA (20 kHz)
 *   PB12 GPIO     -> TB6612 AIN1
 *   PB14 GPIO     -> TB6612 AIN2
 *   PB1  GPIO     -> TB6612 STBY
 *   PB6  EXTI6    <- encoder A   (USE_ENCODER 0: AS5600 SCL)
 *   PB7  EXTI7    <- encoder B   (USE_ENCODER 0: AS5600 SDA)
 *   PA9  USART1_TX -> FTDI RX,  PA10 USART1_RX <- FTDI TX
 *   PC13 LED (active low)
 *   TIM1 update interrupt: 1 kHz control loop (no pins)
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#define FW_VERSION      "ballhoop 1.5"

#define CTRL_HZ         1000u
#define CTRL_DT         (1.0f / (float)CTRL_HZ)
#define UART_BAUD       460800u
#define TLM_DIV         5u          /* telemetry every 5 ticks = 200 Hz */

#define TWO_PI_F        6.28318530718f
#define AS5600_CPR      4096.0f

#define USE_ENCODER     1
#define DEF_CPR         336.0f      /* counts per hoop turn: 3 pole pairs x 2 x 56 (ratio from 9.5 turns, +-1 %) */
#define SENS_FAULT_MS   300u        /* driven but no counts, or saturated against the motion */

/* ---- ball and hoop model (normalised by a, see report Ch. 3) ----
 *   psi'' = -B (psi' - w) - C sin(psi) + E w'
 * linear state for the predictor: x = [psi, z], z = psi' - E w
 *   psi' = z + E w,   z' = -C psi - B z + B (1 - E) w                      */
#define DEF_MB          0.335f      /* b/a  (1/s)   */
#define DEF_MC          82.5f       /* c/a  (1/s^2) */
#define DEF_ME          0.403f      /* e/a          */

/* ---- inner speed loop: duty = ff*wref + Kp*(err + 1/Ti * int err) ---- */
#define DEF_KP          0.106f      /* duty / (rad/s); tuned on the hoop 2026-12-22: K 18 rad/s per duty, tau 95 ms */
#define DEF_TI          0.095f      /* s */
#define DEF_FF          0.0557f     /* duty / (rad/s) = 1 / K */
#define DEF_WF_HZ       40.0f       /* speed estimate low-pass cut-off */
#define DEF_WMAX        13.0f       /* rad/s, hoop speed reference limit (13 rad/s measured at 80 % duty) */
#define DEF_AMAX        300.0f      /* rad/s^2, reference rate limit */

/* ---- outer controllers ---- */
#define DEF_KV          8.0f        /* C1, C2: wref = -Kv psi (- Kth theta) */
#define DEF_KTH         1.0f
#define DEF_K1          6.32f       /* C3 (LQR on [theta, w, psi, psi']), acceleration input */
#define DEF_K2          4.83f
#define DEF_K3          19.49f
#define DEF_K4          4.35f
#define DEF_LPRED       0.030f      /* s, latency used by the predictor (18-28 ms fitted on the setup, 2026-12-22) */
#define DEF_QZ          0.0f        /* rad, quiet zone of the ball gains (0 = off) */
#define DEF_HD          0.0f        /* rad, hold threshold on the ball swing (0 = off) */
#define HOLD_THETA      0.14f       /* rad, C2/C3 hold only this close to the start angle */
#define HIST_N          512u        /* ms of hoop history kept for predictor and extra delay */

/* ---- safety ---- */
#define MEAS_TIMEOUT_MS 250u        /* closed loop stops if no ball measurement */
#define HB_TIMEOUT_MS   1000u       /* any mode stops if the PC is silent */
#define DUTY_MAX        0.95f

#endif
