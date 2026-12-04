#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include "esp_err.h"

#define MOTOR_DEFAULT_GPIO      3       /* Pin PWM para el motor de la banda */
#define MOTOR_PWM_FREQ_HZ       25000U  /* 25 kHz (>= 20 kHz, ultrasónico) */
#define MOTOR_PWM_RES_BITS      10U     /* Resolución de 10 bits (0..1023) */
#define MOTOR_PWM_MAX_DUTY      ((1U << MOTOR_PWM_RES_BITS) - 1U)
#define MOTOR_DEFAULT_DUTY_PCT  15U     /* Ciclo útil inicial del 15 % */

typedef struct {
    int      gpio_num;
    uint32_t freq_hz;
    uint8_t  resolution_bits;
    uint8_t  duty_percent;
    uint32_t duty_counts;
    uint32_t max_counts;
} MotorConfig_t;

esp_err_t Motor_Init(int gpio_num);
esp_err_t Motor_SetDutyPercent(uint8_t percent);
uint8_t   Motor_GetDutyPercent(void);
void      Motor_GetConfig(MotorConfig_t *out_cfg);

#endif /* MOTOR_H */
