#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>
#include "esp_err.h"

#define SERVO_DEFAULT_GPIO      2   /* Pin PWM LEDC para el deflector SG90 */
#define SERVO_CLOSED_ANGLE      90U  /* Reposo al iniciar: 90 deg */
#define SERVO_OPEN_ANGLE        180U /* Apertura hacia el otro lado: 180 deg */
#define SERVO_IDLE_ANGLE        SERVO_CLOSED_ANGLE
#define SERVO_DEFLECT_ANGLE     SERVO_OPEN_ANGLE

esp_err_t Servo_Init(int gpio_num);
esp_err_t Servo_SetAngle(uint8_t angle);
uint8_t   Servo_GetAngle(void);
esp_err_t Servo_SetPulseUs(uint32_t pulse_us);
esp_err_t Servo_SetPulseLimits(uint32_t min_us, uint32_t max_us);
void      Servo_GetPulseLimits(uint32_t *min_us, uint32_t *max_us);

#endif /* SERVO_H */
