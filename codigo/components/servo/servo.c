#include "servo.h"
#include "driver/ledc.h"

#define SERVO_LEDC_TIMER            LEDC_TIMER_0
#define SERVO_LEDC_MODE             LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_CHANNEL          LEDC_CHANNEL_0
#define SERVO_LEDC_CHANNEL_MIRROR   LEDC_CHANNEL_3
#define SERVO_TEST_GPIO             22      /* Pin espejo para analizador lógico (CH2) */
#define SERVO_LEDC_RES              LEDC_TIMER_14_BIT
#define SERVO_FREQ_HZ               50U     /* Frecuencia estándar de 50 Hz (20 ms) */

#define SERVO_DEFAULT_MIN_PULSE_US  500U    /* Ancho de pulso por defecto para 0 grados */
#define SERVO_DEFAULT_MAX_PULSE_US  2500U   /* Ancho de pulso por defecto para 180 grados */
#define SERVO_MAX_ANGLE             180U

static uint8_t s_current_angle = 0;
static uint32_t s_min_pulse_us = SERVO_DEFAULT_MIN_PULSE_US;
static uint32_t s_max_pulse_us = SERVO_DEFAULT_MAX_PULSE_US;

static uint32_t pulse_to_duty(uint32_t pulse_us)
{
    /* Escalar ancho de pulso a cuentas de 14 bits (16384) para un periodo de 20000 us (50 Hz) */
    return (pulse_us * 16384UL) / 20000UL;
}

static uint32_t angle_to_duty(uint8_t angle)
{
    if (angle > SERVO_MAX_ANGLE) {
        angle = SERVO_MAX_ANGLE;
    }
    uint32_t pulse_us = s_min_pulse_us +
        (((uint32_t)angle * (s_max_pulse_us - s_min_pulse_us)) / SERVO_MAX_ANGLE);
    return pulse_to_duty(pulse_us);
}

esp_err_t Servo_Init(int gpio_num)
{
    /* Configurar temporizador LEDC a 50 Hz */
    ledc_timer_config_t timer_conf = {
        .speed_mode      = SERVO_LEDC_MODE,
        .timer_num       = SERVO_LEDC_TIMER,
        .duty_resolution = SERVO_LEDC_RES,
        .freq_hz         = SERVO_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK
    };
    esp_err_t ret = ledc_timer_config(&timer_conf);
    if (ret != ESP_OK) return ret;

    /* Canal principal del servo (GPIO real de la maqueta) */
    ledc_channel_config_t channel_conf = {
        .gpio_num   = gpio_num,
        .speed_mode = SERVO_LEDC_MODE,
        .channel    = SERVO_LEDC_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = SERVO_LEDC_TIMER,
        .duty       = angle_to_duty(SERVO_CLOSED_ANGLE),
        .hpoint     = 0
    };
    ret = ledc_channel_config(&channel_conf);
    if (ret != ESP_OK) return ret;

    /* Canal espejo idéntico para el analizador lógico en GPIO 22 */
    ledc_channel_config_t mirror_conf = {
        .gpio_num   = SERVO_TEST_GPIO,
        .speed_mode = SERVO_LEDC_MODE,
        .channel    = SERVO_LEDC_CHANNEL_MIRROR,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = SERVO_LEDC_TIMER,
        .duty       = angle_to_duty(SERVO_CLOSED_ANGLE),
        .hpoint     = 0
    };
    ret = ledc_channel_config(&mirror_conf);
    if (ret != ESP_OK) return ret;

    ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);
    ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL_MIRROR);

    s_current_angle = SERVO_CLOSED_ANGLE;
    return ESP_OK;
}

esp_err_t Servo_SetAngle(uint8_t angle)
{
    s_current_angle = (angle > SERVO_MAX_ANGLE) ? SERVO_MAX_ANGLE : angle;
    uint32_t duty = angle_to_duty(s_current_angle);

    ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, duty);
    ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);

    ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL_MIRROR, duty);
    return ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL_MIRROR);
}

uint8_t Servo_GetAngle(void)
{
    return s_current_angle;
}

esp_err_t Servo_SetPulseUs(uint32_t pulse_us)
{
    uint32_t duty = pulse_to_duty(pulse_us);
    esp_err_t ret = ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, duty);
    if (ret != ESP_OK) return ret;
    ret = ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);
    if (ret != ESP_OK) return ret;

    ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL_MIRROR, duty);
    return ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL_MIRROR);
}

esp_err_t Servo_SetPulseLimits(uint32_t min_us, uint32_t max_us)
{
    if (min_us == 0 || max_us <= min_us || max_us > 3000) {
        return ESP_ERR_INVALID_ARG;
    }
    s_min_pulse_us = min_us;
    s_max_pulse_us = max_us;
    return Servo_SetAngle(s_current_angle);
}

void Servo_GetPulseLimits(uint32_t *min_us, uint32_t *max_us)
{
    if (min_us) *min_us = s_min_pulse_us;
    if (max_us) *max_us = s_max_pulse_us;
}
