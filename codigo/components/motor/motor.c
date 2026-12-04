#include "motor.h"
#include "driver/ledc.h"

#define MOTOR_LEDC_TIMER            LEDC_TIMER_1
#define MOTOR_LEDC_MODE             LEDC_LOW_SPEED_MODE
#define MOTOR_LEDC_CHANNEL          LEDC_CHANNEL_1
#define MOTOR_LEDC_CHANNEL_MIRROR   LEDC_CHANNEL_2
#define MOTOR_TEST_GPIO             21      /* Pin espejo para analizador lógico (CH1) */

static int s_gpio_num = MOTOR_DEFAULT_GPIO;
static uint8_t s_duty_percent = MOTOR_DEFAULT_DUTY_PCT;
static uint32_t s_duty_counts = 0;

static uint32_t percent_to_counts(uint8_t percent)
{
    if (percent > 100U) {
        percent = 100U;
    }
    return ((uint32_t)percent * MOTOR_PWM_MAX_DUTY) / 100U;
}

esp_err_t Motor_Init(int gpio_num)
{
    s_gpio_num = gpio_num;

    /* Configurar temporizador LEDC a 25 kHz (evita ruido audible < 20 kHz) */
    ledc_timer_config_t timer_conf = {
        .speed_mode      = MOTOR_LEDC_MODE,
        .timer_num       = MOTOR_LEDC_TIMER,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .freq_hz         = MOTOR_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK
    };
    esp_err_t ret = ledc_timer_config(&timer_conf);
    if (ret != ESP_OK) return ret;

    s_duty_percent = MOTOR_DEFAULT_DUTY_PCT;
    s_duty_counts = percent_to_counts(s_duty_percent);

    /* Canal principal del motor (GPIO real de la maqueta) */
    ledc_channel_config_t channel_conf = {
        .gpio_num   = s_gpio_num,
        .speed_mode = MOTOR_LEDC_MODE,
        .channel    = MOTOR_LEDC_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = MOTOR_LEDC_TIMER,
        .duty       = s_duty_counts,
        .hpoint     = 0
    };
    ret = ledc_channel_config(&channel_conf);
    if (ret != ESP_OK) return ret;

    /* Canal espejo idéntico para el analizador lógico en GPIO 21 */
    ledc_channel_config_t mirror_conf = {
        .gpio_num   = MOTOR_TEST_GPIO,
        .speed_mode = MOTOR_LEDC_MODE,
        .channel    = MOTOR_LEDC_CHANNEL_MIRROR,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = MOTOR_LEDC_TIMER,
        .duty       = s_duty_counts,
        .hpoint     = 0
    };
    return ledc_channel_config(&mirror_conf);
}

esp_err_t Motor_SetDutyPercent(uint8_t percent)
{
    if (percent > 100U) {
        percent = 100U;
    }
    s_duty_percent = percent;
    s_duty_counts = percent_to_counts(percent);

    /* Actualizar canal real y canal espejo en hardware */
    ledc_set_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CHANNEL, s_duty_counts);
    ledc_update_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CHANNEL);

    ledc_set_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CHANNEL_MIRROR, s_duty_counts);
    return ledc_update_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CHANNEL_MIRROR);
}

uint8_t Motor_GetDutyPercent(void)
{
    return s_duty_percent;
}

void Motor_GetConfig(MotorConfig_t *out_cfg)
{
    if (!out_cfg) return;
    out_cfg->gpio_num = s_gpio_num;
    out_cfg->freq_hz = MOTOR_PWM_FREQ_HZ;
    out_cfg->resolution_bits = MOTOR_PWM_RES_BITS;
    out_cfg->duty_percent = s_duty_percent;
    out_cfg->duty_counts = s_duty_counts;
    out_cfg->max_counts = MOTOR_PWM_MAX_DUTY;
}
