#ifndef ADC_SAMPLER_H
#define ADC_SAMPLER_H

#include <stdint.h>
#include "esp_err.h"

#define ADC_SAMPLER_DEFAULT_GPIO    0       /* GPIO 0 -> ADC1_CH0 */
#define ADC_SAMPLER_DEFAULT_HZ      100U    /* Frecuencia inicial de 100 Hz (10 ms) */
#define ADC_SAMPLER_MIN_HZ          1U
#define ADC_SAMPLER_MAX_HZ          1000U

typedef struct {
    int      gpio_num;
    uint32_t sample_rate_hz;
    uint32_t period_us;
    int      last_raw;
    int      last_mv;
    uint32_t sample_count;
} ADCSamplerState_t;

esp_err_t ADCSampler_Init(int gpio_num, uint32_t sample_rate_hz);
void      ADCSampler_Update(uint64_t now_us);
esp_err_t ADCSampler_SetRateHz(uint32_t sample_rate_hz);
void      ADCSampler_GetState(ADCSamplerState_t *out_state);

#endif /* ADC_SAMPLER_H */
