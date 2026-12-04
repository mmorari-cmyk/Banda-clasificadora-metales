#include "adc_sampler.h"
#include "esp_adc/adc_oneshot.h"

static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static adc_unit_t s_unit_id = ADC_UNIT_1;
static adc_channel_t s_channel = ADC_CHANNEL_0;
static int s_gpio_num = ADC_SAMPLER_DEFAULT_GPIO;
static uint32_t s_rate_hz = ADC_SAMPLER_DEFAULT_HZ;
static uint32_t s_period_us = 1000000U / ADC_SAMPLER_DEFAULT_HZ;
static uint64_t s_last_sample_us = 0;
static int s_last_raw = 0;
static int s_last_mv = 0;
static uint32_t s_sample_count = 0;

esp_err_t ADCSampler_Init(int gpio_num, uint32_t sample_rate_hz)
{
    s_gpio_num = gpio_num;

    /* Mapear GPIO a la unidad y canal SAR ADC del ESP32-C6 */
    esp_err_t ret = adc_oneshot_io_to_channel(gpio_num, &s_unit_id, &s_channel);
    if (ret != ESP_OK) return ret;

    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id  = s_unit_id,
        .clk_src  = ADC_DIGI_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ret = adc_oneshot_new_unit(&init_cfg, &s_adc_handle);
    if (ret != ESP_OK) return ret;

    /* Resolución de 12 bits (0..4095) y atenuación de 12 dB (~3.3 V) */
    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten    = ADC_ATTEN_DB_12,
    };
    ret = adc_oneshot_config_channel(s_adc_handle, s_channel, &chan_cfg);
    if (ret != ESP_OK) return ret;

    return ADCSampler_SetRateHz(sample_rate_hz);
}

esp_err_t ADCSampler_SetRateHz(uint32_t sample_rate_hz)
{
    if (sample_rate_hz < ADC_SAMPLER_MIN_HZ || sample_rate_hz > ADC_SAMPLER_MAX_HZ) {
        return ESP_ERR_INVALID_ARG;
    }
    s_rate_hz = sample_rate_hz;
    s_period_us = 1000000U / s_rate_hz;
    return ESP_OK;
}

void ADCSampler_Update(uint64_t now_us)
{
    if (!s_adc_handle) return;

    /* Conversión SAR periódica no bloqueante */
    if ((now_us - s_last_sample_us) >= (uint64_t)s_period_us) {
        s_last_sample_us = now_us;
        int raw = 0;
        if (adc_oneshot_read(s_adc_handle, s_channel, &raw) == ESP_OK) {
            s_last_raw = raw;
            s_last_mv = (raw * 3300) / 4095;
            s_sample_count++;
        }
    }
}

void ADCSampler_GetState(ADCSamplerState_t *out_state)
{
    if (!out_state) return;
    out_state->gpio_num = s_gpio_num;
    out_state->sample_rate_hz = s_rate_hz;
    out_state->period_us = s_period_us;
    out_state->last_raw = s_last_raw;
    out_state->last_mv = s_last_mv;
    out_state->sample_count = s_sample_count;
}
