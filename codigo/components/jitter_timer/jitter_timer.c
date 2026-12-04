#include "jitter_timer.h"
#include "esp_attr.h"
#include "driver/gptimer.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "soc/soc.h"
#include "soc/timer_group_reg.h"
#include <math.h>

static int s_test_gpio = JITTER_TEST_GPIO;
static gptimer_handle_t s_gptimer_25k = NULL;
static gptimer_handle_t s_gptimer_timebase = NULL;
static JitterRingBuffer_t s_jitter_rb;

static volatile int64_t s_last_time_ns = 0;
static volatile int s_gpio_level = 0;

/* Acumuladores en línea de Welford para media y desviación estándar */
static uint32_t s_sample_count = 0;
static int32_t  s_min_jitter_ns = 999999;
static int32_t  s_max_jitter_ns = -999999;
static double   s_welford_mean = 0.0;
static double   s_welford_m2 = 0.0;

/* Estadísticas de periodicidad del superloop por registro de hardware */
static uint64_t s_prev_loop_us = 0;
static uint32_t s_last_loop_us = 0;
static uint32_t s_min_loop_us = 0xFFFFFFFFU;
static uint32_t s_max_loop_us = 0;
static uint64_t s_accum_loop_us = 0;
static uint32_t s_loop_iters = 0;

static bool IRAM_ATTR on_timer_alarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx)
{
    (void)timer;
    (void)edata;
    (void)user_ctx;

    /* Conmutar pin de prueba cada 20 us -> onda cuadrada de 25 kHz */
    s_gpio_level = !s_gpio_level;
    gpio_set_level(s_test_gpio, s_gpio_level);

    /* Guardar error temporal en el buffer circular sin bloquear la ISR */
    int64_t now_ns = esp_timer_get_time() * 1000LL;
    if (s_last_time_ns > 0) {
        int32_t jitter_ns = (int32_t)((now_ns - s_last_time_ns) - 20000LL);
        JitterRB_PushISR(&s_jitter_rb, jitter_ns);
    }
    s_last_time_ns = now_ns;

    return false;
}

esp_err_t JitterTimer_Init(int test_gpio)
{
    s_test_gpio = test_gpio;
    JitterRB_Init(&s_jitter_rb);

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << s_test_gpio),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
    gpio_set_level(s_test_gpio, 0);

    /* TIMG0: conteo ascendente a 10 MHz, autorecarga en 200 ticks (20 us) */
    gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = JITTER_TIMER_RES_HZ,
    };
    esp_err_t ret = gptimer_new_timer(&timer_config, &s_gptimer_25k);
    if (ret != ESP_OK) return ret;

    gptimer_alarm_config_t alarm_config = {
        .reload_count = 0,
        .alarm_count = JITTER_TIMER_ALARM_TICKS,
        .flags.auto_reload_on_alarm = true,
    };
    ret = gptimer_set_alarm_action(s_gptimer_25k, &alarm_config);
    if (ret != ESP_OK) return ret;

    gptimer_event_callbacks_t cbs = { .on_alarm = on_timer_alarm };
    ret = gptimer_register_event_callbacks(s_gptimer_25k, &cbs, NULL);
    if (ret != ESP_OK) return ret;

    ret = gptimer_enable(s_gptimer_25k);
    if (ret != ESP_OK) return ret;
    ret = gptimer_start(s_gptimer_25k);
    if (ret != ESP_OK) return ret;

    /* TIMG1: contador libre a 1 MHz para medir el bucle por registro HW */
    gptimer_config_t tb_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000ULL,
    };
    ret = gptimer_new_timer(&tb_config, &s_gptimer_timebase);
    if (ret != ESP_OK) return ret;

    ret = gptimer_enable(s_gptimer_timebase);
    if (ret != ESP_OK) return ret;
    return gptimer_start(s_gptimer_timebase);
}

void JitterTimer_ProcessSamples(void)
{
    int32_t sample_ns = 0;
    uint32_t processed = 0;

    /* Vaciar lote acotado para mantener el superloop no bloqueante */
    while (processed < 128U && JitterRB_Pop(&s_jitter_rb, &sample_ns)) {
        if (sample_ns < s_min_jitter_ns) s_min_jitter_ns = sample_ns;
        if (sample_ns > s_max_jitter_ns) s_max_jitter_ns = sample_ns;

        s_sample_count++;
        double delta = (double)sample_ns - s_welford_mean;
        s_welford_mean += delta / (double)s_sample_count;
        s_welford_m2 += delta * ((double)sample_ns - s_welford_mean);
        processed++;
    }
}

void JitterTimer_GetMetrics(JitterMetrics_t *out_metrics)
{
    if (!out_metrics) return;
    out_metrics->total_samples = s_sample_count;
    out_metrics->target_period_us = 40;
    out_metrics->min_jitter_ns = (s_sample_count > 0) ? s_min_jitter_ns : 0;
    out_metrics->max_jitter_ns = (s_sample_count > 0) ? s_max_jitter_ns : 0;
    out_metrics->mean_jitter_ns = s_welford_mean;
    out_metrics->stddev_jitter_ns = (s_sample_count > 1)
        ? sqrt(s_welford_m2 / (double)(s_sample_count - 1U))
        : 0.0;
}

void JitterTimer_GetRingBufferStats(JitterRBStats_t *out_stats)
{
    JitterRB_GetStats(&s_jitter_rb, out_stats);
}

void JitterTimer_ResetMetrics(void)
{
    JitterRB_Init(&s_jitter_rb);
    s_sample_count = 0;
    s_last_time_ns = 0;
    s_min_jitter_ns = 999999;
    s_max_jitter_ns = -999999;
    s_welford_mean = 0.0;
    s_welford_m2 = 0.0;
}

uint64_t JitterTimer_ReadHwCounterUs(void)
{
    /* Capturar registro de hardware TIMG1_T0 y leer sus 54 bits */
    REG_WRITE(TIMG_T0UPDATE_REG(1), 1);
    uint32_t lo = REG_READ(TIMG_T0LO_REG(1));
    uint32_t hi = REG_READ(TIMG_T0HI_REG(1)) & 0x3FFFFFU;
    return (((uint64_t)hi << 32) | (uint64_t)lo);
}

void JitterTimer_RecordLoopIteration(void)
{
    uint64_t now_us = JitterTimer_ReadHwCounterUs();
    if (s_prev_loop_us > 0 && now_us >= s_prev_loop_us) {
        uint32_t dt = (uint32_t)(now_us - s_prev_loop_us);
        s_last_loop_us = dt;
        if (dt < s_min_loop_us) s_min_loop_us = dt;
        if (dt > s_max_loop_us) s_max_loop_us = dt;
        s_accum_loop_us += dt;
        s_loop_iters++;
    }
    s_prev_loop_us = now_us;
}

void JitterTimer_GetLoopMetrics(LoopPeriodMetrics_t *out_loop)
{
    if (!out_loop) return;
    out_loop->hw_counter_ticks = JitterTimer_ReadHwCounterUs();
    out_loop->last_loop_us = s_last_loop_us;
    out_loop->min_loop_us = (s_loop_iters > 0) ? s_min_loop_us : 0;
    out_loop->max_loop_us = s_max_loop_us;
    out_loop->avg_loop_us = (s_loop_iters > 0) ? (uint32_t)(s_accum_loop_us / s_loop_iters) : 0;
    out_loop->loop_iterations = s_loop_iters;
}
