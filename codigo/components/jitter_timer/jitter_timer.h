#ifndef JITTER_TIMER_H
#define JITTER_TIMER_H

#include <stdint.h>
#include "esp_err.h"
#include "ring_buffer.h"

#define JITTER_TEST_GPIO            20          /* Pin de prueba para analizador lógico (CH0) */
#define JITTER_TARGET_FREQ_HZ       25000U      /* Onda cuadrada objetivo de 25 kHz */
#define JITTER_TIMER_RES_HZ         10000000ULL /* 10 MHz = 100 ns por tick */
#define JITTER_TIMER_ALARM_TICKS    200ULL      /* 200 ticks = 20 us por semiciclo */

typedef struct {
    uint32_t total_samples;
    uint32_t target_period_us;
    int32_t  min_jitter_ns;
    int32_t  max_jitter_ns;
    double   mean_jitter_ns;
    double   stddev_jitter_ns;
} JitterMetrics_t;

typedef struct {
    uint64_t hw_counter_ticks;
    uint32_t last_loop_us;
    uint32_t min_loop_us;
    uint32_t max_loop_us;
    uint32_t avg_loop_us;
    uint32_t loop_iterations;
} LoopPeriodMetrics_t;

esp_err_t JitterTimer_Init(int test_gpio);
void      JitterTimer_ProcessSamples(void);
void      JitterTimer_GetMetrics(JitterMetrics_t *out_metrics);
void      JitterTimer_GetRingBufferStats(JitterRBStats_t *out_stats);
void      JitterTimer_ResetMetrics(void);

uint64_t  JitterTimer_ReadHwCounterUs(void);
void      JitterTimer_RecordLoopIteration(void);
void      JitterTimer_GetLoopMetrics(LoopPeriodMetrics_t *out_loop);

#endif /* JITTER_TIMER_H */
