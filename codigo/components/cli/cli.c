#include "cli.h"
#include "ring_buffer.h"
#include "servo.h"
#include "motor.h"
#include "inductive.h"
#include "jitter_timer.h"
#include "adc_sampler.h"
#include "driver/uart.h"
#include "esp_clk_tree.h"

extern volatile uint32_t g_transit_delay_ms;
extern volatile uint32_t g_open_hold_ms;
#include "soc/clk_tree_defs.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define UART_PORT_NUM UART_NUM_0
#define CLI_LINE_MAX  64

static RingBuffer_t s_rx_ring;
static char s_line_buf[CLI_LINE_MAX];
static uint8_t s_line_idx = 0;

static uint32_t get_cpu_freq_mhz(void)
{
    uint32_t freq_hz = 160000000U;
    esp_clk_tree_src_get_freq_hz(SOC_MOD_CLK_CPU, ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &freq_hz);
    return freq_hz / 1000000U;
}

static void execute_command(char *cmd)
{
    while (*cmd == ' ') cmd++;
    if (strlen(cmd) == 0) return;

    if (strcmp(cmd, "help") == 0) {
        printf("\r\n=== ESP32-C6 CLI COMMANDS ===\r\n");
        printf("  help              - List commands\r\n");
        printf("  clock             - CPU clock & XTAL/PLL info\r\n");
        printf("  status            - HW loop period, sensor, servo & motor\r\n");
        printf("  jitter            - 25 kHz jitter min/max/mean/stddev\r\n");
        printf("  reset_jitter      - Reset jitter stats & ring buffer\r\n");
        printf("  rb                - UART & Jitter Ring Buffer stats\r\n");
        printf("  timer             - 25 kHz GPTimer & Motor PWM params\r\n");
        printf("  motor <0-100>     - Set 25 kHz motor PWM duty (%%)\r\n");
        printf("  servo <0-180>     - Set deflector servo angle (deg)\r\n");
        printf("  servo_us <us>     - Set raw servo pulse width (e.g. 500-2500 us)\r\n");
        printf("  servo_limits <min> <max> - Calibrate 0-180 deg pulse range in us\r\n");
        printf("  transit <ms>      - Set conveyor transit delay (ms)\r\n");
        printf("  hold <ms>         - Set gate open hold time (ms)\r\n");
        printf("  adc               - Latest SAR ADC reading & rate\r\n");
        printf("  adc_rate <1-1000> - Set ADC sample rate (Hz)\r\n");
        printf("=============================\r\n");
    } else if (strcmp(cmd, "clock") == 0) {
        printf("\r\n[CLOCK]\r\n");
        printf("  CPU Freq:     %lu MHz (ESP32-C6 RISC-V)\r\n", (unsigned long)get_cpu_freq_mhz());
        printf("  Base XTAL:    40 MHz -> PLL\r\n");
        printf("  Config:       CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ\r\n");
    } else if (strcmp(cmd, "status") == 0) {
        LoopPeriodMetrics_t lp;
        JitterTimer_GetLoopMetrics(&lp);
        printf("\r\n[SYSTEM STATUS]\r\n");
        printf("  CPU Clock:    %lu MHz\r\n", (unsigned long)get_cpu_freq_mhz());
        printf("  TIMG1_T0 Reg: %llu us\r\n", (unsigned long long)lp.hw_counter_ticks);
        printf("  Loop Period:  last=%lu us, min=%lu us, max=%lu us, avg=%lu us\r\n",
               (unsigned long)lp.last_loop_us, (unsigned long)lp.min_loop_us,
               (unsigned long)lp.max_loop_us, (unsigned long)lp.avg_loop_us);
        printf("  Motor Duty:   %u%% (25 kHz)\r\n", Motor_GetDutyPercent());
        printf("  Servo Angle:  %u deg (90=Closed/Reposo, 0=Open/Metal)\r\n", Servo_GetAngle());
        printf("  Sensor M12:   %s\r\n",
               (Inductive_GetState() == INDUCTIVE_METAL_DETECTED) ? "METAL (LOW)" : "CLEAR (HIGH)");
        printf("  Timing:       Transit=%lu ms, Gate Open Hold=%lu ms\r\n",
               (unsigned long)g_transit_delay_ms, (unsigned long)g_open_hold_ms);
    } else if (strcmp(cmd, "jitter") == 0) {
        JitterMetrics_t m;
        JitterTimer_GetMetrics(&m);
        printf("\r\n[JITTER METRICS - 25 kHz]\r\n");
        printf("  Samples:      %lu\r\n", (unsigned long)m.total_samples);
        printf("  Min / Max:    %ld ns / %ld ns\r\n", (long)m.min_jitter_ns, (long)m.max_jitter_ns);
        printf("  Mean / Std:   %.2f ns / %.2f ns\r\n", m.mean_jitter_ns, m.stddev_jitter_ns);
    } else if (strcmp(cmd, "reset_jitter") == 0) {
        JitterTimer_ResetMetrics();
        printf("\r\n[OK] Jitter metrics reset.\r\n");
    } else if (strcmp(cmd, "rb") == 0) {
        JitterRBStats_t jrb;
        JitterTimer_GetRingBufferStats(&jrb);
        printf("\r\n[RING BUFFERS]\r\n");
        printf("  UART RX:      used=%u / %u\r\n", RingBuffer_Available(&s_rx_ring), RING_BUFFER_SIZE - 1U);
        printf("  Jitter RB:    used=%lu / %lu, pushed=%lu, popped=%lu, overruns=%lu\r\n",
               (unsigned long)jrb.used, (unsigned long)jrb.capacity,
               (unsigned long)jrb.total_pushed, (unsigned long)jrb.total_popped,
               (unsigned long)jrb.overruns);
    } else if (strcmp(cmd, "timer") == 0) {
        MotorConfig_t mc;
        Motor_GetConfig(&mc);
        printf("\r\n[TIMER & MOTOR PWM 25 kHz]\r\n");
        printf("  GPTimer (GPIO %d): UPCOUNTING, 10 MHz, alarm=%llu ticks\r\n",
               JITTER_TEST_GPIO, (unsigned long long)JITTER_TIMER_ALARM_TICKS);
        printf("  Motor PWM (GPIO %d): %lu Hz, %u-bit, duty=%u%% (%lu/%lu)\r\n",
               mc.gpio_num, (unsigned long)mc.freq_hz, mc.resolution_bits,
               mc.duty_percent, (unsigned long)mc.duty_counts, (unsigned long)mc.max_counts);
    } else if (strncmp(cmd, "motor ", 6) == 0) {
        int pct = atoi(cmd + 6);
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        Motor_SetDutyPercent((uint8_t)pct);
        printf("\r\n[OK] Motor duty set to %d%%\r\n", pct);
    } else if (strncmp(cmd, "servo ", 6) == 0) {
        int angle = atoi(cmd + 6);
        if (angle < 0) angle = 0;
        if (angle > 180) angle = 180;
        Servo_SetAngle((uint8_t)angle);
        printf("\r\n[OK] Servo angle set to %d deg\r\n", angle);
    } else if (strncmp(cmd, "servo_us ", 9) == 0) {
        int us = atoi(cmd + 9);
        if (us < 400) us = 400;
        if (us > 2600) us = 2600;
        Servo_SetPulseUs((uint32_t)us);
        printf("\r\n[OK] Servo raw pulse set to %d us\r\n", us);
    } else if (strncmp(cmd, "servo_limits ", 13) == 0) {
        int min_val = 0, max_val = 0;
        if (sscanf(cmd + 13, "%d %d", &min_val, &max_val) == 2 && min_val > 0 && max_val > min_val) {
            if (Servo_SetPulseLimits((uint32_t)min_val, (uint32_t)max_val) == ESP_OK) {
                printf("\r\n[OK] Servo limits set: %d us (0 deg) to %d us (180 deg)\r\n", min_val, max_val);
            } else {
                printf("\r\n[ERROR] Invalid pulse values (must be between 1 and 3000 us)\r\n");
            }
        } else {
            printf("\r\n[ERROR] Usage: servo_limits <min_us> <max_us>\r\n");
        }
    } else if (strncmp(cmd, "transit ", 8) == 0) {
        int ms = atoi(cmd + 8);
        if (ms < 0) ms = 0;
        g_transit_delay_ms = (uint32_t)ms;
        printf("\r\n[OK] Transit delay set to %d ms\r\n", ms);
    } else if (strncmp(cmd, "hold ", 5) == 0) {
        int ms = atoi(cmd + 5);
        if (ms < 100) ms = 100;
        g_open_hold_ms = (uint32_t)ms;
        printf("\r\n[OK] Gate open hold time set to %d ms\r\n", ms);
    } else if (strcmp(cmd, "adc") == 0) {
        ADCSamplerState_t st;
        ADCSampler_GetState(&st);
        printf("\r\n[SAR ADC]\r\n");
        printf("  GPIO %d (ADC1_CH0): raw=%d/4095 (%d mV), rate=%lu Hz, samples=%lu\r\n",
               st.gpio_num, st.last_raw, st.last_mv,
               (unsigned long)st.sample_rate_hz, (unsigned long)st.sample_count);
    } else if (strncmp(cmd, "adc_rate ", 9) == 0) {
        int hz = atoi(cmd + 9);
        if (ADCSampler_SetRateHz((uint32_t)hz) == ESP_OK) {
            printf("\r\n[OK] ADC rate set to %d Hz\r\n", hz);
        } else {
            printf("\r\n[ERROR] Range: %u-%u Hz\r\n", ADC_SAMPLER_MIN_HZ, ADC_SAMPLER_MAX_HZ);
        }
    } else {
        printf("\r\n[ERROR] Unknown command: '%s'\r\n", cmd);
    }

    printf("\r\nESP32-C6> ");
    fflush(stdout);
}

esp_err_t CLI_Init(void)
{
    RingBuffer_Init(&s_rx_ring);
    s_line_idx = 0;

    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t ret = uart_param_config(UART_PORT_NUM, &uart_config);
    if (ret != ESP_OK) return ret;

    ret = uart_driver_install(UART_PORT_NUM, 256, 0, 0, NULL, 0);
    if (ret != ESP_OK) return ret;

    printf("\r\nCLI ready. Type 'help' and press Enter.\r\nESP32-C6> ");
    fflush(stdout);
    return ESP_OK;
}

void CLI_Process(void)
{
    uint8_t rx_byte = 0;
    /* Lectura no bloqueante desde UART hacia el buffer circular */
    while (uart_read_bytes(UART_PORT_NUM, &rx_byte, 1, 0) > 0) {
        RingBuffer_Put(&s_rx_ring, rx_byte);
    }

    /* Procesamiento de comandos byte a byte desde el buffer circular */
    while (RingBuffer_Get(&s_rx_ring, &rx_byte)) {
        if (rx_byte == '\r' || rx_byte == '\n') {
            if (s_line_idx > 0) {
                s_line_buf[s_line_idx] = '\0';
                execute_command(s_line_buf);
                s_line_idx = 0;
            }
        } else if (rx_byte == '\b' || rx_byte == 127) {
            if (s_line_idx > 0) {
                s_line_idx--;
                printf("\b \b");
                fflush(stdout);
            }
        } else if (s_line_idx < (CLI_LINE_MAX - 1)) {
            s_line_buf[s_line_idx++] = (char)rx_byte;
            putchar((char)rx_byte);
            fflush(stdout);
        }
    }
}
