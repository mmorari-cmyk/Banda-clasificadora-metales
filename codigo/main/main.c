#include <stdio.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "driver/gpio.h"

#include "inductive.h"
#include "servo.h"
#include "motor.h"
#include "adc_sampler.h"
#include "jitter_timer.h"
#include "cli.h"
#include "oled.h"
#include "web_ui.h"

static const char *TAG = "ESP32C6_MAIN";

#define HEARTBEAT_LED_GPIO          8       /* LED testigo de estado en placa */
#define HEARTBEAT_PERIOD_MS         500U    /* Parpadeo a 1 Hz (cambio cada 500 ms) */
#define SENSOR_PERIOD_MS            20U     /* Muestreo del sensor a 50 Hz */

#define DEFAULT_TRANSIT_DELAY_MS    1500U   /* Retardo cinemático dt = d / vb (ms): 1.5 s */
#define DEFAULT_OPEN_HOLD_MS        1200U   /* Tiempo de apertura para permitir el paso del metal (ms): 1.2 s */

/* Variables de temporizado ajustables dinámicamente desde CLI */
volatile uint32_t g_transit_delay_ms = DEFAULT_TRANSIT_DELAY_MS;
volatile uint32_t g_open_hold_ms = DEFAULT_OPEN_HOLD_MS;

typedef enum {
    SORTER_CLOSED,          /* Reposo: compuerta cerrada en posicion inicial (90 deg) */
    SORTER_WAIT_TRANSIT,    /* Metal detectado en sensor: esperando llegada a la compuerta */
    SORTER_OPEN             /* Metal llego: compuerta abierta (0 deg) para dejarlo pasar */
} SorterState_t;

static const char *sorter_state_to_str(SorterState_t state)
{
    switch (state) {
        case SORTER_CLOSED:       return "CLOSED";
        case SORTER_WAIT_TRANSIT: return "WAIT_TRANSIT";
        case SORTER_OPEN:         return "OPEN";
        default:                  return "UNKNOWN";
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-C6 Jitter, Motor PWM (25 kHz), ADC y CLI no bloqueante");

    /* Configurar GPIO del LED testigo */
    gpio_config_t led_conf = {
        .pin_bit_mask = (1ULL << HEARTBEAT_LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&led_conf);

    /* Inicializar controladores desacoplados */
    ESP_ERROR_CHECK(Inductive_Init(INDUCTIVE_DEFAULT_GPIO));
    ESP_ERROR_CHECK(Servo_Init(SERVO_DEFAULT_GPIO));
    ESP_ERROR_CHECK(Motor_Init(MOTOR_DEFAULT_GPIO));
    ESP_ERROR_CHECK(ADCSampler_Init(ADC_SAMPLER_DEFAULT_GPIO, ADC_SAMPLER_DEFAULT_HZ));
    ESP_ERROR_CHECK(JitterTimer_Init(JITTER_TEST_GPIO));
    ESP_ERROR_CHECK(CLI_Init());
    ESP_ERROR_CHECK(WebUI_Init());

    esp_err_t oled_ret = OLED_Init(OLED_DEFAULT_SDA_GPIO, OLED_DEFAULT_SCL_GPIO);
    if (oled_ret == ESP_OK) {
        OLED_ShowStatus(OLED_STATUS_READY);
        ESP_LOGI(TAG, "OLED I2C inicializada en SDA=%d SCL=%d", OLED_DEFAULT_SDA_GPIO, OLED_DEFAULT_SCL_GPIO);
    } else {
        ESP_LOGW(TAG, "OLED I2C no detectada en SDA=%d SCL=%d (continuando sin pantalla)",
                 OLED_DEFAULT_SDA_GPIO, OLED_DEFAULT_SCL_GPIO);
    }

    /* Asegurar compuerta cerrada en reposo (90 deg) */
    Servo_SetAngle(SERVO_CLOSED_ANGLE);

    /* Igualar prioridad IDLE para usar taskYIELD() sin vTaskDelay */
    vTaskPrioritySet(NULL, tskIDLE_PRIORITY);

    uint32_t last_heartbeat_ms = 0;
    uint32_t last_sensor_ms = 0;
    uint32_t last_telemetry_ms = 0;
    uint32_t state_start_ms = 0;
    uint32_t metal_count = 0;
    int led_state = 0;
    SorterState_t sorter_state = SORTER_CLOSED;
    InductiveState_t prev_sensor_state = INDUCTIVE_CLEAR;

    /* Superloop no bloqueante */
    while (1) {
        uint64_t now_us = (uint64_t)esp_timer_get_time();
        uint32_t now_ms = (uint32_t)(now_us / 1000ULL);

        JitterTimer_RecordLoopIteration();  /* Leer registro HW TIMG1_T0 */
        CLI_Process();                      /* Procesar buffer circular UART */
        JitterTimer_ProcessSamples();       /* Procesar muestras de jitter */
        ADCSampler_Update(now_us);          /* Lectura periódica del SAR ADC */

        /* FSM del clasificador: compuerta cerrada (90 deg) por defecto, abierta (0 deg) al llegar metal */
        if ((now_ms - last_sensor_ms) >= SENSOR_PERIOD_MS) {
            last_sensor_ms = now_ms;
            InductiveState_t sensor_state = Inductive_Update(now_ms);

            /* Detección de nuevo flanco de metal */
            if (sensor_state == INDUCTIVE_METAL_DETECTED && prev_sensor_state == INDUCTIVE_CLEAR) {
                metal_count++;
                ESP_LOGI(TAG, "Metal detectado -> Retardo de transito hacia compuerta (%lu ms)",
                         (unsigned long)g_transit_delay_ms);
                OLED_ShowStatus(OLED_STATUS_METAL_DETECTED);

                if (sorter_state == SORTER_OPEN) {
                    /* Si ya estaba abierta, extender el tiempo de apertura */
                    state_start_ms = now_ms;
                } else {
                    if (g_transit_delay_ms == 0U) {
                        Servo_SetAngle(SERVO_OPEN_ANGLE);
                        sorter_state = SORTER_OPEN;
                    } else {
                        sorter_state = SORTER_WAIT_TRANSIT;
                    }
                    state_start_ms = now_ms;
                }
            }

            /* Máquina de estados cinemática */
            switch (sorter_state) {
                case SORTER_CLOSED:
                    /* En reposo: compuerta cerrada en su maximo alcance (180 deg) */
                    break;

                case SORTER_WAIT_TRANSIT:
                    if ((now_ms - state_start_ms) >= g_transit_delay_ms) {
                        ESP_LOGI(TAG, "Metal llego a compuerta -> Abriendo a %u deg para dejarlo pasar",
                                 (unsigned int)SERVO_OPEN_ANGLE);
                        Servo_SetAngle(SERVO_OPEN_ANGLE);
                        state_start_ms = now_ms;
                        sorter_state = SORTER_OPEN;
                    }
                    break;

                case SORTER_OPEN:
                    if ((now_ms - state_start_ms) >= g_open_hold_ms) {
                        ESP_LOGI(TAG, "Metal paso compuerta -> Cerrando a %u deg (maximo alcance)",
                                 (unsigned int)SERVO_CLOSED_ANGLE);
                        Servo_SetAngle(SERVO_CLOSED_ANGLE);
                        OLED_ShowStatus(OLED_STATUS_READY);
                        sorter_state = SORTER_CLOSED;
                    }
                    break;
            }

            prev_sensor_state = sensor_state;
        }

        /* Actualizar snapshot para el servidor HTTP embebido cada 100 ms */
        if ((now_ms - last_telemetry_ms) >= 100U) {
            last_telemetry_ms = now_ms;
            WebUI_UpdateSnapshot(now_ms,
                                 sorter_state_to_str(sorter_state),
                                 metal_count,
                                 g_transit_delay_ms,
                                 g_open_hold_ms);
        }

        /* LED testigo cada 500 ms */
        if ((now_ms - last_heartbeat_ms) >= HEARTBEAT_PERIOD_MS) {
            last_heartbeat_ms = now_ms;
            led_state = !led_state;
            gpio_set_level(HEARTBEAT_LED_GPIO, led_state);
        }

        taskYIELD(); /* Ceder CPU sin bloqueos ni esperas */
    }
}
