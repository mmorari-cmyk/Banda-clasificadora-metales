#include "inductive.h"
#include "driver/gpio.h"

#define DEBOUNCE_INTERVAL_MS 40U /* Ventana de antirrebote no bloqueante */
#define INDUCTIVE_TEST_GPIO  23  /* Pin espejo para analizador lógico (CH3) */

static int s_gpio_num = INDUCTIVE_DEFAULT_GPIO;
static InductiveState_t s_state = INDUCTIVE_CLEAR;
static uint32_t s_last_check_ms = 0;

esp_err_t Inductive_Init(int gpio_num)
{
    s_gpio_num = gpio_num;

    /* Configurar entrada con resistencia pull-up interna para el sensor físico (GPIO 4) */
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << s_gpio_num),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) return ret;

    /* Configurar pin espejo de salida para el analizador lógico en GPIO 23 */
    gpio_config_t mirror_conf = {
        .pin_bit_mask = (1ULL << INDUCTIVE_TEST_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ret = gpio_config(&mirror_conf);
    if (ret != ESP_OK) return ret;

    gpio_set_level(INDUCTIVE_TEST_GPIO, 1); /* Reposo: nivel alto */
    return ESP_OK;
}

InductiveState_t Inductive_Update(uint32_t now_ms)
{
    /* Muestrear solo al cumplirse el intervalo de antirrebote */
    if ((now_ms - s_last_check_ms) >= DEBOUNCE_INTERVAL_MS) {
        s_last_check_ms = now_ms;
        int level = gpio_get_level(s_gpio_num);
        s_state = (level == 0) ? INDUCTIVE_METAL_DETECTED : INDUCTIVE_CLEAR;
        gpio_set_level(INDUCTIVE_TEST_GPIO, level); /* Replicar exactamente al analizador */
    }
    return s_state;
}

InductiveState_t Inductive_GetState(void)
{
    return s_state;
}
