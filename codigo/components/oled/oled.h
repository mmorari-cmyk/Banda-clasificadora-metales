#ifndef OLED_H
#define OLED_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#define OLED_DEFAULT_SDA_GPIO   6   /* GPIO 6 -> SDA en ESP32-C6 */
#define OLED_DEFAULT_SCL_GPIO   7   /* GPIO 7 -> SCL en ESP32-C6 */

typedef enum {
    OLED_STATUS_READY,              /* "SISTEMA LISTO" */
    OLED_STATUS_METAL_DETECTED      /* "METAL DETECTADO" */
} OLEDStatus_t;

esp_err_t OLED_Init(int sda_gpio, int scl_gpio);
esp_err_t OLED_ShowStatus(OLEDStatus_t status);
esp_err_t OLED_ShowText(const char *line1, const char *line2);
esp_err_t OLED_Clear(void);

#endif /* OLED_H */
