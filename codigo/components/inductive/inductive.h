#ifndef INDUCTIVE_H
#define INDUCTIVE_H

#include <stdint.h>
#include "esp_err.h"

#define INDUCTIVE_DEFAULT_GPIO  4   /* Pin de entrada del optoacoplador M12 */

typedef enum {
    INDUCTIVE_CLEAR = 0,            /* Sin metal detectado (nivel ALTO) */
    INDUCTIVE_METAL_DETECTED = 1    /* Metal detectado (activo en BAJO) */
} InductiveState_t;

esp_err_t        Inductive_Init(int gpio_num);
InductiveState_t Inductive_Update(uint32_t now_ms);
InductiveState_t Inductive_GetState(void);

#endif /* INDUCTIVE_H */
