#ifndef WEB_UI_H
#define WEB_UI_H

#include <stdint.h>
#include "esp_err.h"

esp_err_t WebUI_Init(void);
void      WebUI_UpdateSnapshot(uint32_t now_ms,
                               const char *sorter_state,
                               uint32_t metal_count,
                               uint32_t transit_delay_ms,
                               uint32_t open_hold_ms);

#endif /* WEB_UI_H */
