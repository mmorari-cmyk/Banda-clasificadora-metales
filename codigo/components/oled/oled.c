#include "oled.h"
#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/i2c_master.h"

static const char *TAG = "OLED_SSD1306";

static i2c_master_bus_handle_t s_bus_handle = NULL;
static i2c_master_dev_handle_t s_dev_handle = NULL;
static uint8_t s_framebuffer[8][128];
static bool s_initialized = false;

typedef struct {
    char line1[16];
    char line2[16];
} OLEDMessage_t;

static QueueHandle_t s_cmd_queue = NULL;

/* Fuente alfanumerica 5x7: espacio, 0-9, A-Z */
static const uint8_t s_font[37][5] = {
    {0x00,0x00,0x00,0x00,0x00},                                  /* Espacio */
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},
    {0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},{0x36,0x49,0x49,0x49,0x36},
    {0x06,0x49,0x49,0x29,0x1E},                                  /* 0 - 9 */
    {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},       /* A - Z */
};

static const uint8_t *get_glyph(char c)
{
    if (c >= 'a' && c <= 'z') c -= 32;
    if (c >= '0' && c <= '9') return s_font[1 + (c - '0')];
    if (c >= 'A' && c <= 'Z') return s_font[11 + (c - 'A')];
    return s_font[0];
}

static esp_err_t oled_send_cmds(const uint8_t *cmds, size_t len)
{
    if (!s_dev_handle) return ESP_ERR_INVALID_STATE;
    uint8_t buf[64];
    if (len + 1 > sizeof(buf)) return ESP_ERR_INVALID_SIZE;
    buf[0] = 0x00;
    memcpy(&buf[1], cmds, len);
    return i2c_master_transmit(s_dev_handle, buf, len + 1, 20);
}

static esp_err_t oled_write_page(uint8_t page, const uint8_t *data128)
{
    if (!s_dev_handle) return ESP_ERR_INVALID_STATE;
    uint8_t pos_cmds[] = { 0x00, (uint8_t)(0xB0 + page), 0x00, 0x10 };
    esp_err_t ret = i2c_master_transmit(s_dev_handle, pos_cmds, sizeof(pos_cmds), 10);
    if (ret != ESP_OK) return ret;

    uint8_t data_buf[129];
    data_buf[0] = 0x40;
    memcpy(&data_buf[1], data128, 128);
    return i2c_master_transmit(s_dev_handle, data_buf, sizeof(data_buf), 20);
}

static esp_err_t oled_flush(void)
{
    for (uint8_t p = 0; p < 8; p++) {
        esp_err_t ret = oled_write_page(p, s_framebuffer[p]);
        if (ret != ESP_OK) return ret;
    }
    return ESP_OK;
}

static void draw_text_2x(int page, const char *text)
{
    if (!text || page > 6) return;
    int len = (int)strlen(text);
    int total_w = len * 12 - 2;
    int start_x = (128 - total_w) / 2;
    if (start_x < 0) start_x = 0;

    int x = start_x;
    for (; *text && x < 128; text++, x += 12) {
        const uint8_t *g = get_glyph(*text);
        for (int c = 0; c < 10 && (x + c) < 128; c++) {
            uint16_t col = 0;
            for (int b = 0; b < 7; b++) {
                if (g[c / 2] & (1U << b)) {
                    col |= (3U << (2 * b));
                }
            }
            s_framebuffer[page][x + c]     = (uint8_t)(col & 0xFF);
            s_framebuffer[page + 1][x + c] = (uint8_t)(col >> 8);
        }
    }
}

/* Tarea desacoplada en segundo plano: procesa la cola sin bloquear el Superloop */
static void oled_worker_task(void *pvParameters)
{
    OLEDMessage_t msg;
    while (1) {
        if (xQueueReceive(s_cmd_queue, &msg, portMAX_DELAY) == pdTRUE) {
            memset(s_framebuffer, 0x00, sizeof(s_framebuffer));
            if (msg.line1[0] != '\0') draw_text_2x(1, msg.line1);
            if (msg.line2[0] != '\0') draw_text_2x(4, msg.line2);
            oled_flush();
        }
    }
}

esp_err_t OLED_Init(int sda_gpio, int scl_gpio)
{
    if (s_initialized) return ESP_OK;

    i2c_master_bus_config_t bus_config = {
        .i2c_port = -1,
        .sda_io_num = sda_gpio,
        .scl_io_num = scl_gpio,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t ret = i2c_new_master_bus(&bus_config, &s_bus_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al crear bus I2C: %s", esp_err_to_name(ret));
        return ret;
    }

    uint16_t dev_addr = 0x3C;
    if (i2c_master_probe(s_bus_handle, 0x3C, 20) == ESP_OK) {
        dev_addr = 0x3C;
        ESP_LOGI(TAG, "OLED detectada en 0x3C");
    } else if (i2c_master_probe(s_bus_handle, 0x3D, 20) == ESP_OK) {
        dev_addr = 0x3D;
        ESP_LOGI(TAG, "OLED detectada en 0x3D");
    } else {
        ESP_LOGW(TAG, "No ACK en 0x3C/0x3D. Usando 0x3C por defecto.");
    }

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = dev_addr,
        .scl_speed_hz = 400000,
    };

    ret = i2c_master_bus_add_device(s_bus_handle, &dev_config, &s_dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al asociar dispositivo I2C: %s", esp_err_to_name(ret));
        return ret;
    }

    const uint8_t init_cmds[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12,
        0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6,
        0xAF
    };

    ret = oled_send_cmds(init_cmds, sizeof(init_cmds));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Fallo al enviar comandos init OLED");
        return ret;
    }

    /* Crear cola FIFO y tarea en segundo plano con prioridad baja (1) */
    s_cmd_queue = xQueueCreate(4, sizeof(OLEDMessage_t));
    if (!s_cmd_queue) {
        return ESP_ERR_NO_MEM;
    }

    xTaskCreate(oled_worker_task, "oled_worker", 3072, NULL, 1, NULL);

    s_initialized = true;
    OLED_Clear();
    return ESP_OK;
}

esp_err_t OLED_Clear(void)
{
    return OLED_ShowText("", "");
}

esp_err_t OLED_ShowText(const char *line1, const char *line2)
{
    if (!s_initialized || !s_cmd_queue) return ESP_ERR_INVALID_STATE;

    OLEDMessage_t msg;
    memset(&msg, 0, sizeof(msg));
    if (line1) strncpy(msg.line1, line1, sizeof(msg.line1) - 1);
    if (line2) strncpy(msg.line2, line2, sizeof(msg.line2) - 1);

    /* Envio 100% no bloqueante a la cola (0 ticks timeout) */
    if (xQueueSend(s_cmd_queue, &msg, 0) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

esp_err_t OLED_ShowStatus(OLEDStatus_t status)
{
    switch (status) {
        case OLED_STATUS_METAL_DETECTED:
            return OLED_ShowText("METAL", "DETECTADO");
        case OLED_STATUS_READY:
        default:
            return OLED_ShowText("SISTEMA", "LISTO");
    }
}
