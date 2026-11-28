#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "esp_random.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_err.h"

/* ---------- Config ---------- */
#define PIN_BUZZER    GPIO_NUM_3    // Active buzzer (pad D1), high = on
#define PIN_BTN1      GPIO_NUM_10   // Button 1: smoke / fumes (pad D10), to GND
#define PIN_BTN2      GPIO_NUM_21   // Button 2: sunlight / spotlight (pad D6), to GND
#define PIN_SDA       8
#define PIN_SCL       9
#define OLED_ADDR     0x3C
#define OLED_W        128
#define OLED_H        32
#define COLS          21            // 21 characters of 6 px = 126 px
#define LINES         4             // 4 lines of 8 px = 32 px

#define AQI_NORMAL_MAX    200       // normal AQI: random 0..200
#define LUX_NORMAL_MAX    800       // normal light: random 0..800 lux
#define AQI_ALARM_VALUE   420       // pushed value, above 300
#define LUX_ALARM_VALUE   1200      // pushed value, above 1000
#define REFRESH_MS        1000      // normal data refresh period
#define BUZZER_MS         2000      // buzzer time per event
#define DEBOUNCE_MS       50        // ISR debounce window
#define PRIO_TASK1        3
#define PRIO_TASK2        4

// Delay of at least 1 tick, so a short delay never becomes 0 ticks.
static inline void delay_ms(uint32_t ms) {
    TickType_t t = pdMS_TO_TICKS(ms);
    vTaskDelay(t ? t : 1);
}

/* ---------- 5x7 font, ASCII 32..126 (one byte per column, bit0 = top) ---------- */
static const uint8_t FONT5X7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x56,0x20,0x50},{0x00,0x08,0x07,0x03,0x00},
    {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x2A,0x1C,0x7F,0x1C,0x2A},{0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x80,0x70,0x30,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x00,0x60,0x60,0x00},{0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x72,0x49,0x49,0x49,0x46},{0x21,0x41,0x49,0x4D,0x33},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x31},{0x41,0x21,0x11,0x09,0x07},
    {0x36,0x49,0x49,0x49,0x36},{0x46,0x49,0x49,0x29,0x1E},{0x00,0x00,0x14,0x00,0x00},{0x00,0x40,0x34,0x00,0x00},
    {0x00,0x08,0x14,0x22,0x41},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x59,0x09,0x06},
    {0x3E,0x41,0x5D,0x59,0x4E},{0x7C,0x12,0x11,0x12,0x7C},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x41,0x3E},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x41,0x51,0x73},
    {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x1C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x26,0x49,0x49,0x49,0x32},
    {0x03,0x01,0x7F,0x01,0x03},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},{0x03,0x04,0x78,0x04,0x03},{0x61,0x59,0x49,0x4D,0x43},{0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
    {0x00,0x03,0x07,0x08,0x00},{0x20,0x54,0x54,0x78,0x40},{0x7F,0x28,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x28},
    {0x38,0x44,0x44,0x28,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x00,0x08,0x7E,0x09,0x02},{0x18,0xA4,0xA4,0x9C,0x78},
    {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x40,0x3D,0x00},{0x7F,0x10,0x28,0x44,0x00},
    {0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x78,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
    {0xFC,0x18,0x24,0x24,0x18},{0x18,0x24,0x24,0x18,0xFC},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x24},
    {0x04,0x04,0x3F,0x44,0x24},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
    {0x44,0x28,0x10,0x28,0x44},{0x4C,0x90,0x90,0x90,0x7C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
    {0x00,0x00,0x77,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x02,0x01,0x02,0x04,0x02},
};

/* ---------- OLED (SSD1306 128x32) ---------- */
static i2c_master_dev_handle_t oled;
static uint8_t fb[OLED_W * OLED_H / 8];
static uint8_t tx[1 + OLED_W * OLED_H / 8];
static SemaphoreHandle_t oled_mtx;      // mutex: only one task at a time may use the OLED

static void oled_init(i2c_master_bus_handle_t bus) {
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = OLED_ADDR,
        .scl_speed_hz    = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &oled));

    static const uint8_t init_seq[] = {
        0x00,
        0xAE, 0xD5, 0x80, 0xA8, 0x1F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x02,
        0x81, 0x8F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6,
        0x2E,
        0x21, 0x00, OLED_W - 1,            // column window, set once
        0x22, 0x00, (OLED_H / 8) - 1,      // page window, set once
        0xAF,
    };
    ESP_ERROR_CHECK(i2c_master_transmit(oled, init_seq, sizeof(init_seq), 100));
}

static void oled_flush(void) {
    tx[0] = 0x40;
    memcpy(&tx[1], fb, sizeof(fb));
    i2c_master_transmit(oled, tx, sizeof(tx), 100);
}

// Text line = one OLED page (8 px). Glyph columns map straight onto page bytes.
static void put_text_at(int line, int x, const char *text) {
    if (line < 0 || line >= LINES) return;
    for (const char *p = text; *p && x + 5 <= OLED_W; p++, x += 6) {
        char c = *p;
        if (c < 32 || c > 126) c = '?';
        memcpy(&fb[line * OLED_W + x], FONT5X7[c - 32], 5);
    }
}

// Word-wrap text over several lines, starting at `line`. Returns the next free line.
static int put_wrapped(int line, const char *text) {
    char buf[COLS + 1];
    int n = 0;
    const char *p = text;
    while (*p) {
        while (*p == ' ') p++;
        if (!*p) break;
        const char *e = p;
        while (*e && *e != ' ') e++;
        int wl = (int)(e - p);
        if (wl > COLS) wl = COLS;
        if (n > 0 && n + 1 + wl > COLS) {          // word does not fit: emit this line
            buf[n] = '\0';
            put_text_at(line, 0, buf);
            line++; n = 0;
        }
        if (n > 0) buf[n++] = ' ';
        memcpy(&buf[n], p, wl);
        n += wl;
        p = e;
    }
    if (n > 0) { buf[n] = '\0'; put_text_at(line, 0, buf); line++; }
    return line;
}

/* ---------- Event group ---------- */
#define BIT_BTN1_PRESSED   (1 << 0)   // set by Button 1 ISR
#define BIT_BTN2_PRESSED   (1 << 1)   // set by Button 2 ISR
#define EVENT_FLAG_AIR_QUALITY_OUT_OF_RANGE      (1 << 2)   // set by Task 1, cleared by Task 2
#define EVENT_FLAG_LIGHT_INTENSITY_OUT_OF_RANGE  (1 << 3)   // set by Task 1, cleared by Task 2

static EventGroupHandle_t eg;
static SemaphoreHandle_t  data_mtx;                    // protects the shared readings
static volatile int g_aqi = 0, g_lux = 0;              // shared readings

static inline long long now_ms(void) { return esp_timer_get_time() / 1000; }

/* ---------- Button ISRs (with debounce) ---------- */
typedef struct { EventBits_t bit; volatile int64_t last_us; } btn_t;
static btn_t btn[2] = { { .bit = BIT_BTN1_PRESSED }, { .bit = BIT_BTN2_PRESSED } };

static void IRAM_ATTR btn_isr(void *arg) {
    btn_t *b = (btn_t *)arg;
    int64_t now = esp_timer_get_time();
    if (now - b->last_us < (int64_t)DEBOUNCE_MS * 1000) return;   // ignore bounce
    b->last_us = now;
    BaseType_t woken = pdFALSE;
    xEventGroupSetBitsFromISR(eg, b->bit, &woken);
    portYIELD_FROM_ISR(woken);
}

/* ---------- OLED screens ---------- */
static void show_normal(int aqi, int lux) {
    char l[COLS + 1];
    xSemaphoreTake(oled_mtx, portMAX_DELAY);
    memset(fb, 0, sizeof(fb));
    put_wrapped(0, "System Running Normally");        // 2 lines
    snprintf(l, sizeof(l), "AQI: %d", aqi);           put_text_at(2, 0, l);
    snprintf(l, sizeof(l), "Light: %d lux", lux);     put_text_at(3, 0, l);
    oled_flush();
    xSemaphoreGive(oled_mtx);
}

static void show_alert(const char *msg, const char *value_line) {
    xSemaphoreTake(oled_mtx, portMAX_DELAY);
    memset(fb, 0, sizeof(fb));
    put_wrapped(0, msg);                              // 2 lines
    put_text_at(3, 0, value_line);
    oled_flush();
    xSemaphoreGive(oled_mtx);
}

/* ---------- Task 1: data generator ---------- */
static void task1_generator(void *pv) {
    while (1) {
        // Wait up to 1 s for a button bit; the timeout is the 1 s refresh period.
        EventBits_t b = xEventGroupWaitBits(eg, BIT_BTN1_PRESSED | BIT_BTN2_PRESSED,
                                            pdTRUE /*clear*/, pdFALSE /*any*/,
                                            pdMS_TO_TICKS(REFRESH_MS));
        if (b & BIT_BTN1_PRESSED) {
            xSemaphoreTake(data_mtx, portMAX_DELAY);
            g_aqi = AQI_ALARM_VALUE;
            xSemaphoreGive(data_mtx);
            xEventGroupSetBits(eg, EVENT_FLAG_AIR_QUALITY_OUT_OF_RANGE);
            printf("[%6lld ms] Task 1: Button 1 -> AQI=%d, air-quality flag set\n", now_ms(), AQI_ALARM_VALUE);
        }
        if (b & BIT_BTN2_PRESSED) {
            xSemaphoreTake(data_mtx, portMAX_DELAY);
            g_lux = LUX_ALARM_VALUE;
            xSemaphoreGive(data_mtx);
            xEventGroupSetBits(eg, EVENT_FLAG_LIGHT_INTENSITY_OUT_OF_RANGE);
            printf("[%6lld ms] Task 1: Button 2 -> Light=%d lux, light flag set\n", now_ms(), LUX_ALARM_VALUE);
        }
        if (b == 0) {                                  // timeout: 1 s passed, make normal data
            EventBits_t f = xEventGroupGetBits(eg);
            xSemaphoreTake(data_mtx, portMAX_DELAY);
            // A value with its flag still set is kept until Task 2 has shown it.
            if (!(f & EVENT_FLAG_AIR_QUALITY_OUT_OF_RANGE))     g_aqi = esp_random() % (AQI_NORMAL_MAX + 1);
            if (!(f & EVENT_FLAG_LIGHT_INTENSITY_OUT_OF_RANGE)) g_lux = esp_random() % (LUX_NORMAL_MAX + 1);
            xSemaphoreGive(data_mtx);
        }
    }
}

/* ---------- Task 2: monitor / display / buzzer ---------- */
static void buzz(uint32_t ms) {
    gpio_set_level(PIN_BUZZER, 1);
    delay_ms(ms);
    gpio_set_level(PIN_BUZZER, 0);
}

static void task2_monitor(void *pv) {
    const EventBits_t FLAGS = EVENT_FLAG_AIR_QUALITY_OUT_OF_RANGE | EVENT_FLAG_LIGHT_INTENSITY_OUT_OF_RANGE;
    char v[COLS + 1];
    while (1) {
        // Wait for a flag, but wake every 500 ms to refresh the normal screen. Flags are cleared by hand.
        EventBits_t f = xEventGroupWaitBits(eg, FLAGS, pdFALSE, pdFALSE, pdMS_TO_TICKS(500));

        if (f & EVENT_FLAG_AIR_QUALITY_OUT_OF_RANGE) {
            snprintf(v, sizeof(v), "Air Quality: %d AQI", g_aqi);
            show_alert("Air Quality Out of Range!", v);
            printf("[%6lld ms] Task 2: %s -> buzzer 2 s\n", now_ms(), v);
            buzz(BUZZER_MS);
            xEventGroupClearBits(eg, EVENT_FLAG_AIR_QUALITY_OUT_OF_RANGE);
            printf("[%6lld ms] Task 2: air-quality flag cleared\n", now_ms());
        } else if (f & EVENT_FLAG_LIGHT_INTENSITY_OUT_OF_RANGE) {
            snprintf(v, sizeof(v), "Light: %d lux", g_lux);
            show_alert("Light Intensity Out of Range!", v);
            printf("[%6lld ms] Task 2: %s -> buzzer 2 s\n", now_ms(), v);
            buzz(BUZZER_MS);
            xEventGroupClearBits(eg, EVENT_FLAG_LIGHT_INTENSITY_OUT_OF_RANGE);
            printf("[%6lld ms] Task 2: light flag cleared\n", now_ms());
        } else {                                       // no flag: normal screen with live values
            xSemaphoreTake(data_mtx, portMAX_DELAY);
            int a = g_aqi, l = g_lux;
            xSemaphoreGive(data_mtx);
            show_normal(a, l);
            printf("[%6lld ms] Normal: AQI=%d Light=%d lux\n", now_ms(), a, l);
        }
    }
}

void app_main(void) {
    // Buzzer: output, off
    gpio_config_t bz = { .pin_bit_mask = 1ULL << PIN_BUZZER, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&bz);
    gpio_set_level(PIN_BUZZER, 0);

    // I2C + OLED
    i2c_master_bus_config_t bc = {
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .i2c_port          = I2C_NUM_0,
        .sda_io_num        = PIN_SDA,
        .scl_io_num        = PIN_SCL,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &bus));
    oled_init(bus);

    // RTOS objects
    oled_mtx = xSemaphoreCreateMutex();
    data_mtx = xSemaphoreCreateMutex();
    eg       = xEventGroupCreate();
    show_normal(0, 0);
    printf("Gallery guardian ready, tick rate %d Hz\n", (int)configTICK_RATE_HZ);

    xTaskCreate(task1_generator, "Task 1", 4096, NULL, PRIO_TASK1, NULL);
    xTaskCreate(task2_monitor,   "Task 2", 4096, NULL, PRIO_TASK2, NULL);

    // Buttons: inputs with pull-up, interrupt on falling edge (press). Handlers added last.
    gpio_config_t bt = {
        .pin_bit_mask = (1ULL << PIN_BTN1) | (1ULL << PIN_BTN2),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .intr_type    = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&bt);
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_BTN1, btn_isr, &btn[0]));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_BTN2, btn_isr, &btn[1]));
}