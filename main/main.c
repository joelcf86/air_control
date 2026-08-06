/*
 * Air Control — LVGL demo for JC3248W535 (ESP32-S3 + AXS15231B QSPI)
 *
 * Replicates the proven Arduino (Arduino_GFX_Library) design bit-for-bit:
 * - Wire protocol: commands as 0x02 opcode + cmd<<8 address, both QUAD
 *   (MULTILINE), params single-line; color starts with 0x32 opcode + 0x3C00
 *   address (RAMWRC) single-line then continues as pure QUAD pixel data —
 *   the command is sent once per frame, not per chunk (re-sending drifts it)
 * - Init uses the axs15231b_180640_init_operations sequence (the Arduino
 *   constructor default for the 6-arg demo instantiation), NOT the
 *   esp_lcd_axs15231b component defaults
 * - Every draw sets CASET + RASET + RAMWR before the color burst (the
 *   ESP-IDF component skips RASET in QSPI mode, which corrupts the rows)
 * - LVGL renders the full 320x480 frame in PSRAM and flush_cb pushes the
 *   whole frame, exactly like the demo's canvas flush (no partial windows)
 * - LVGL task pinned to core 1 at low priority (blocking SPI keeps IDLE fed)
 * - Capacitive touch via I2C (addr 0x3B), same protocol as the Arduino demo
 */
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "lvgl.h"

#ifndef ORIENTATION_TEST
#define ORIENTATION_TEST 0
#endif

static const char *TAG = "air_control";

/* ---- Pin definitions for JC3248W535 ---- */
#define PIN_CS       45
#define PIN_SCK      47
#define PIN_D0       21
#define PIN_D1       48
#define PIN_D2       40
#define PIN_D3       39
#define PIN_BL        1
#define LCD_HOST      SPI2_HOST

#define LCD_H_RES   320
#define LCD_V_RES   480

/* LVGL renders the whole 320x480 frame into PSRAM (like the demo's canvas);
 * flush_cb pushes the full frame to the panel through a small internal
 * DMA staging buffer (like Arduino_ESP32QSPI::_buffer). */
#define LCD_FRAME_BYTES (LCD_H_RES * LCD_V_RES * sizeof(uint16_t))

/* ---- Touch (same wiring & protocol as the Arduino demo) ---- */
#define TOUCH_ADDR    0x3B
#define TOUCH_SDA     GPIO_NUM_4
#define TOUCH_SCL     GPIO_NUM_8
#define TOUCH_RST     GPIO_NUM_12
#define TOUCH_INT     GPIO_NUM_11

/* ---- Globals ---- */
static spi_device_handle_t s_lcd_dev;
static i2c_master_dev_handle_t s_touch_dev;
static uint8_t *s_dma_buf; /* internal DMA staging for color bursts */

/* ---- Backlight (PWM via LEDC) ---- */
static void backlight_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = 5000,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    ledc_channel_config_t ch = {
        .gpio_num   = PIN_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .timer_sel  = LEDC_TIMER_0,
        .intr_type  = LEDC_INTR_DISABLE,
        .duty       = 1023,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch));
}

/* ---- Display init (QSPI, Arduino-compatible wire format) ---- */

/* QSPI opcodes (same as Arduino_ESP32QSPI) */
#define AXS_OP_WRITE_CMD  0x02 /* quad cmd+addr, single-line data   */
#define AXS_OP_WRITE_COLOR 0x32 /* single-line cmd+addr, quad data  */

/* Color burst chunk size, same as Arduino ESP32QSPI_MAX_PIXELS_AT_ONCE */
#define AXS_COLOR_CHUNK    2048

/* Init sequence used by the JC3248W535 demo:
 * axs15231b_180640_init_operations (the Arduino_AXS15231B default) extracted
 * verbatim from Arduino_AXS15231B.h — the demo passes no explicit table. */
typedef struct {
    uint8_t cmd;
    const uint8_t *data;
    uint8_t data_bytes;
    uint16_t delay_ms;
} axs_init_cmd_t;

static const axs_init_cmd_t AXS_INIT_TYPE1[] = {
    {0xBB, (uint8_t[]){0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x5A, 0xA5}, 8, 0},
    {0xA0, (uint8_t[]){0xC0, 0x10, 0x00, 0x02, 0x00, 0x00, 0x04, 0x3F, 0x20, 0x05, 0x3F, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00}, 17, 0},
    {0xA2, (uint8_t[]){0x30, 0x3C, 0x24, 0x14, 0xD0, 0x20, 0xFF, 0xE0, 0x40, 0x19, 0x80, 0x80, 0x80, 0x20, 0xF9, 0x10, 0x02, 0xFF, 0xFF, 0xF0, 0x90, 0x01, 0x32, 0xA0, 0x91, 0xE0, 0x20, 0x7F, 0xFF, 0x00, 0x5A}, 31, 0},
    {0xD0, (uint8_t[]){0xE0, 0x40, 0x51, 0x24, 0x08, 0x05, 0x10, 0x01, 0x20, 0x15, 0xC2, 0x42, 0x22, 0x22, 0xAA, 0x03, 0x10, 0x12, 0x60, 0x14, 0x1E, 0x51, 0x15, 0x00, 0x8A, 0x20, 0x00, 0x03, 0x3A, 0x12}, 30, 0},
    {0xA3, (uint8_t[]){0xA0, 0x06, 0xAA, 0x00, 0x08, 0x02, 0x0A, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x55, 0x55}, 22, 0},
    {0xC1, (uint8_t[]){0x31, 0x04, 0x02, 0x02, 0x71, 0x05, 0x24, 0x55, 0x02, 0x00, 0x41, 0x00, 0x53, 0xFF, 0xFF, 0xFF, 0x4F, 0x52, 0x00, 0x4F, 0x52, 0x00, 0x45, 0x3B, 0x0B, 0x02, 0x0D, 0x00, 0xFF, 0x40}, 30, 0},
    {0xC3, (uint8_t[]){0x00, 0x00, 0x00, 0x50, 0x03, 0x00, 0x00, 0x00, 0x01, 0x80, 0x01}, 11, 0},
    {0xC4, (uint8_t[]){0x00, 0x24, 0x33, 0x80, 0x00, 0xEA, 0x64, 0x32, 0xC8, 0x64, 0xC8, 0x32, 0x90, 0x90, 0x11, 0x06, 0xDC, 0xFA, 0x00, 0x00, 0x80, 0xFE, 0x10, 0x10, 0x00, 0x0A, 0x0A, 0x44, 0x50}, 29, 0},
    {0xC5, (uint8_t[]){0x18, 0x00, 0x00, 0x03, 0xFE, 0x3A, 0x4A, 0x20, 0x30, 0x10, 0x88, 0xDE, 0x0D, 0x08, 0x0F, 0x0F, 0x01, 0x3A, 0x4A, 0x20, 0x10, 0x10, 0x00}, 23, 0},
    {0xC6, (uint8_t[]){0x05, 0x0A, 0x05, 0x0A, 0x00, 0xE0, 0x2E, 0x0B, 0x12, 0x22, 0x12, 0x22, 0x01, 0x03, 0x00, 0x3F, 0x6A, 0x18, 0xC8, 0x22}, 20, 0},
    {0xC7, (uint8_t[]){0x50, 0x32, 0x28, 0x00, 0xA2, 0x80, 0x8F, 0x00, 0x80, 0xFF, 0x07, 0x11, 0x9C, 0x67, 0xFF, 0x24, 0x0C, 0x0D, 0x0E, 0x0F}, 20, 0},
    {0xC9, (uint8_t[]){0x33, 0x44, 0x44, 0x01}, 4, 0},
    {0xCF, (uint8_t[]){0x2C, 0x1E, 0x88, 0x58, 0x13, 0x18, 0x56, 0x18, 0x1E, 0x68, 0x88, 0x00, 0x65, 0x09, 0x22, 0xC4, 0x0C, 0x77, 0x22, 0x44, 0xAA, 0x55, 0x08, 0x08, 0x12, 0xA0, 0x08}, 27, 0},
    {0xD5, (uint8_t[]){0x40, 0x8E, 0x8D, 0x01, 0x35, 0x04, 0x92, 0x74, 0x04, 0x92, 0x74, 0x04, 0x08, 0x6A, 0x04, 0x46, 0x03, 0x03, 0x03, 0x03, 0x82, 0x01, 0x03, 0x00, 0xE0, 0x51, 0xA1, 0x00, 0x00, 0x00}, 30, 0},
    {0xD6, (uint8_t[]){0x10, 0x32, 0x54, 0x76, 0x98, 0xBA, 0xDC, 0xFE, 0x93, 0x00, 0x01, 0x83, 0x07, 0x07, 0x00, 0x07, 0x07, 0x00, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x00, 0x84, 0x00, 0x20, 0x01, 0x00}, 30, 0},
    {0xD7, (uint8_t[]){0x03, 0x01, 0x0B, 0x09, 0x0F, 0x0D, 0x1E, 0x1F, 0x18, 0x1D, 0x1F, 0x19, 0x40, 0x8E, 0x04, 0x00, 0x20, 0xA0, 0x1F}, 19, 0},
    {0xD8, (uint8_t[]){0x02, 0x00, 0x0A, 0x08, 0x0E, 0x0C, 0x1E, 0x1F, 0x18, 0x1D, 0x1F, 0x19}, 12, 0},
    {0xD9, (uint8_t[]){0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F}, 12, 0},
    {0xDD, (uint8_t[]){0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F}, 12, 0},
    {0xDF, (uint8_t[]){0x44, 0x73, 0x4B, 0x69, 0x00, 0x0A, 0x02, 0x90}, 8, 0},
    {0xE0, (uint8_t[]){0x3B, 0x28, 0x10, 0x16, 0x0C, 0x06, 0x11, 0x28, 0x5C, 0x21, 0x0D, 0x35, 0x13, 0x2C, 0x33, 0x28, 0x0D}, 17, 0},
    {0xE1, (uint8_t[]){0x37, 0x28, 0x10, 0x16, 0x0B, 0x06, 0x11, 0x28, 0x5C, 0x21, 0x0D, 0x35, 0x14, 0x2C, 0x33, 0x28, 0x0F}, 17, 0},
    {0xE2, (uint8_t[]){0x3B, 0x07, 0x12, 0x18, 0x0E, 0x0D, 0x17, 0x35, 0x44, 0x32, 0x0C, 0x14, 0x14, 0x36, 0x3A, 0x2F, 0x0D}, 17, 0},
    {0xE3, (uint8_t[]){0x37, 0x07, 0x12, 0x18, 0x0E, 0x0D, 0x17, 0x35, 0x44, 0x32, 0x0C, 0x14, 0x14, 0x36, 0x32, 0x2F, 0x0F}, 17, 0},
    {0xE4, (uint8_t[]){0x3B, 0x07, 0x12, 0x18, 0x0E, 0x0D, 0x17, 0x39, 0x44, 0x2E, 0x0C, 0x14, 0x14, 0x36, 0x3A, 0x2F, 0x0D}, 17, 0},
    {0xE5, (uint8_t[]){0x37, 0x07, 0x12, 0x18, 0x0E, 0x0D, 0x17, 0x39, 0x44, 0x2E, 0x0C, 0x14, 0x14, 0x36, 0x3A, 0x2F, 0x0F}, 17, 0},
    {0xA4, (uint8_t[]){0x85, 0x85, 0x95, 0x82, 0xAF, 0xAA, 0xAA, 0x80, 0x10, 0x30, 0x40, 0x40, 0x20, 0xFF, 0x60, 0x30}, 16, 0},
    {0xA4, (uint8_t[]){0x85, 0x85, 0x95, 0x85}, 4, 0},
    {0xBB, (uint8_t[]){0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 8, 0},
    {0x11, (uint8_t[]){0x00}, 1, 200}, /* SLPOUT */
    {0x29, (uint8_t[]){0x00}, 1, 0},   /* DISPON */
    {0x22, (uint8_t[]){0x00}, 1, 100}, /* ALLPOFF */
    {0x2C, (uint8_t[]){0x00, 0x00, 0x00, 0x00}, 4, 0}, /* RAMWR */
};

/* Send a command (0x02 opcode, QUAD cmd+addr) with optional single-line params.
 * Matches Arduino_ESP32QSPI::writeCommand / writeC8Bytes. */
static void axs_write_command(uint8_t cmd, const void *param, size_t param_bytes)
{
    spi_transaction_t t = {
        .flags = SPI_TRANS_MULTILINE_CMD | SPI_TRANS_MULTILINE_ADDR,
        .cmd = AXS_OP_WRITE_CMD,
        .addr = (uint32_t)cmd << 8,
        .tx_buffer = param,
        .length = param_bytes * 8,
    };
    ESP_ERROR_CHECK(spi_device_polling_transmit(s_lcd_dev, &t));
}

/* Send one color chunk: 0x32 opcode, addr = RAMWRC(0x3C)<<8 (single-line),
 * then QUAD pixel data. Matches Arduino_ESP32QSPI::writePixels: the
 * command+address are sent ONLY on the first chunk of a frame; subsequent
 * chunks are pure quad data (SPI_TRANS_VARIABLE_CMD/ADDR/DUMMY with 0 bits)
 * while CS stays low. Re-sending the command mid-burst injects 32 bits into
 * the quad stream and drifts the image by ~8 pixels per chunk. */
static void axs_write_color_chunk(const void *data, size_t bytes, bool first, bool keep_cs)
{
    spi_transaction_ext_t t = {
        .base = {
            .flags = SPI_TRANS_MODE_QIO | (keep_cs ? SPI_TRANS_CS_KEEP_ACTIVE : 0),
            .tx_buffer = data,
            .length = bytes * 8,
        },
    };
    if (first) {
        t.base.cmd = AXS_OP_WRITE_COLOR;
        t.base.addr = 0x003C00;
    } else {
        t.base.flags |= SPI_TRANS_VARIABLE_CMD | SPI_TRANS_VARIABLE_ADDR | SPI_TRANS_VARIABLE_DUMMY;
    }
    ESP_ERROR_CHECK(spi_device_polling_transmit(s_lcd_dev, &t.base));
}

static void display_init(void)
{
    ESP_LOGI(TAG, "Init QSPI bus");
    const spi_bus_config_t buscfg = {
        .sclk_io_num = PIN_SCK,
        .data0_io_num = PIN_D0,
        .data1_io_num = PIN_D1,
        .data2_io_num = PIN_D2,
        .data3_io_num = PIN_D3,
        .max_transfer_sz = AXS_COLOR_CHUNK,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO));

    ESP_LOGI(TAG, "Add QSPI device (40 MHz, cmd 8b / addr 24b)");
    const spi_device_interface_config_t devcfg = {
        .command_bits = 8,
        .address_bits = 24,
        .dummy_bits = 0,
        .mode = 0,
        .clock_speed_hz = 40 * 1000 * 1000,
        .spics_io_num = PIN_CS,
        .queue_size = 8,
        .flags = SPI_DEVICE_HALFDUPLEX,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(LCD_HOST, &devcfg, &s_lcd_dev));

    /* Hold the bus exclusively so CS_KEEP_ACTIVE chunks are legal in
     * polling transmits (same as Arduino_ESP32QSPI::begin) */
    ESP_ERROR_CHECK(spi_device_acquire_bus(s_lcd_dev, portMAX_DELAY));

    /* Software reset (JC3248W535 has no RST pin), same as Arduino tftInit() */
    axs_write_command(0x01, NULL, 0); /* SWRESET */
    vTaskDelay(pdMS_TO_TICKS(200));

    /* Panel-specific type1 init sequence */
    for (size_t i = 0; i < sizeof(AXS_INIT_TYPE1) / sizeof(AXS_INIT_TYPE1[0]); i++) {
        const axs_init_cmd_t *c = &AXS_INIT_TYPE1[i];
        axs_write_command(c->cmd, c->data, c->data_bytes);
        if (c->delay_ms) {
            vTaskDelay(pdMS_TO_TICKS(c->delay_ms));
        }
    }

    /* Rotation 0 (portrait, RGB order): MADCTL = 0x00, like setRotation(0) */
    const uint8_t madctl = 0x00;
    axs_write_command(0x36, &madctl, 1);

    /* invertDisplay(false) -> INVOFF, as in Arduino_AXS15231B::tftInit() */
    axs_write_command(0x20, NULL, 0);

    ESP_LOGI(TAG, "Display ready");
}

/* ---- Touch init (I2C) ---- */
static void touch_init(void)
{
    gpio_set_direction(TOUCH_RST, GPIO_MODE_OUTPUT);
    gpio_set_level(TOUCH_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(100));
    gpio_set_level(TOUCH_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(100));

    gpio_config_t int_cfg = {
        .pin_bit_mask = (1ULL << TOUCH_INT),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&int_cfg);

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port           = I2C_NUM_0,
        .sda_io_num         = TOUCH_SDA,
        .scl_io_num         = TOUCH_SCL,
        .clk_source         = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt  = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus = NULL;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = TOUCH_ADDR,
        .scl_speed_hz    = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &s_touch_dev));

    ESP_LOGI(TAG, "Touch ready");
}

/* Same command/protocol and coordinate mapping as the Arduino demo.
 * The AXS15231B requires the command write to end with a STOP and the
 * data read to be a separate transaction (like Wire.endTransmission()
 * then Wire.requestFrom()); a repeated-start read returns zeros. */
static bool get_touch(int *tx, int *ty)
{
    uint8_t cmd[11] = {0xb5, 0xab, 0xa5, 0x5a, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00};
    uint8_t d[8];
    if (i2c_master_transmit(s_touch_dev, cmd, sizeof(cmd), 50) != ESP_OK) return false;
    if (i2c_master_receive(s_touch_dev, d, sizeof(d), 50) != ESP_OK) return false;
    if (d[1] == 0) return false;

    uint16_t rx = ((d[2] & 0x0F) << 8) | d[3];
    uint16_t ry = ((d[4] & 0x0F) << 8) | d[5];
    if (rx == 273 && ry == 273) return false;
    if (rx > 2000 || ry > 2000) return false;

    /* The AXS15231B reports physical screen coordinates 1:1. */
    *tx = rx;
    *ty = ry;
    return true;
}

static void touchpad_read_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    static bool was_touched = false;
    static int lx = 0, ly = 0;

    int tx, ty;
    if (get_touch(&tx, &ty)) {
        was_touched = true;
        lx = tx; /* AXS15231B reports physical screen coordinates 1:1 */
        ly = ty;
        data->state = LV_INDEV_STATE_PRESSED;
        data->point.x = lx;
        data->point.y = ly;
    } else if (was_touched) {
        was_touched = false;
        data->state = LV_INDEV_STATE_RELEASED;
        data->point.x = lx;
        data->point.y = ly;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

/* ---- LVGL flush: full-frame push, like the demo's canvas flush ---- */
static void flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    (void)area;

    /* Full-screen window (the demo always writes the whole 320x480 frame) */
    const uint8_t caset[4] = {0x00, 0x00, 0x01, 0x3F}; /* CASET 0..319 */
    const uint8_t raset[4] = {0x00, 0x00, 0x01, 0xDF}; /* RASET 0..479 */
    axs_write_command(0x2A, caset, 4);
    axs_write_command(0x2B, raset, 4);
    axs_write_command(0x2C, NULL, 0); /* RAMWR */

    /* Push the frame in AXS_COLOR_CHUNK bursts, byte-swapping RGB565 LE->BE
     * into the DMA staging buffer (writePixels packs MSB-first on the wire) */
    size_t total = LCD_FRAME_BYTES;
    const uint8_t *src = px_map;
    bool first = true;
    while (total) {
        size_t chunk = (total > AXS_COLOR_CHUNK) ? AXS_COLOR_CHUNK : total;
        for (size_t i = 0; i < chunk; i += 2) {
            s_dma_buf[i] = src[i + 1];
            s_dma_buf[i + 1] = src[i];
        }
        axs_write_color_chunk(s_dma_buf, chunk, first, total > chunk);
        first = false;
        src += chunk;
        total -= chunk;
    }
    lv_display_flush_ready(disp);
}

/* LVGL needs its internal tick advanced; without esp_lvgl_port we do it with
 * a 1 ms esp_timer (esp_lvgl_port does the same in esp_lvgl_port.c:293) */
static void lvgl_tick_cb(void *arg)
{
    lv_tick_inc(1);
}

/* ---- LVGL task (core 1, low priority, like the Arduino demo) ---- */
static void lvgl_task(void *arg)
{
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    while (1) {
        lv_timer_handler();
        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

/* ---- UI (port of JC3248W535_demo.ino createUI) ---- */
LV_FONT_DECLARE(lv_font_fa_solid_14);

#define C_BG0     lv_color_hex(0x0A0B0D)
#define C_BG1     lv_color_hex(0x0D1626)
#define C_CARD    lv_color_hex(0x12151B)
#define C_CARD2   lv_color_hex(0x181C26)
#define C_SURF    lv_color_hex(0x20242E)
#define C_BORDER  lv_color_hex(0x313845)
#define C_GRY     lv_color_hex(0x9AA1AE)
#define C_GRY2    lv_color_hex(0x5E6673)
#define C_DIM     lv_color_hex(0x3A414D)
#define C_WHT     lv_color_hex(0xF5F7FA)
#define C_ACCENT  lv_color_hex(0x1269EB)
#define C_ACCENT2 lv_color_hex(0x2FA0F5)
#define C_TEAL    lv_color_hex(0x2FA0F5)
#define C_ORG     lv_color_hex(0xFFB74D)
#define C_BLU     lv_color_hex(0x4DA6FF)
#define C_RED     lv_color_hex(0xFF5A5F)
#define C_SHD     lv_color_hex(0x000004)

static int v_curT = 26;
static int v_waterLvl = 65;
static bool v_pump = false;
static int v_speed = 0;
static bool v_systemOn = false;

static int v_hour = 14, v_min = 30, v_sec = 0;

static lv_obj_t *lblTemp, *lblState, *lblTempUnit, *lblWaterPct, *barWater;
static lv_obj_t *swSystem;
static lv_obj_t *imgSnow, *btnA, *btnB;
static lv_obj_t *dotWater, *dotPump, *dotSpeed, *lblWaterTitle, *lblPumpTitle, *lblSpeed;
static lv_obj_t *lblClockTime;
static lv_obj_t *icoTherm;
static lv_obj_t *lblSysPill, *lblPumpState;

LV_IMAGE_DECLARE(img_snow_blue);
LV_IMAGE_DECLARE(img_snow_gray);

static void updatePumpVisuals(void);
static void updateSpeedVisuals(void);

static void updateSpeedVisuals(void)
{
    if (!v_systemOn) {
        lv_obj_add_state(btnA, LV_STATE_DISABLED);
        lv_obj_add_state(btnB, LV_STATE_DISABLED);
        lv_obj_set_style_bg_color(btnA, C_SURF, 0);
        lv_obj_set_style_text_color(btnA, C_GRY, 0);
        lv_obj_set_style_shadow_color(btnA, C_SHD, 0);
        lv_obj_set_style_bg_color(btnB, C_SURF, 0);
        lv_obj_set_style_text_color(btnB, C_GRY, 0);
        lv_obj_set_style_shadow_color(btnB, C_SHD, 0);
        lv_obj_set_style_text_color(dotSpeed, C_GRY, 0);
        return;
    }
    lv_obj_clear_state(btnA, LV_STATE_DISABLED);
    lv_obj_clear_state(btnB, LV_STATE_DISABLED);
    lv_obj_set_style_text_color(dotSpeed, C_TEAL, 0);
    if (v_speed == 1) {
        lv_obj_set_style_bg_color(btnA, C_ACCENT, 0);
        lv_obj_set_style_text_color(btnA, C_WHT, 0);
        lv_obj_set_style_shadow_color(btnA, C_ACCENT, 0);
        lv_obj_set_style_bg_color(btnB, C_SURF, 0);
        lv_obj_set_style_text_color(btnB, C_GRY, 0);
        lv_obj_set_style_shadow_color(btnB, C_SHD, 0);
    } else {
        lv_obj_set_style_bg_color(btnB, C_ACCENT, 0);
        lv_obj_set_style_text_color(btnB, C_WHT, 0);
        lv_obj_set_style_shadow_color(btnB, C_ACCENT, 0);
        lv_obj_set_style_bg_color(btnA, C_SURF, 0);
        lv_obj_set_style_text_color(btnA, C_GRY, 0);
        lv_obj_set_style_shadow_color(btnA, C_SHD, 0);
    }
}

static void updatePumpVisuals(void)
{
    if (v_pump) {
        lv_image_set_src(imgSnow, &img_snow_blue);
        lv_label_set_text(lblPumpState, "ACTIVA");
        lv_obj_set_style_text_color(lblPumpState, C_ACCENT2, 0);
        lv_obj_set_style_text_color(dotPump, C_ACCENT, 0);
    } else {
        lv_image_set_src(imgSnow, &img_snow_gray);
        lv_label_set_text(lblPumpState, "DETENIDA");
        lv_obj_set_style_text_color(lblPumpState, C_GRY, 0);
        lv_obj_set_style_text_color(dotPump, C_GRY, 0);
    }
    updateSpeedVisuals();
}

static void onSystem(lv_event_t *e)
{
    (void)e;
    v_systemOn = lv_obj_has_state(swSystem, LV_STATE_CHECKED);
    if (v_systemOn) {
        lv_obj_set_style_bg_color(barWater, v_waterLvl < 30 ? C_RED : C_TEAL, LV_PART_INDICATOR);
        lv_obj_set_style_text_color(lblWaterPct, v_waterLvl < 30 ? C_RED : C_WHT, 0);
        lv_obj_set_style_text_color(dotWater, C_TEAL, 0);
        lv_obj_set_style_text_color(lblWaterTitle, C_GRY, 0);
        lv_obj_set_style_text_color(lblPumpTitle, C_GRY, 0);
        lv_obj_set_style_text_color(lblSpeed, C_GRY, 0);
        lv_label_set_text(lblSysPill, "ACTIVO");
        lv_obj_set_style_text_color(lblSysPill, C_TEAL, 0);
        lv_obj_set_style_border_color(lblSysPill, C_TEAL, 0);
    } else {
        lv_obj_set_style_bg_color(barWater, C_SURF, LV_PART_INDICATOR);
        lv_obj_set_style_text_color(lblWaterPct, C_GRY, 0);
        lv_obj_set_style_text_color(dotWater, C_GRY, 0);
        lv_obj_set_style_text_color(lblWaterTitle, C_GRY, 0);
        lv_obj_set_style_text_color(lblPumpTitle, C_GRY, 0);
        lv_obj_set_style_text_color(lblSpeed, C_GRY, 0);
        lv_label_set_text(lblSysPill, "APAGADO");
        lv_obj_set_style_text_color(lblSysPill, C_GRY, 0);
        lv_obj_set_style_border_color(lblSysPill, C_BORDER, 0);
        v_pump = false; /* turning the system off also stops the pump */
    }
    updatePumpVisuals();
    updateSpeedVisuals();
}

static void onSnow(lv_event_t *e)
{
    (void)e;
    if (!v_systemOn) return; /* pump only runs while the system is active */
    v_pump = !v_pump;
    updatePumpVisuals();
    updateSpeedVisuals();
}

static void onSpeed(lv_event_t *e)
{
    if (!v_systemOn) return;
    v_speed = ((int)(intptr_t)lv_event_get_user_data(e) == 1) ? 1 : 0; /* A = ALTO, B = BAJA */
    updateSpeedVisuals();
}

static lv_obj_t *makeCard(lv_obj_t *parent, int x, int y, int w, int h)
{
    lv_obj_t *card = lv_obj_create(parent);
    lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(card, x, y);
    lv_obj_set_size(card, w, h);
    lv_obj_set_style_bg_color(card, C_CARD, 0);
    lv_obj_set_style_bg_grad_color(card, C_CARD2, 0);
    lv_obj_set_style_bg_grad_dir(card, LV_GRAD_DIR_VER, 0);
    lv_obj_set_style_border_width(card, 1, 0);
    lv_obj_set_style_border_color(card, C_BORDER, 0);
    lv_obj_set_style_border_opa(card, LV_OPA_50, 0);
    lv_obj_set_style_radius(card, 18, 0);
    lv_obj_set_style_shadow_width(card, 10, 0);
    lv_obj_set_style_shadow_ofs_x(card, 0, 0);
    lv_obj_set_style_shadow_ofs_y(card, 5, 0);
    lv_obj_set_style_shadow_color(card, C_SHD, 0);
    lv_obj_set_style_pad_all(card, 0, 0);
    return card;
}

static lv_obj_t *createFanBtn(lv_obj_t *parent, int x, int y, int w, int h,
                              const char *letter, lv_event_cb_t cb, void *udata,
                              lv_color_t bg, lv_color_t fg)
{
    lv_obj_t *btn = lv_button_create(parent);
    lv_obj_remove_flag(btn, LV_OBJ_FLAG_SCROLL_ON_FOCUS);
    lv_obj_set_pos(btn, x, y);
    lv_obj_set_size(btn, w, h);
    lv_obj_set_style_bg_color(btn, bg, 0);
    lv_obj_set_style_text_color(btn, fg, 0);
    lv_obj_set_style_radius(btn, 12, 0);
    lv_obj_set_style_border_width(btn, 1, 0);
    lv_obj_set_style_border_color(btn, C_BORDER, 0);
    lv_obj_set_style_border_opa(btn, LV_OPA_50, 0);
    lv_obj_set_style_shadow_width(btn, 6, 0);
    lv_obj_set_style_shadow_ofs_x(btn, 0, 0);
    lv_obj_set_style_shadow_ofs_y(btn, 3, 0);
    lv_obj_set_style_shadow_color(btn, C_SHD, 0);
    lv_obj_set_style_pad_all(btn, 0, 0);
    lv_obj_set_layout(btn, LV_LAYOUT_FLEX);
    lv_obj_set_flex_flow(btn, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(btn, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(btn, 0, 0);
    lv_obj_t *ico = lv_label_create(btn);
    lv_label_set_text(ico, "\uF863");
    lv_obj_set_style_text_font(ico, &lv_font_fa_solid_14, 0);
    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, letter);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_14, 0);
    if (cb) lv_obj_add_event_cb(btn, cb, LV_EVENT_RELEASED, udata);
    return btn;
}

static void clockTimer(lv_timer_t *t);
static void demoTimer(lv_timer_t *t);

static void create_ui(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, C_BG0, 0);
    lv_obj_set_style_bg_grad_color(scr, C_BG1, 0);
    lv_obj_set_style_bg_grad_dir(scr, LV_GRAD_DIR_VER, 0);

    /* ---- header ---- */
    lv_obj_t *lblTitle = lv_label_create(scr);
    lv_label_set_text(lblTitle, "AIR CONTROL");
    lv_obj_set_style_text_color(lblTitle, C_WHT, 0);
    lv_obj_set_style_text_font(lblTitle, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_letter_space(lblTitle, 3, 0);
    lv_obj_align(lblTitle, LV_ALIGN_TOP_LEFT, 12, 10);

    lblSysPill = lv_label_create(scr);
    lv_label_set_text(lblSysPill, "APAGADO");
    lv_obj_set_style_text_font(lblSysPill, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lblSysPill, C_GRY, 0);
    lv_obj_set_style_bg_color(lblSysPill, C_CARD, 0);
    lv_obj_set_style_bg_opa(lblSysPill, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(lblSysPill, 14, 0);
    lv_obj_set_style_pad_left(lblSysPill, 12, 0);
    lv_obj_set_style_pad_right(lblSysPill, 12, 0);
    lv_obj_set_style_pad_top(lblSysPill, 3, 0);
    lv_obj_set_style_pad_bottom(lblSysPill, 3, 0);
    lv_obj_set_style_border_width(lblSysPill, 1, 0);
    lv_obj_set_style_border_color(lblSysPill, C_BORDER, 0);
    lv_obj_align(lblSysPill, LV_ALIGN_TOP_RIGHT, -12, 8);

    lv_obj_t *headerLine = lv_obj_create(scr);
    lv_obj_remove_flag(headerLine, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(headerLine, LCD_H_RES - 24, 2);
    lv_obj_align(headerLine, LV_ALIGN_TOP_MID, 0, 32);
    lv_obj_set_style_radius(headerLine, 1, 0);
    lv_obj_set_style_bg_color(headerLine, C_ACCENT, 0);
    lv_obj_set_style_bg_grad_color(headerLine, C_TEAL, 0);
    lv_obj_set_style_bg_grad_dir(headerLine, LV_GRAD_DIR_HOR, 0);
    lv_obj_set_style_border_width(headerLine, 0, 0);

    /* ---- temperature hero card (thermostat style) ---- */
    lv_obj_t *cardTemp = makeCard(scr, 10, 40, 300, 164);

    icoTherm = lv_label_create(cardTemp);
    lv_label_set_text(icoTherm, "\uF2C9");
    lv_obj_set_style_text_font(icoTherm, &lv_font_fa_solid_14, 0);
    lv_obj_set_style_text_color(icoTherm, C_BLU, 0);
    lv_obj_align(icoTherm, LV_ALIGN_TOP_LEFT, 16, 14);

    lv_obj_t *lblTempTitle = lv_label_create(cardTemp);
    lv_label_set_text(lblTempTitle, "TEMPERATURA");
    lv_obj_set_style_text_color(lblTempTitle, C_GRY, 0);
    lv_obj_set_style_text_font(lblTempTitle, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_letter_space(lblTempTitle, 2, 0);
    lv_obj_align_to(lblTempTitle, icoTherm, LV_ALIGN_OUT_RIGHT_MID, 8, 0);

    lblTemp = lv_label_create(cardTemp);
    char tbuf[8];
    snprintf(tbuf, sizeof(tbuf), "%d", v_curT);
    lv_label_set_text(lblTemp, tbuf);
    lv_obj_set_style_text_color(lblTemp, C_WHT, 0);
    lv_obj_set_style_text_font(lblTemp, &lv_font_montserrat_40, 0);
    lv_obj_set_style_text_letter_space(lblTemp, 2, 0);
    lv_obj_align(lblTemp, LV_ALIGN_TOP_MID, -14, 54);

    lblTempUnit = lv_label_create(cardTemp);
    lv_label_set_text(lblTempUnit, "\u00B0C");
    lv_obj_set_style_text_color(lblTempUnit, C_GRY, 0);
    lv_obj_set_style_text_font(lblTempUnit, &lv_font_montserrat_20, 0);
    lv_obj_align_to(lblTempUnit, lblTemp, LV_ALIGN_OUT_TOP_RIGHT, 6, 8);

    lblState = lv_label_create(cardTemp);
    lv_label_set_text(lblState, "CALIDO");
    lv_obj_set_style_text_color(lblState, C_ORG, 0);
    lv_obj_set_style_text_font(lblState, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_letter_space(lblState, 2, 0);
    lv_obj_align(lblState, LV_ALIGN_TOP_MID, 0, 108);

    lv_obj_t *lblRange = lv_label_create(cardTemp);
    lv_label_set_text(lblRange, "RANGO 18-26\u00B0C");
    lv_obj_set_style_text_color(lblRange, C_GRY, 0);
    lv_obj_set_style_text_font(lblRange, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_letter_space(lblRange, 1, 0);
    lv_obj_align(lblRange, LV_ALIGN_TOP_MID, 0, 146);

    /* ---- clock + water card ---- */
    lv_obj_t *cardClock = makeCard(scr, 10, 212, 300, 60);

    lblClockTime = lv_label_create(cardClock);
    lv_label_set_text(lblClockTime, "14:30:00");
    lv_obj_set_style_text_color(lblClockTime, C_TEAL, 0);
    lv_obj_set_style_text_font(lblClockTime, &lv_font_montserrat_24, 0);
    lv_obj_align(lblClockTime, LV_ALIGN_TOP_LEFT, 18, 8);

    lv_obj_t *lblClockDate = lv_label_create(cardClock);
    lv_label_set_text(lblClockDate, "01 JUL 2026");
    lv_obj_set_style_text_color(lblClockDate, C_GRY, 0);
    lv_obj_set_style_text_font(lblClockDate, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_letter_space(lblClockDate, 1, 0);
    lv_obj_align(lblClockDate, LV_ALIGN_TOP_LEFT, 18, 38);

    lv_obj_t *div2 = lv_obj_create(cardClock);
    lv_obj_remove_flag(div2, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(div2, 1, 44);
    lv_obj_align(div2, LV_ALIGN_LEFT_MID, 150, 0);
    lv_obj_set_style_bg_color(div2, C_BORDER, 0);
    lv_obj_set_style_border_width(div2, 0, 0);
    lv_obj_set_style_radius(div2, 0, 0);

    dotWater = lv_label_create(cardClock);
    lv_label_set_text(dotWater, "\uF043");
    lv_obj_set_style_text_font(dotWater, &lv_font_fa_solid_14, 0);
    lv_obj_set_style_text_color(dotWater, C_TEAL, 0);
    lv_obj_align(dotWater, LV_ALIGN_TOP_LEFT, 160, 10);

    lblWaterTitle = lv_label_create(cardClock);
    lv_label_set_text(lblWaterTitle, "AGUA");
    lv_obj_set_style_text_color(lblWaterTitle, C_GRY, 0);
    lv_obj_set_style_text_font(lblWaterTitle, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_letter_space(lblWaterTitle, 1, 0);
    lv_obj_align_to(lblWaterTitle, dotWater, LV_ALIGN_OUT_RIGHT_MID, 6, 0);

    lblWaterPct = lv_label_create(cardClock);
    char wbuf[8];
    snprintf(wbuf, sizeof(wbuf), "%d%%", v_waterLvl);
    lv_label_set_text(lblWaterPct, wbuf);
    lv_obj_set_style_text_color(lblWaterPct, C_WHT, 0);
    lv_obj_set_style_text_font(lblWaterPct, &lv_font_montserrat_16, 0);
    lv_obj_align(lblWaterPct, LV_ALIGN_TOP_RIGHT, -12, 8);

    barWater = lv_bar_create(cardClock);
    lv_obj_set_size(barWater, 90, 12);
    lv_obj_align(barWater, LV_ALIGN_TOP_LEFT, 160, 38);
    lv_bar_set_range(barWater, 0, 100);
    lv_bar_set_value(barWater, v_waterLvl, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(barWater, C_SURF, LV_PART_MAIN);
    lv_obj_set_style_bg_color(barWater, C_TEAL, LV_PART_INDICATOR);
    lv_obj_set_style_radius(barWater, 6, 0);
    lv_obj_set_style_anim_time(barWater, 300, 0);
    lv_obj_set_style_border_width(barWater, 0, 0);

    lv_obj_align_to(lblWaterPct, barWater, LV_ALIGN_OUT_RIGHT_MID, 8, 0);

    /* ---- mode + speed card (two columns) ---- */
    lv_obj_t *card3 = makeCard(scr, 10, 280, 300, 160);

    dotPump = lv_label_create(card3);
    lv_label_set_text(dotPump, "\uF2C9");
    lv_obj_set_style_text_font(dotPump, &lv_font_fa_solid_14, 0);
    lv_obj_set_style_text_color(dotPump, C_ACCENT, 0);
    lv_obj_align(dotPump, LV_ALIGN_TOP_LEFT, 16, 10);

    lblPumpTitle = lv_label_create(card3);
    lv_label_set_text(lblPumpTitle, "BOMBA");
    lv_obj_set_style_text_color(lblPumpTitle, C_GRY, 0);
    lv_obj_set_style_text_font(lblPumpTitle, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_letter_space(lblPumpTitle, 2, 0);
    lv_obj_align_to(lblPumpTitle, dotPump, LV_ALIGN_OUT_RIGHT_MID, 8, 0);

    imgSnow = lv_image_create(card3);
    lv_image_set_src(imgSnow, &img_snow_gray);
    lv_obj_add_flag(imgSnow, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(imgSnow, LV_OBJ_FLAG_PRESS_LOCK);
    lv_obj_set_pos(imgSnow, 27, 30);
    lv_obj_add_event_cb(imgSnow, onSnow, LV_EVENT_CLICKED, NULL);

    lblPumpState = lv_label_create(card3);
    lv_label_set_text(lblPumpState, "DETENIDA");
    lv_obj_set_style_text_color(lblPumpState, C_GRY, 0);
    lv_obj_set_style_text_font(lblPumpState, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_letter_space(lblPumpState, 1, 0);
    lv_obj_set_pos(lblPumpState, 16, 130);
    lv_obj_set_width(lblPumpState, 130);
    lv_obj_set_style_text_align(lblPumpState, LV_TEXT_ALIGN_CENTER, 0);

    lv_obj_t *divider = lv_obj_create(card3);
    lv_obj_remove_flag(divider, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(divider, 1, 140);
    lv_obj_align(divider, LV_ALIGN_LEFT_MID, 150, 0);
    lv_obj_set_style_bg_color(divider, C_BORDER, 0);
    lv_obj_set_style_border_width(divider, 0, 0);
    lv_obj_set_style_radius(divider, 0, 0);

    dotSpeed = lv_label_create(card3);
    lv_label_set_text(dotSpeed, "\uF863");
    lv_obj_set_style_text_font(dotSpeed, &lv_font_fa_solid_14, 0);
    lv_obj_set_style_text_color(dotSpeed, C_TEAL, 0);
    lv_obj_align(dotSpeed, LV_ALIGN_TOP_LEFT, 166, 10);

    lblSpeed = lv_label_create(card3);
    lv_label_set_text(lblSpeed, "VELOCIDAD");
    lv_obj_set_style_text_color(lblSpeed, C_GRY, 0);
    lv_obj_set_style_text_font(lblSpeed, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_letter_space(lblSpeed, 2, 0);
    lv_obj_align_to(lblSpeed, dotSpeed, LV_ALIGN_OUT_RIGHT_MID, 8, 0);

    btnA = createFanBtn(card3, 160, 34, 130, 44, "A", onSpeed, (void *)(intptr_t)1, C_SURF, C_GRY);
    btnB = createFanBtn(card3, 160, 84, 130, 44, "B", onSpeed, (void *)(intptr_t)0, C_SURF, C_GRY);

    /* ---- system card ---- */
    lv_obj_t *card4 = makeCard(scr, 10, 448, 300, 32);

    lv_obj_t *dotSys = lv_label_create(card4);
    lv_label_set_text(dotSys, "\uF013");
    lv_obj_set_style_text_font(dotSys, &lv_font_fa_solid_14, 0);
    lv_obj_set_style_text_color(dotSys, C_ACCENT, 0);
    lv_obj_align(dotSys, LV_ALIGN_TOP_LEFT, 16, 9);

    lv_obj_t *lblSys = lv_label_create(card4);
    lv_label_set_text(lblSys, "SISTEMA");
    lv_obj_set_style_text_color(lblSys, C_GRY, 0);
    lv_obj_set_style_text_font(lblSys, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_letter_space(lblSys, 2, 0);
    lv_obj_align_to(lblSys, dotSys, LV_ALIGN_OUT_RIGHT_MID, 8, 0);

    swSystem = lv_switch_create(card4);
    lv_obj_set_size(swSystem, 66, 28);
    lv_obj_align(swSystem, LV_ALIGN_TOP_RIGHT, -12, 2);
    lv_obj_add_event_cb(swSystem, onSystem, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_set_style_bg_color(swSystem, C_SURF, LV_STATE_DEFAULT);
    lv_obj_set_style_bg_color(swSystem, C_ACCENT, LV_STATE_CHECKED);
    lv_obj_set_style_bg_color(swSystem, C_WHT, LV_PART_KNOB);
    lv_obj_clear_state(swSystem, LV_STATE_CHECKED);

    onSystem(NULL);

    lv_timer_create(clockTimer, 1000, NULL);
    lv_timer_create(demoTimer, 3000, NULL);
}

static void clockTimer(lv_timer_t *t)
{
    (void)t;
    v_sec++;
    if (v_sec >= 60) { v_sec = 0; v_min++; }
    if (v_min >= 60) { v_min = 0; v_hour++; }
    if (v_hour >= 24) { v_hour = 0; }

    char buf[12];
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d", v_hour, v_min, v_sec);
    lv_label_set_text(lblClockTime, buf);
}

static void demoTimer(lv_timer_t *t)
{
    (void)t;
    int temps[] = {16, 18, 20, 22, 24, 26, 28, 30, 32, 34};
    int waters[] = {0, 20, 40, 60, 80, 100, 80, 60, 40, 20};
    static int idx = 0;
    idx = (idx + 1) % 10;

    v_curT = temps[idx];
    if (v_systemOn) v_waterLvl = waters[idx];

    lv_color_t col;
    const char *state;
    if (v_curT <= 20)      { col = C_BLU; state = "FRIO"; }
    else if (v_curT <= 28) { col = C_ORG; state = "CALIDO"; }
    else                   { col = C_RED; state = "CALOR"; }

    char buf[8];
    snprintf(buf, sizeof(buf), "%d", v_curT);
    lv_label_set_text(lblTemp, buf);
    lv_obj_set_style_text_color(lblTemp, C_WHT, 0);
    lv_label_set_text(lblState, state);
    lv_obj_set_style_text_color(lblState, col, 0);
    lv_obj_set_style_text_color(icoTherm, col, 0);

    if (v_systemOn) {
        lv_bar_set_value(barWater, v_waterLvl, LV_ANIM_ON);
        snprintf(buf, sizeof(buf), "%d%%", v_waterLvl);
        lv_label_set_text(lblWaterPct, buf);
        if (v_waterLvl < 30) {
            lv_obj_set_style_bg_color(barWater, C_RED, LV_PART_INDICATOR);
            lv_obj_set_style_text_color(lblWaterPct, C_RED, 0);
        } else {
            lv_obj_set_style_bg_color(barWater, C_TEAL, LV_PART_INDICATOR);
            lv_obj_set_style_text_color(lblWaterPct, C_WHT, 0);
        }
    }
}

/* ---- app_main ---- */
void app_main(void)
{
    ESP_LOGI(TAG, "Air Control starting");

    backlight_init();
    s_dma_buf = heap_caps_malloc(AXS_COLOR_CHUNK, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    assert(s_dma_buf);
    display_init();

#if ORIENTATION_TEST
    /* Orientation test pattern: red top half, green bottom half, a white
     * 10x10 square at the origin. CASET(0..319) RASET(0..479). */
    ESP_LOGI(TAG, "Orientation test pattern");
    const uint8_t caset[4] = {0x00, 0x00, 0x01, 0x3F};
    const uint8_t raset[4] = {0x00, 0x00, 0x01, 0xDF};
    axs_write_command(0x2A, caset, 4);
    axs_write_command(0x2B, raset, 4);
    axs_write_command(0x2C, NULL, 0);

    size_t off;
    bool first = true;
    for (off = 0; off < (size_t)320 * 480; off += 1024) { /* 1024 px chunks */
        size_t npx = 320 * 480 - off;
        if (npx > 1024) npx = 1024;
        for (size_t i = 0; i < npx; i++) {
            size_t g = off + i;
            uint16_t y = g / 320, x = g % 320;
            uint16_t c = (y < 240) ? 0xF800 : 0x07E0;
            if (y < 10 && x < 10) c = 0xFFFF;
            s_dma_buf[i * 2] = (uint8_t)(c >> 8);
            s_dma_buf[i * 2 + 1] = (uint8_t)(c & 0xFF);
        }
        bool last = (off + npx >= (size_t)320 * 480);
        axs_write_color_chunk(s_dma_buf, npx * 2, first, !last);
        first = false;
    }
    ESP_LOGI(TAG, "Pattern done");
    while (1) { vTaskDelay(pdMS_TO_TICKS(1000)); }
#endif

    touch_init();

    lv_init();

    /* Full frame for LVGL in PSRAM (demo uses a PSRAM canvas of the same size) */
    void *frame = heap_caps_malloc(LCD_FRAME_BYTES, MALLOC_CAP_SPIRAM);
    assert(frame);

    lv_display_t *disp = lv_display_create(LCD_H_RES, LCD_V_RES);
    lv_display_set_flush_cb(disp, flush_cb);
    lv_display_set_buffers(disp, frame, NULL, LCD_FRAME_BYTES, LV_DISPLAY_RENDER_MODE_FULL);

    lv_indev_t *indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, touchpad_read_cb);
    lv_indev_set_display(indev, disp);

    esp_timer_handle_t tick_timer = NULL;
    esp_timer_create_args_t tick_args = {
        .callback = lvgl_tick_cb,
        .name = "lvgl_tick",
    };
    ESP_ERROR_CHECK(esp_timer_create(&tick_args, &tick_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(tick_timer, 1000));

    create_ui();

    xTaskCreatePinnedToCore(lvgl_task, "lvgl", 8192, NULL, 1, NULL, 1);

    ESP_LOGI(TAG, "UI ready");
}
