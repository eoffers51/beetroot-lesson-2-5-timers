/*
 * Beetroot Academy lesson 2.5 - Timers. Exhaust fan on an ESP32-S3.
 *
 * The fan is simulated by the onboard RGB LED of the YD-ESP32-S3:
 * one colour = fan running, dark = fan stopped.
 *
 * T01: project, LED driver, first sign of life.
 * The single wait in app_main() is allowed in T01 only; T02 removes it.
 */

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led_strip.h"

/* U1 (XL-5050RGBC-WS2812B) DI is on GPIO48 through link "RGB"
 * [yd-esp32-s3 card, On-board parts, Pins J2-16; SCH].
 * The module is ESP32-S3-N16R8, so GPIO48 is a 3.3 V pin (1.8 V only on R16V)
 * [yd-esp32-s3 card, MOD p.12]. */
#define FAN_LED_GPIO            (48)
#define FAN_LED_COUNT           (1)     /* one LED on the board, DO not connected */
#define FAN_LED_INDEX           (0)

/* RMT tick: 0 selects the driver default of 10 MHz (led_strip_rmt.h, KI-129). */
#define FAN_LED_RMT_RES_HZ      (10U * 1000U * 1000U)

/* "Fan running" colour, 0..255 per channel. Low value: the LED is very bright. */
#define FAN_ON_RED              (0U)
#define FAN_ON_GREEN            (0U)
#define FAN_ON_BLUE             (32U)

#define T01_SHOW_TIME_MS        (1000U)

static const char *TAG = "fan";

/* File-wide handle of the LED driver [barr-c-2018, 7.1.j, p.61]. */
static led_strip_handle_t g_fan_led;

static void
fan_led_init (void)
{
    led_strip_config_t strip_config = {
        .strip_gpio_num         = FAN_LED_GPIO,
        .max_leds               = FAN_LED_COUNT,
        .led_model              = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,  /* WS2812 byte order */
        .flags = { .invert_out = 0 },
    };

    led_strip_rmt_config_t rmt_config = {
        /* APB on the ESP32-S3: esp-idf v6.1.1,
         * components/soc/esp32s3/include/soc/clk_tree_defs.h:224 */
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = FAN_LED_RMT_RES_HZ,
        .mem_block_symbols = 0,                  /* 0 = driver default size */
        .flags = { .with_dma = 0 },              /* one LED: no DMA needed */
    };

    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &g_fan_led));
    ESP_ERROR_CHECK(led_strip_clear(g_fan_led));  /* start with the fan off */
}

/* Switch the simulated fan. b_is_on: true = running colour, false = dark
 * [barr-c-2018, 7.1.m, p.61]. Sends one data frame on GPIO48. */
static void
fan_set (bool b_is_on)
{
    if (b_is_on)
    {
        ESP_ERROR_CHECK(led_strip_set_pixel(g_fan_led, FAN_LED_INDEX,
                                            FAN_ON_RED, FAN_ON_GREEN, FAN_ON_BLUE));
        ESP_ERROR_CHECK(led_strip_refresh(g_fan_led));
    }
    else
    {
        ESP_ERROR_CHECK(led_strip_clear(g_fan_led));
    }
}

void
app_main (void)
{
    fan_led_init();
    ESP_LOGI(TAG, "boot: fan LED on GPIO%d ready", FAN_LED_GPIO);

    fan_set(true);
    ESP_LOGI(TAG, "FAN ON");
    vTaskDelay(pdMS_TO_TICKS(T01_SHOW_TIME_MS));   /* T01 only, removed in T02 */
    fan_set(false);
    ESP_LOGI(TAG, "FAN OFF");
}
