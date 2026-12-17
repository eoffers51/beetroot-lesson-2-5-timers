/*
 * Beetroot Academy lesson 2.5 - Timers. Exhaust fan on an ESP32-S3.
 *
 * The fan is simulated by the onboard RGB LED of the YD-ESP32-S3:
 * one colour = fan running, dark = fan stopped.
 *
 * T01: project, LED driver, first sign of life.
 * T02: the fan cycle with two esp_timer timers. No waits, no loop, no task of
 *      our own: app_main() starts the timers and returns.
 *
 *   periodic timer "fan_period" (every FAN_PERIOD_S) --> fan_cycle_start()
 *        fan ON, then starts the one-shot timer
 *   one-shot timer "fan_off" (FAN_ON_TIME_S later)   --> fan_off_cb()
 *        fan OFF
 *
 * Both callbacks run in the esp_timer task (task dispatch, the default)
 * [esp-idf-headers, esp_timer.h, lines 20-39].
 *
 * T03: a task watchdog (TWDT) user "fan_timers" is reset by a 1 s periodic
 *      heartbeat timer, also run by the esp_timer task. If that task stops
 *      running callbacks, the TWDT reports it after CONFIG_ESP_TASK_WDT_TIMEOUT_S.
 *      FAN_FAULT_BLOCK 1 makes the fan-off callback block on purpose.
 *
 * T04: the LED colour shows the state: dim green = waiting, blue = fan
 *      running, red = the last reset came from the task watchdog. The red
 *      colour is held by a one-shot timer, then the cycle starts.
 */

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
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

/* State colours, 0..255 per channel. Low values: the LED is very bright. */
#define FAN_ON_RED              (0U)    /* fan running: blue */
#define FAN_ON_GREEN            (0U)
#define FAN_ON_BLUE             (32U)
#define WAIT_RED                (0U)    /* fan stopped, waiting: dim green */
#define WAIT_GREEN              (4U)
#define WAIT_BLUE               (0U)
#define FAULT_RED               (32U)   /* last reset by the task watchdog: red */
#define FAULT_GREEN             (0U)
#define FAULT_BLUE              (0U)

/* How long the fault colour is shown after a watchdog reset. */
#define FAULT_SHOW_US           (3ULL * 1000000ULL)

/* Schedule. Release values from the homework: 15 min ON every 60 min.
 * FAN_DEBUG_TIMING 1 keeps the same 1:4 ratio in seconds (homework allows it). */
#define FAN_DEBUG_TIMING        (1)

#if FAN_DEBUG_TIMING
#define FAN_PERIOD_S            (8U)
#define FAN_ON_TIME_S           (2U)
#else
#define FAN_PERIOD_S            (60U * 60U)     /* 1 hour */
#define FAN_ON_TIME_S           (15U * 60U)     /* 15 minutes */
#endif

/* The fan must be off before the next period starts. */
_Static_assert(FAN_ON_TIME_S < FAN_PERIOD_S, "FAN_ON_TIME_S must be shorter than FAN_PERIOD_S");

/* esp_timer takes microseconds (uint64_t) [esp-idf-headers, esp_timer.h, lines 165, 197]. */
#define US_PER_S                (1000000ULL)
#define FAN_PERIOD_US           ((uint64_t)FAN_PERIOD_S * US_PER_S)
#define FAN_ON_TIME_US          ((uint64_t)FAN_ON_TIME_S * US_PER_S)
#define US_PER_MS               (1000LL)

/* Heartbeat: must be well below the TWDT timeout. The timeout is 5 s in this
 * project's sdkconfig (CONFIG_ESP_TASK_WDT_TIMEOUT_S=5, firmware/sdkconfig:2035). */
#define HEARTBEAT_PERIOD_US     (1ULL * US_PER_S)

/* Fault injection for the watchdog test. 0 = normal, 1 = the fan-off callback
 * blocks forever, before it switches the fan off. Never 1 in a release. */
#define FAN_FAULT_BLOCK         (0)

static const char *TAG = "fan";

/* File-wide handle of the LED driver [barr-c-2018, 7.1.j, p.61]. */
static led_strip_handle_t g_fan_led;
static esp_timer_handle_t g_period_timer;
static esp_timer_handle_t g_off_timer;
static esp_timer_handle_t g_heartbeat_timer;
static esp_task_wdt_user_handle_t g_wdt_user;
static esp_timer_handle_t g_fault_show_timer;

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

/* Show one colour. Sends one data frame on GPIO48 and returns when it is out
 * (about 28 us, measured in T02; the driver waits for the RMT to finish). */
static void
led_show (uint32_t red, uint32_t green, uint32_t blue)
{
    ESP_ERROR_CHECK(led_strip_set_pixel(g_fan_led, FAN_LED_INDEX, red, green, blue));
    ESP_ERROR_CHECK(led_strip_refresh(g_fan_led));
}

/* Switch the simulated fan. b_is_on: true = running colour, false = waiting
 * colour [barr-c-2018, 7.1.m, p.61]. Called from the timer callbacks: the
 * frame is short, so the other callbacks are delayed by tens of us only. */
static void
fan_set (bool b_is_on)
{
    if (b_is_on)
    {
        led_show(FAN_ON_RED, FAN_ON_GREEN, FAN_ON_BLUE);
    }
    else
    {
        led_show(WAIT_RED, WAIT_GREEN, WAIT_BLUE);
    }
}

/* Time since boot in ms, for the log [esp-idf-headers, esp_timer.h, line 332]. */
static int64_t
uptime_ms (void)
{
    return esp_timer_get_time() / US_PER_MS;
}

/* One-shot callback: end of the run time. Runs in the esp_timer task. */
static void
fan_off_cb (void *p_arg)
{
    (void)p_arg;
#if FAN_FAULT_BLOCK
    ESP_LOGE(TAG, "FAULT: fan-off callback blocks now, t=%lld ms", uptime_ms());
    for (;;)
    {
        /* Busy wait on purpose: the esp_timer task never returns from here. */
    }
#endif
    fan_set(false);
    ESP_LOGI(TAG, "FAN OFF  t=%lld ms", uptime_ms());
}

/* Start of a cycle: fan on, then arm the one-shot for the run time.
 * Called by the periodic timer, and once directly from app_main() at boot. */
static void
fan_cycle_start (void *p_arg)
{
    (void)p_arg;
    fan_set(true);
    ESP_LOGI(TAG, "FAN ON   t=%lld ms", uptime_ms());

    /* A start on a running timer is refused with ESP_ERR_INVALID_STATE
     * [esp-idf-headers, esp_timer.h, lines 159-165]: this is the protection
     * against a second start during a run. */
    esp_err_t err = esp_timer_start_once(g_off_timer, FAN_ON_TIME_US);

    if (ESP_OK != err)
    {
        ESP_LOGW(TAG, "off timer not started: %s", esp_err_to_name(err));
    }
}

/* Heartbeat callback: proves that the esp_timer task still runs callbacks.
 * esp_task_wdt_reset_user() [esp-idf-headers, esp_task_wdt.h, line 138]. */
static void
heartbeat_cb (void *p_arg)
{
    (void)p_arg;
    (void)esp_task_wdt_reset_user(g_wdt_user);
}

/* Start the fan schedule: first run at once, then every FAN_PERIOD_S. */
static void
fan_schedule_start (void)
{
    ESP_ERROR_CHECK(esp_timer_start_periodic(g_period_timer, FAN_PERIOD_US));
    fan_cycle_start(NULL);
}

/* One-shot callback: the fault colour was shown long enough. */
static void
fault_show_done_cb (void *p_arg)
{
    (void)p_arg;
    ESP_LOGI(TAG, "fault colour off, schedule starts");
    fan_schedule_start();
}

static void
fan_timers_init (void)
{
    const esp_timer_create_args_t period_args = {
        .callback        = fan_cycle_start,
        .arg             = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name            = "fan_period",
    };
    const esp_timer_create_args_t off_args = {
        .callback        = fan_off_cb,
        .arg             = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name            = "fan_off",
    };

    ESP_ERROR_CHECK(esp_timer_create(&period_args, &g_period_timer));
    ESP_ERROR_CHECK(esp_timer_create(&off_args, &g_off_timer));

    const esp_timer_create_args_t heartbeat_args = {
        .callback        = heartbeat_cb,
        .arg             = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name            = "heartbeat",
    };

    ESP_ERROR_CHECK(esp_timer_create(&heartbeat_args, &g_heartbeat_timer));

    const esp_timer_create_args_t fault_args = {
        .callback        = fault_show_done_cb,
        .arg             = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name            = "fault_show",
    };

    ESP_ERROR_CHECK(esp_timer_create(&fault_args, &g_fault_show_timer));

    /* The TWDT is started at boot (CONFIG_ESP_TASK_WDT_INIT=y, sdkconfig:2031);
     * a user can be added only to a running TWDT
     * [esp-idf-headers, esp_task_wdt.h, line 112]. */
    ESP_ERROR_CHECK(esp_task_wdt_add_user("fan_timers", &g_wdt_user));
}

void
app_main (void)
{
    fan_led_init();
    fan_timers_init();
    ESP_LOGI(TAG, "boot: fan LED on GPIO%d, period %u s, on time %u s, fault block %d",
             FAN_LED_GPIO, FAN_PERIOD_S, FAN_ON_TIME_S, FAN_FAULT_BLOCK);

    ESP_ERROR_CHECK(esp_timer_start_periodic(g_heartbeat_timer, HEARTBEAT_PERIOD_US));

    /* Why was the chip reset? [esp-idf-headers, esp_system.h, lines 38, 92].
     * A TWDT panic leaves the hint ESP_RST_TASK_WDT: esp-idf v6.1.1,
     * components/esp_system/panic.c:474-476 and port/soc/esp32s3/reset_reason.c. */
    esp_reset_reason_t reason = esp_reset_reason();

    ESP_LOGI(TAG, "reset reason %d%s", (int)reason,
             (ESP_RST_TASK_WDT == reason) ? " (task watchdog)" : "");

    if (ESP_RST_TASK_WDT == reason)
    {
        led_show(FAULT_RED, FAULT_GREEN, FAULT_BLUE);
        ESP_LOGW(TAG, "last reset by the task watchdog: fault colour for %llu ms",
                 FAULT_SHOW_US / 1000ULL);
        ESP_ERROR_CHECK(esp_timer_start_once(g_fault_show_timer, FAULT_SHOW_US));
    }
    else
    {
        fan_schedule_start();   /* first run at once; the periodic timer gives the next ones */
    }

    ESP_LOGI(TAG, "app_main returns");
}
