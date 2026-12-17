# Homework 2.5: Timers — exhaust fan on an ESP32-S3

An exhaust fan turns on every hour for 15 minutes and then turns off by itself.
Built with **ESP-IDF v6.1.1** on a **YD-ESP32-S3** board (module ESP32-S3-N16R8).

| Requirement | How it is met |
|---|---|
| Fan = motor or relay | The fan is simulated by the onboard RGB LED (WS2812-type on GPIO48): blue = fan running. |
| Timers independent of the main code | Two `esp_timer` timers; their callbacks run in the ESP-IDF `esp_timer` task. |
| No `delay()` | No wait anywhere in the firmware (`grep` for `vTaskDelay`, `usleep`, `while` finds nothing). |
| The cycle repeats without `loop()` or a task | `app_main()` starts the timers and **returns**; the cycle keeps running (see the log below). |
| Run time and period set by macros | `FAN_PERIOD_S` and `FAN_ON_TIME_S` in `firmware/main/main.c`. |
| Optional: state logging | `FAN ON` / `FAN OFF` with a timestamp, reset reason at boot. |
| Optional: LED mirrors the state | dim green = waiting, blue = running, red = last reset came from the watchdog. |
| Optional: watchdog | Task watchdog user fed by a 1 s heartbeat timer; tested with a fault switch. |
| Optional: protection against repeated starts | `esp_timer_start_once()` refuses a timer that is already running (`ESP_ERR_INVALID_STATE`), and the code logs it; `_Static_assert` stops the build if the run time does not fit into the period. |

## Settings

```c
#define FAN_DEBUG_TIMING  (1)     // 1 = debug timing, 0 = release timing

#if FAN_DEBUG_TIMING
#define FAN_PERIOD_S      (8U)            // debug: same 1:4 ratio as 60 min : 15 min
#define FAN_ON_TIME_S     (2U)
#else
#define FAN_PERIOD_S      (60U * 60U)     // release: 1 hour
#define FAN_ON_TIME_S     (15U * 60U)     // release: 15 minutes
#endif

#define FAN_FAULT_BLOCK   (0)     // 1 = watchdog test: the fan-off callback blocks forever
```

All results below were taken with the debug timing (8 s / 2 s).

## How it works

```text
              esp_timer task (one high-priority task runs all callbacks)
              ───────────────────────────────────────────────────────────
 periodic "fan_period", every FAN_PERIOD_S ──► fan_cycle_start():  LED blue  (FAN ON)
                                                                   start one-shot "fan_off"
 one-shot "fan_off", FAN_ON_TIME_S later ────► fan_off_cb():       LED green (FAN OFF)
 periodic "heartbeat", every 1 s ────────────► heartbeat_cb():     reset watchdog user "fan_timers"
 one-shot "fault_show", 3 s (only after a watchdog reset) ──► start the schedule

 app_main(): LED driver, timers, watchdog user, reset reason -> start -> return
```

```text
LED   ┌─blue─┐                    ┌─blue─┐                    ┌─blue─┐
      │      │      green         │      │      green         │      │
  ────┘      └────────────────────┘      └────────────────────┘      └───
      0 s    2 s                  8 s    10 s                 16 s   18 s
```

- **Why two timers:** the periodic timer gives the start of every cycle; the one-shot timer measures the run time from that start.
- **Why the first run is called directly:** a periodic timer first fires one period after it is started, so `app_main()` calls `fan_cycle_start()` once at boot.
- **Why the watchdog watches a heartbeat:** all callbacks share the `esp_timer` task. If one callback never returns, the heartbeat stops too and the task watchdog reports it after its timeout (5 s in `sdkconfig`).

## Results

### 1. The cycle runs after `app_main()` returns (log, 45 s)

```text
I (263) fan: FAN ON   t=52 ms
I (263) fan: app_main returns
I (2263) fan: FAN OFF  t=2053 ms
I (8263) fan: FAN ON   t=8052 ms
I (10263) fan: FAN OFF  t=10053 ms
...
I (40263) fan: FAN ON   t=40052 ms
I (42263) fan: FAN OFF  t=42053 ms
```

Full log: [results/logs/t02-fan-cycle.log](results/logs/t02-fan-cycle.log).

### 2. Timing on the logic analyzer

The LED data line (header pin "48") was recorded with a USB logic analyzer at 4 MHz (0.25 µs per sample), see the hookup picture [results/board-analyzer-hookup.jpg](results/board-analyzer-hookup.jpg).
Every LED update is one 24-bit WS2812 frame; [tools/ws2812_frames.py](tools/ws2812_frames.py) finds the frames, decodes the colour and times them.

| Quantity | Expected | Measured (n) | Result |
|---|---|---|---|
| Period, start of "on" frame to the next | 8.000 s ±5 ms | 8.002756 s (5), spread 3 µs | PASS |
| Run time, "on" frame to "off" frame | 2.000 s ±5 ms | 2.001160 s (6) | PASS |
| Length of one LED frame | — | 27.75 to 28.25 µs | matches the driver's bit timing (28.2 µs) |

- The period error is constant (+2.76 ms = 344 ppm): the ESP32 counts exactly 8000 ms in its own log, so the board clock and the analyzer clock differ by 344 ppm. The 3 µs spread shows that the periodic `esp_timer` does not drift.
- The run time is 0.47 ms longer than the clock difference explains: the one-shot timer is started after the LED frame is sent and the log line is written.

Capture and analysis: [results/captures/t02-fan-cycle.sr](results/captures/t02-fan-cycle.sr) (opens in PulseView), [results/captures/t02-fan-cycle.frames.txt](results/captures/t02-fan-cycle.frames.txt).

### 3. Watchdog test

`FAN_FAULT_BLOCK = 1` makes the fan-off callback spin forever before it switches the fan off.

**Watchdog in "warning" mode** (`CONFIG_ESP_TASK_WDT_PANIC` off, timeout 5 s):

```text
E (2263) fan: FAULT: fan-off callback blocks now, t=2052 ms
E (7263) task_wdt: Task watchdog got triggered. The following tasks/users did not reset the watchdog in time:
E (7263) task_wdt:  - fan_timers (CPU 0/1)
E (7263) task_wdt: Tasks currently running:
E (7263) task_wdt: CPU 0: esp_timer
E (7263) task_wdt: CPU 1: IDLE1
```

- The report comes 5.000 s after the block and repeats every 5 s; the board does not reset.
- The analyzer shows **the fan is left ON** and no other timer runs any more (no frame after the block): [results/captures/t03-fault1-boot.frames.txt](results/captures/t03-fault1-boot.frames.txt).
- With the switch at 0 there is no watchdog message: [results/logs/t03-watchdog-switch0.log](results/logs/t03-watchdog-switch0.log).

**Watchdog in "panic" mode** (`CONFIG_ESP_TASK_WDT_PANIC=y`, for this test only):

```text
E (7264) task_wdt: Aborting.
Rebooting...
rst:0xc (RTC_SW_CPU_RST),boot:0x8 (SPI_FAST_FLASH_BOOT)
I (269) fan: reset reason 6 (task watchdog)
W (269) fan: last reset by the task watchdog: fault colour for 3000 ms
I (3279) fan: fault colour off, schedule starts
```

On the analyzer the LED shows red (G,R,B = 0,32,0) after each reset, then blue 3.0 s later; the loop repeats every 10.38 s (3 s red + 2 s run + 5 s watchdog + 0.38 s reboot):
[results/captures/t04-fault-panic.frames.txt](results/captures/t04-fault-panic.frames.txt), [results/logs/t04-watchdog-panic-reset.log](results/logs/t04-watchdog-panic-reset.log).

The firmware in this repository has `FAN_FAULT_BLOCK = 0` and panic off.

### 4. State colours (normal run)

| State | Colour | Frame on the wire (G,R,B) |
|---|---|---|
| waiting (fan off) | dim green | 4,0,0 |
| fan running | blue | 0,0,32 |
| last reset by the watchdog (3 s) | red | 0,32,0 |

[results/captures/t04-normal.frames.txt](results/captures/t04-normal.frames.txt), [results/logs/t04-normal.log](results/logs/t04-normal.log).

## Build and flash

ESP-IDF v6.1.1 with the ESP-IDF environment active:

```sh
cd firmware
idf.py set-target esp32s3      # once
idf.py build
idf.py -p <PORT> flash monitor
```

The LED driver `espressif/led_strip` (3.1.1) is downloaded from the ESP-IDF component registry at the first build (`firmware/main/idf_component.yml`).

To analyse a capture (Python 3, standard library only): `python tools/ws2812_frames.py results/captures/t04-normal.sr --off-grb 4,0,0`.

## Files

| Path | Content |
|---|---|
| `firmware/main/main.c` | the whole application |
| `firmware/main/idf_component.yml` | LED driver dependency |
| `firmware/sdkconfig` | configuration (task watchdog timeout 5 s, panic off) |
| `tools/ws2812_frames.py` | finds and times WS2812 frames in a logic-analyzer capture |
| `results/` | logs, captures, frame tables, hookup picture |
