# Safety review: heater control and blocking paths

Firmware 1.0.0 (web UI rework). This review covers every place where the main loop can be held up long
enough to delay sampling, the PID or the safety checks, and how the heater fails off.

**Status:** I built the firmware and the filesystem image, and tested the web pages in a browser against a
mock of the device. None of this has been run on a board yet. The durations below are worst-case estimates
from the code and the library timeouts, not measurements. Check them on hardware: the serial log prints
SD write times, and stalled-loop heater cuts show up as events on the page.

## How the protection is layered

| Layer | What it does | Runs when |
|---|---|---|
| R3 (10k gate pull-down) | Holds the MOSFET off while GPIO16 is not driven (power-up, reset, flashing) | Always (hardware) |
| `initializeHeaterPWM()` | First thing in `setup()` after `Serial.begin()`: GPIO16 output, duty 0 | Every boot / reset |
| `checkHeaterSafety()` | Over-temperature (sheet > 130 °C), sheet sensor open/short while heating, 6 h continuous-heating limit → emergency shutdown | Main loop, and now `serviceControl()` inside long operations |
| PID sensor checks | Controlling on Sample: a fault on either sensor stops the PID and turns the heater off | Each PID update (500 ms) |
| Safety Ticker (500 ms) | 6 h limit; **new:** stalled-loop cut (heater on, no sample for 2 s → output off until sampling resumes) | Whenever the code yields (Ticker = `os_timer`, not an interrupt) |
| Software watchdog Ticker (8 s) | Loop has not called `feedWatchdog()` for 8–16 s → emergency shutdown | Whenever the code yields |
| ESP8266 soft / hardware watchdog | Code that does not yield for ~3 s (soft) / ~8 s (hardware) → chip reset → boot path → heater off | Always |
| Emergency shutdown | PWM 0, PID and logging off, latched until `/system/reset` (refused while the sheet is ≥ 120 °C or its sensor is faulty) | Main loop |

Note: the Ticker callbacks are not independent of the main loop. They run only when the running code
yields (`delay()`, `yield()`, network waits). They catch a loop that is busy but still yielding. A loop that
never yields is caught only by the ESP8266 watchdog reset.

## Fail-off check

| Event | Heater | How |
|---|---|---|
| Power-up | Off | R3 holds the gate low until `initializeHeaterPWM()` drives GPIO16 low (a few ms after reset) |
| Reset (button, `ESP.restart()`, brown-out) | Off | Same path as power-up |
| ESP8266 soft/hardware watchdog | Off | Chip reset → power-up path |
| Exception / crash | Off | The core prints the stack dump and restarts → power-up path |
| Software watchdog (loop not feeding for 8–16 s) | Off, latched | `watchdogCheck` Ticker: PWM 0, emergency shutdown |
| Sheet sensor open/short while heating | Off, latched | `checkHeaterSafety()`: emergency shutdown "temperature sensor fault" |
| Sample sensor fault while controlling on Sample | Off | PID stops itself ("PID stopped" on the page); not a latched shutdown |
| Over-temperature (sheet > 130 °C) | Off, latched | `checkHeaterSafety()` |
| 6 h continuous heating | Off, latched | `checkHeaterSafety()` and the safety Ticker |
| Emergency stop button | Off, latched | `/emergency` (new) |
| Wi-Fi / browser gone | **Keeps running** | By design: the PID and every limit above keep working on the board |
| ESP8266 unpowered while 12 V is present | Off | R3 |

**Fixed in this change:** `heaterStartTime` (the start of continuous heating, used by the 6 h limit) was
only set inside `#if DEBUG_HEATER` in `setHeaterPower()`. With that debug flag set to 0, the timer would
never have started. The 6 h limit would then have measured from boot, or from whenever the value was last
set. It is now set unconditionally.

**Changed:** `/pid/disable` (the old "Manual Mode" button) used to stop the PID and leave the heater at
the PID's last output with nothing controlling it. It now also turns the heater off.

## Blocking paths

"Unsupervised" means: no sampling, no PID update and no `checkHeaterSafety()`, with the heater held at its
last duty.

| # | Path | Before (worst case, unsupervised) | After |
|---|---|---|---|
| 1 | **Log download** `/data.csv` (up to 50 MB) | `server.streamFile()` sends the whole file in one call: about 2–3 min at typical Wi-Fi speed, and longer for a slow client. The loop does not feed the software watchdog, so the 8 s watchdog Ticker trips an emergency shutdown 8–16 s into any large download. The heater is unsupervised until then | Sent 1 KB at a time with `serviceControl()` between blocks. Each `client.write()` waits at most 100 ms. A client that takes nothing for 5 s is dropped. Unsupervised: ≤ ~100 ms plus one 1 KB SD read. While the **current** log file is being downloaded, rows are sampled but not logged; the gap is reported as an event. Other files: logging continues |
| 2 | **Main page** `/` | Templated page, 56 KB: ~30 `String.replace()` calls per line plus `delay(1)` per line, ~1–2 s. Each `sendContent()` can wait up to 5 s (`HTTP_MAX_SEND_WAIT`) for a slow client | Static, pre-gzipped page (12.7 KB) sent the same way as #1. Unsupervised ≤ ~100 ms |
| 3 | `/tune`, `/program` pages | `streamFile()` of 25 KB / 21 KB: up to 5 s per stalled send | Pre-gzipped (11 KB / 10 KB), sent as #1 |
| 4 | **WebSocket broadcast** | Each write to a stalled client waits up to 5 s (`WEBSOCKETS_TCP_TIMEOUT`), 2 broadcasts/s (only while logging) | Waits at most 1 s per stalled client (build flag `-DWEBSOCKETS_TCP_TIMEOUT=1000`). The heartbeat (15 s ping, 2 missed pongs) drops a client that went to sleep within ~21 s. Broadcasts now run whether or not logging is on |
| 5 | **SD buffer write** (`writeBufferToFile`, 50 rows) | Bounded only by `MAX_WRITE_TIME` 5 s, checked between rows. The existence check, open, size check and close were not bounded. Unsupervised for the whole write: typically 20–100 ms, seconds on a slow or worn card | `serviceControl()` after the open, every 10 rows, and after the close. Unsupervised: one SD operation. Rows sampled during a write are not logged (the loop could not sample during a write before either) |
| 6 | **Delete all logs** (`/clear`) | Deleted entries while iterating the directory (this can skip files), with no watchdog feed. N × (free the cluster chain of a file of up to 50 MB): can run past the 8 s software watchdog, which then shuts down | Names collected first, `serviceControl()` between entries and between deletes. Unsupervised: one `SD.remove()`. Needs `confirm=DELETE`, and never deletes the file being written |
| 7 | **Log list** `/logs` | Directory scan with no feed | `serviceControl()` per entry |
| 8 | **Serial debug** | `printDebugStats()` every 1 s: ~1.8 KB. `Serial.print()` blocks once the 128-byte FIFO is full, so ~150 ms blocked per second, plus an SD open for the file size. `DEBUG_PID 1` in `heater_controller.cpp` added ~25 ms/s while the PID ran | Debug summary every 10 s (~15 ms/s on average). `DEBUG_PID 0` |
| 9 | **Emergency state** | Sampling stopped. The page and the reset check saw the reading from before the shutdown | Sampling continues (logging is off). The page shows the sheet cooling and the banner shows the current temperature |
| 10 | `/status` | 48 ADC conversions (~3 ms) | Unchanged. The pages use `/state`, which only reads values the firmware already has |
| 11 | Small HTTP replies (`server.send`) | Can wait up to 5 s for a stalled client | Unchanged (replies are ≤ ~1.5 KB and normally fit the TCP send buffer). The stalled-loop cut covers it if it ever waits > 2 s |
| 12 | `SD.begin()` before every SD request | Returns at once when the card is already mounted. Not a real cost | Unchanged; the "SD card initialized" line is printed once instead of on every request |

### New: `serviceControl()` (`src/control_service.h`)

Long operations call it between blocks. It feeds the watchdog and takes a sample if one is due. The sample
updates the live values, the PID average and the page readout, but writes no log row. It then runs
`checkHeaterSafety()`, the supply check and the PID, and restores the output after a stalled-loop cut.

It does not touch the SD card, serve requests, or run the tuning test or the setpoint program. Tuning and
the program pause during a long operation; the PID and the hard limits keep running. A re-entrancy guard
makes nested calls do nothing.

Feeding the watchdog from inside these operations is only acceptable because each caller bounds its own
time: write timeouts, the 5 s download stall limit, and a fixed number of rows or files.

### New: stalled-loop heater cut

In the safety Ticker: if the heater duty is > 0 and the last sensor sample is older than 2 s, GPIO16 is
driven to 0 and `stallCut` is set. The duty setting and `heaterStartTime` are kept. Once sampling resumes,
the loop restores the output and logs "Heater paused N ms: control loop stalled". The count is shown under
Diagnostics.

This turns any stall between 2 s and the 8 s software watchdog from "heater at its last power" into "heater
off". It only works if the stalled code yields, because it runs in a Ticker.

### Live plot stream (every row to the page)

The page's plot now gets every row the board reads, at the log's rate: with averaging off one row per 6 ms
sample cycle (~167/s), with averaging N one row per N cycles. `src/plot_stream.cpp` keeps the rows in a
192-row RAM ring (1.5 KB, ~1.1 s of raw cycles) and the 0.5 s WebSocket update sends them as one batch:
`[ms since previous row, sheet, sample]` per row in 0.01 °C, plus the count, mean, standard deviation, min and
max of every row in the batch (worked out on the board, so the page's noise figures stay exact even if the
batch is thinned). Rows are only collected while a page is connected.

Cost, estimated (I could not measure on hardware; the board now measures it, see below):

| Item | Raw rate (worst case) | Estimate |
|---|---|---|
| Per sample cycle | `addPlotCycle()`: one ring write; with averaging, two sums (one conversion pair per row) | a few µs every 6 ms |
| Message size | ~250–400 B status text, then the rows as a binary frame: 4 B + 6 B a row | raw rate: ~0.9 KB per update, 2 per second |
| Building it | ≤ 100 rows copied as binary, 10 float formats for the statistics | well under 1 ms |
| Broadcast, healthy client | one copy into the TCP send buffer, no wait **if it fits** | ~0.5 ms per client |
| 3 healthy clients | | ~2–3 ms per update; ~6 KB/s on the access point |

**Correction (2026-12-16):** the first version sent the rows as text (≤ ~1.8 KB per update) and assumed a
2 × 1460 B TCP send buffer. The build uses lwIP "low memory" (`PIO_FRAMEWORK_ARDUINO_LWIP2_LOW_MEMORY`):
TCP_MSS 536, so the send buffer is **2 × 536 = 1072 B per client**. A write bigger than the free buffer waits
until the phone acknowledges earlier data: one Wi-Fi round trip, tens of ms, more with phone power saving. That
broke the 20 ms budget, the row cap halved to 25 and the page showed "Thinned" (seen on the board as about
49 of 164 rows/s). The rows now go as a binary frame after the status text, so a full raw-rate update is about
0.75–0.9 KB and fits the buffer once the previous update (0.5 s earlier) has been acknowledged. The cap also grows
back from any update under 10 ms (was 5 ms). Not yet measured on the board: see the Diagnostics line below.
| A stalled client | each write waits up to 1 s (`WEBSOCKETS_TCP_TIMEOUT`) | unchanged from before (item 6 below) |

Budget: a batch carries at most `PLOT_MAX_ROWS` = 100 rows (a 0.5 s batch of raw cycles is ~83, so nothing is
dropped normally). If an update takes longer than `PLOT_SEND_BUDGET_US` = 20 ms (build + broadcast), the row cap
halves (down to 20 rows, ~0.1 KB of rows) and then grows back by 5 rows per update that took under 10 ms. Rows above the
cap are thinned evenly and the page says so; the statistics still cover all of them. If the loop stalls for
more than ~1.1 s the ring drops its oldest rows (counted). The PID, the safety checks and the 2 s stalled-loop
cut are unchanged: a send never runs inside `serviceControl()`, and anything slower than 2 s is covered by the
cut as before. Diagnostics on the dashboard (and `plot` in `/state`) show the row cap, the last and highest
update time, and rows lost. **Check those on the hardware with 2–3 phones open at raw rate**; if the highest
time is near 20 ms with healthy clients, lower `PLOT_MAX_ROWS`.

RAM: +1.8 KB static (66.0 % used).

## Residual risks

1. **A shorted MOSFET or a stuck-on output.** No firmware check can turn off a heater whose switch has failed
   short. The PCB has only the 1.5 A PTC (F1), which limits current but not temperature. **Recommendation:**
   put a thermal cut-off in series with the heater on or next to the sheet. `PCB_REVISIONS.md` already
   proposes a KSD9700 normally-closed bimetal thermostat (self-resetting, choose ~140–150 °C) or a one-shot
   thermal fuse. This is the most important remaining item before boards go to other people.
2. **Sheet sensor detached from the sheet** (or a shifted calibration). The fault check only catches an
   open or shorted NTC. A sensor reading room temperature while the heater runs flat out is not detected, and
   the 130 °C limit never trips. **Suggestion:** a plausibility check, e.g. duty > 50 % for 5 min with less
   than 2 °C rise → shutdown. Not implemented.
3. **Only the sheet sensor is checked for over-temperature.** Controlling on Sample, the sheet is capped by
   the sheet limit (≤ 125 °C) through the PID, and by the 130 °C shutdown.
4. **Manual 100 % mode** runs until 130 °C or 6 h, with nobody watching if the browser is closed. Consider a
   lower manual time limit (e.g. 10 min) if manual mode is only needed for quick tests.
5. **SD card operations that block without yielding** (a card stuck busy inside SdFat) are not covered by
   the 2 s cut, which is a Ticker. Between 2 and ~3 s the heater stays at its last duty. After ~3 s the soft
   watchdog resets the chip and the heater goes off. A bad card can therefore cause resets.
6. **Several stalled WebSocket clients** can each hold a broadcast for up to 1 s until the heartbeat drops
   them (~21 s). Past 2 s, the stalled-loop cut applies. The plot stream makes the messages larger (≤ ~1.8 KB) but does not
   add waits: the row cap limits size, not a stalled client's timeout.
7. **Access control.** Anyone who joins the access point can start the heater, change setpoints, clear an
   emergency or delete logs. Change `AP_PASSWORD` in `src/device_config.h` before giving boards out. All
   boards built from the same file share the password.
8. **Updating the web pages** (`uploadfs`) erases the saved PID gains (`/pid.json`) and the last program.
   After an update the board boots with the compiled-in default gains.
9. **The Tickers are not hardware timers** (see above). The independent last resort is the ESP8266 watchdog
   reset together with R3.
