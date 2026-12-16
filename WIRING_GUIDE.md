# Wiring Guide: PCB (`pcb_voltage_logging`)

This branch runs on the `pcb_voltage_logging` board. The ADC, SD socket, status LED, heater switch, 5 V regulator and 12 V protection are all on the PCB, so wiring comes down to the connectors below. The breadboard build (CD74HC4067 mux into A0) is documented on the `main` branch. Fabrication and hand-assembly notes are in [PCB_IMPLEMENTATION.md](PCB_IMPLEMENTATION.md). What changed between board revisions, and what is still open, is in [PCB_REVISIONS.md](PCB_REVISIONS.md).

## Connectors

| Ref | Type | Connect | Notes |
|---|---|---|---|
| J1 | 2-pin screw terminal | 12 V supply (+ / GND) | **Powers everything**: heater and logic. Reverse-polarity protected (Q2), fused (F1, 1.5 A hold PTC) |
| J2 | 2-pin screw terminal | Heater element | Pin 1 = +12 V (after F1), pin 2 = MOSFET drain (switched low side) |
| J4 | 2-pin JST PH | PID Temp Sensor, 100k NTC | Pin 1 = MCP3208 CH1 node, pin 2 = GND |
| J5 | 2-pin JST PH | AUX Temp Sensor, MF55 10k NTC | Pin 1 = MCP3208 CH2 node, pin 2 = GND |
| J6 | microSD (bottom side) | FAT32 card | Push-push socket, no card-detect wired |
| J7 | 1 × 7 pin header | Spare ADC inputs | Pins 1–5 = CH7…CH3 (reversed; nets ADC_CH7…ADC_CH3), pin 6 = +3V3A, pin 7 = GND. No series protection. Not used by the firmware yet |
| U1 | 2 × 15 female header rows (0.9″ apart) | NodeMCU v2 | Check the orientation against the silkscreen before powering |
| USB on U1 | micro-USB | PC | Optional: flashing and the serial monitor. Also runs the logic without 12 V (but not the heater) |

Thermistors are polarity-free; either way round in J4/J5 is fine.

## Power

```
J1 + (+12V_RAW) ── Q2 AO3407A ── +12V_IN ── F1 1.5 A PTC ── +12V ──┬── J2 pin 1 (heater +), D1 cathode, C4 100 µF
                   (P-FET, reverse                                  ├── U4 AP63205 (VIN/EN), C11 10 µF ── L1 4.7 µH ── +5V_BUCK (C12, C13 22 µF)
                    polarity)                                       │                                                   │
                   gate: R13 10k to GND,                            │                                              D4 B5819W
                   D3 15 V Zener gate-source                        │                                                   │
                                                                    │                                    +5V_VIN ── NodeMCU VIN, WS2812B (D2), U3
                                                                    │                                         (USB 5 V also reaches VIN inside the NodeMCU)
                                                                    └── R14 100k ── V12_SENSE (CH0) ── R15 22k ── GND, C14 100 nF

NodeMCU 3V3 regulator ── +3V3 ── MCP3208 VDD, SD card, pull-ups (C1, C2, C3 22 µF)
                           └── R16 47 Ω ── +3V3A ── MCP3208 VREF, R1, R2, J7 pin 6 (C15 22 µF, C7 1 µF)
```

- **Reverse polarity:** with J1 the right way round, Q2's body diode conducts first, then the gate (pulled to GND by R13) turns the FET fully on. With J1 reversed, Q2 stays off and nothing on the board sees the reversed voltage. D3 keeps the gate within 15 V of the source.
- **5 V:** the AP63205 makes 5.0 V from +12 V (input 3.8–32 V). D4 drops ~0.3 V, so VIN is ~4.7 V. With USB also plugged in, whichever is higher powers VIN, and D4 stops the regulator pushing current into the PC's USB port.
- **+3V3A** is the ADC's quiet supply: the NodeMCU's 3.3 V filtered by R16 and C15, so WiFi and SD-card current spikes don't reach the ADC reference or the thermistor dividers.
- **Current:** about 35–45 mA from 12 V with WiFi up and the heater off. The heater current adds on top (12 V ÷ heater resistance × duty).

## NodeMCU pin map

```
Label | GPIO   | PCB net      | Connected to                              | Function
------|--------|--------------|-------------------------------------------|---------------------------
D0    | GPIO16 | HEATER_PWM   | R4 100 Ω -> Q1 gate (R3 10k to GND)       | Heater PWM, 32 Hz
D1    | GPIO5  | ADC_CS       | MCP3208 /CS (pin 10), R12 10k pull-up     | ADC chip select
D2    | GPIO4  | -            | not connected                             | free
D3    | GPIO0  | -            | not connected (boot pin)                  | free, leave floating
D4    | GPIO2  | -            | not connected (boot pin, blue LED)        | free, leave floating
D5    | GPIO14 | SPI_SCK      | R9 33 Ω -> MCP3208 CLK + SD CLK           | SPI clock
D6    | GPIO12 | SD_MISO      | MCP3208 DOUT + SD DO, R5 10k pull-up      | SPI data in
D7    | GPIO13 | SPI_MOSI     | R10 33 Ω -> MCP3208 DIN + SD CMD          | SPI data out
D8    | GPIO15 | SD_CS_IO15   | R11 47 Ω -> SD DAT3/CS, R17 2.2k to GND   | SD chip select (boot pin, held LOW at reset by R17)
RX    | GPIO3  | LED_DATA     | U3 74AHCT1G125 -> R8 330 Ω -> D2 DIN      | Status LED data
TX    | GPIO1  | -            | not connected on the PCB                  | USB serial output
A0    | ADC    | -            | not connected                             | not used
3V3   | -      | +3V3         | MCP3208 VDD, SD; R16 -> +3V3A             |
VIN   | -      | +5V_VIN      | D4 from the AP63205, WS2812B, U3          | ~4.7 V from the regulator (or USB 5 V)
GND   | -      | GND          | everything, incl. 12 V return             |
```

## Circuits

```
   PID Temp Sensor (CH1)     AUX Temp Sensor (CH2)     12 V supply (CH0)        MCP3208 (U2)
   +3V3A                     +3V3A                     +12V (after F1)          VDD (16) = +3V3
     │                         │                         │                      VREF (15) = +3V3A, C7 1 µF
   [R1 100k]                 [R2 2k]                   [R14 100k 1%]            AGND (14), DGND (9) = GND
     │                         │                         │                      CLK (13) <- SCK, DOUT (12) -> MISO
     ├── CH1 (pin 2)           ├── CH2 (pin 3)           ├── CH0 (pin 1)        DIN (11) <- MOSI, /CS (10) <- D1
     │    └─[C8 100n]─ GND     │    └─[C9 100n]─ GND     │    └─[C14 100n]─ GND
   [NTC 100k, J4]            [NTC 10k, J5]             [R15 22k 1%]
     │                         │                         │
    GND                       GND                       GND

   Heater (low-side switch)                         Status LED
   +12V ──┬── J2 pin 1 (+)                          RX/GPIO3 ─ U3 (74AHCT1G125, +5V_VIN, OE tied low)
          │   [Heater]                                       ─ R8 330 Ω ─ WS2812B DIN (D2, +5V_VIN)
      D1 SS34 (flyback, cathode to +12V)
          │
          └── J2 pin 2 ── Q1 drain (IPD031N03L)
   D0 ─[R4 100 Ω]─┬─ Q1 gate                 Q1 source ── GND
                  └─[R3 10k]─ GND
```

## Component notes

### MCP3208 (U2)
- 12-bit, 8 channels, SPI. The firmware runs it at 1 MHz (its limit at 2.7–3.3 V) and gives it its own SPI transaction, so it shares the bus with the SD card safely
- Reference = +3V3A, the same node as the tops of the NTC dividers, so the thermistor readings are ratiometric and the rail voltage cancels out
- Input leakage is ~nA: no loading correction is needed (the old A0 input loaded the PID divider with 320 kΩ)
- C8/C9/C14 hold the nodes steady during the sample, so no settling delay is needed between channels

### 12 V supply sense (CH0)
- R14 100k / R15 22k (1 %) from +12V after the fuse: 12 V → 2.16 V (code ~2686), full scale ~18.3 V
- Not ratiometric: depends on +3V3A (~3.30 V) and the resistors, about ±3 %. `SUPPLY_CALIBRATION_GAIN` in `src/sensor_manager.cpp` corrects it against a multimeter
- Logged in the `voltage` column, shown on the page, and used for the low-supply warning while heating (README.md, "12 V supply monitor")

### PID Temp Sensor: 100k NTC (J4, CH1)
- 100 kΩ at 25 °C, β = 3950 K (Ender 3 type), with R1 = 100 kΩ to +3V3A
- ~20 codes per °C at 65 °C
- Used by the PID (by default) and by the over-temperature / sensor-fault safety checks
- Firmware constants (`src/sensor_manager.cpp`): `THERMISTOR_NOMINAL`, `B_COEFFICIENT`, `SERIES_RESISTOR`. Set `SERIES_RESISTOR` to R1's measured value and recalibrate (README.md, "Calibration")

### AUX Temp Sensor: MF55 ultra-thin 10k NTC (J5, CH2)
- 10 kΩ at 25 °C, β = 3950 K (B25/50), ±1 %; rated -30 to +125 °C; dissipation constant 0.7 mW/°C
- R2 = 2 kΩ to +3V3A, chosen for resolution around 60–70 °C: ~37 codes per °C at 65 °C
- Self-heating: ~1.4 mW at 65 °C, up to ~1.9 °C high in still air, less when pressed against a surface
- Logged and displayed; selectable as the PID's control sensor. It does not trigger the safety shutdown, but a fault on it stops the PID while it is the control sensor

### microSD (J6)
- `SD.begin(SS)`, CS on D8 through R11. FAT32 (or FAT16 for ≤ 2 GB). Log files `data*.log` go in the card root
- R17 (2.2k) holds CS, and so D8/GPIO15, low at reset. GPIO15 must be low for the ESP8266 to boot, and some cards pull CS up hard enough to beat the NodeMCU's own pull-down without it
- No card-detect: if the card wasn't in at boot, insert it and press Start Logging (it retries), or reboot

### Status LED (D2)
- WS2812B on +5V_VIN, data from GPIO3 (RX) through U3. The firmware uses NeoPixelBus's DMA method, which only works on GPIO3, and sets the serial port to TX only
- At power-up it goes red (booting), then cyan (starting the web server), then green (ready to connect). See README.md for all the colours
- It may flicker random colours while the board is being flashed over USB (the USB-serial chip drives RX). Harmless

### IPD031N03L MOSFET + heater
- Infineon OptiMOS 3, 30 V N-channel, logic level: Vgs(th) 1.0–2.2 V, Rds(on) ≤ 3.1 mΩ at 10 V and ≤ 4.4 mΩ at 4.5 V. Driven at 3.3 V from GPIO16 through R4: far more than enough at the ≤ 1.5 A the fuse allows
- R3 keeps the gate low while the ESP8266 boots or resets
- F1 (1.5 A hold) carries the heater and the logic (~40 mA), so the heater should stay under about 1.4 A: at least ~9 Ω at 12 V, ~17 W
- There is no hardware over-temperature cut-off on the board. Fit one in series with the heater (see PCB_REVISIONS.md)

## Bring-up

1. **Before fitting the NodeMCU:** check +12V, +5V_BUCK, +5V_VIN, +3V3, +3V3A and GND aren't shorted to each other.
2. **12 V only, NodeMCU not fitted:** with a current-limited supply (100 mA), measure:
   - +12V after F1: ~12 V (with J1 reversed: ~0 V and no current; Q2 blocks it)
   - +5V_BUCK (C12/C13): 5.0 V; +5V_VIN (D2 pin 1, U3 pin 5): ~4.7 V
   - V12_SENSE (C14): ~2.16 V at 12 V
3. **Fit the NodeMCU, 12 V on.** Expect ~35–45 mA from the supply once WiFi is up. Measure:
   - +3V3 at U2 pin 16 and +3V3A at U2 pin 15 (~3.3 V; +3V3A a few tens of mV lower)
   - C8 top pad: ~1.64 V at 25 °C with the PID NTC in J4, ~3.3 V with J4 empty
   - C9 top pad: ~2.79 V at 25 °C with the AUX NTC in J5, ~3.3 V with J5 empty
   - D8 at reset: ~0 V; Q1 gate: 0 V
4. **Flash** over USB (`make deploy`) and watch the boot output (115200 baud):
   ```
   Initializing heater PWM control... OK
   Status LED: WS2812B on GPIO3 (RX), NeoPixelBus DMA
   Status LED: RED - booting
   ===============================================
   ESP8266 Temperature Logger (PID + AUX Temp Sensors)
   PCB version - MCP3208 12-bit ADC
   Status LED: RED - booting
   ===============================================
   Setting up MCP3208 ADC... OK
   MCP3208 on SPI (D5 SCK, D6 MISO, D7 MOSI), CS = D1/GPIO5, 1 MHz
   CH0: 12 V supply sense (R14 100k / R15 22k)
   CH1: PID Temp Sensor (100k NTC, J4)
   CH2: AUX Temp Sensor (MF55 10k NTC, J5, selectable as the PID sensor)
   Testing sensor channels (MCP3208, 0-4095):
   CH0 (12 V supply): 2686 -> 12.00 V
   CH1 (PID Temp Sensor): 2026 -> 25.00°C
   CH2 (AUX Temp Sensor): 3447 -> 25.00°C
   Status LED: CYAN - preparing the web server
   ...
   Initializing data file... SD card initialized.
   ...
   Status LED: GREEN - ready, heater off
   SETUP COMPLETE - READY FOR CONNECTIONS
   ```
   (2026 and 3447 are the 25 °C codes with the current constants.) An empty J4/J5 shows ~4095 and "open", a shorted one ~0. With USB only (no 12 V), CH0 reads ~0 V. The LED should go red → cyan → green.
5. **12 V reading:** compare the page's 12 V Supply with a multimeter at J1; if they differ by more than a percent or two, set `SUPPLY_CALIBRATION_GAIN`.
6. **SD + ADC together:** start logging and check that rows appear and the temperatures stay right after the buffer writes (the bus is shared).
7. **Heater:** connect the heater, turn on manual power and check the LED goes blue → red with the power and the 12 V reading holds above 10 V. Turn it off: the LED goes back to green.
8. **Calibrate** (README.md, "Calibration"), then re-run a `/tune` step test.

## Troubleshooting

### Nothing powers up from 12 V
- J1 reversed: Q2 blocks it (no damage). Swap the wires.
- F1 tripped: a PTC resets a minute or so after the overload is removed and power is cycled.
- +5V_BUCK at 0 V with +12V present: check U4's solder joints (TSOT-23-6) and L1.

### Board won't boot (or only boots without the SD card)
- D8 (GPIO15) must be LOW at reset. R17 (2.2k) does this: check it is fitted and D8 reads ~0 V while the reset button is held.
- D3/D4 are left floating on this board, which is fine (the NodeMCU pulls them up).

### 12 V Supply reads ~0 V, or the low-supply warning appears
- With USB only, it reads ~0 V: expected. Connect 12 V.
- With 12 V connected: measure V12_SENSE (C14, ~2.16 V at 12 V). If C14 is right but the reading isn't, check U2 pin 1. If C14 is 0 V, check R14/R15.
- Warning only while heating: the supply sags below 10 V under the heater's load. Use a stronger supply or a smaller heater.

### Both temperatures -999 / N/A
- No 3.3 V at U2 pin 16 or +3V3A at pin 15 (check R16), D1 (CS) not reaching U2 pin 10, or the MCP3208 fitted the wrong way round. The boot message shows the raw codes.

### Temperatures wrong only after SD writes
- The card is holding the shared MISO line. Try another card.

### LED never lights / random colours
The firmware sets the LED red within a second of boot and prints every LED change ("Status LED: ..."). If those lines print but the LED stays dark:
- **5 V:** D2 pin 1 (VDD) and U3 pin 5 should be ~4.7 V (from the regulator through D4, or USB). If they read 0 V, check D4 and +5V_BUCK.
- **Level shifter U3 (74AHCT1G125):** pin 1 (OE) and pin 3 at 0 V; pin 2 is the input from RX; pin 4 is the output to R8. Check its orientation (pin 1 dot).
- **WS2812B D2 orientation:** the marked (cut) corner doesn't mean the same pin on every WS2812B version (on several it marks pin 3, GND, not pin 1), so check it against the datasheet of the exact part fitted. Rotated, it stays dark and can be damaged.
- **Data:** on a scope or logic analyser, U3 pin 4 should show a short 800 kHz burst each time the colour changes. If U3 pin 2 has the burst but pin 4 doesn't, U3 is the problem; if neither does, check the RX pin of the NodeMCU socket.
- Random colours during flashing stop when the firmware starts.

### Heater never turns on / stays on
- Check the 12 V Supply reading first (see above).
- Gate should be 0 V off and ~3.3 V at 100 %. If the heater is on with the gate at 0 V, Q1 is damaged (check D1 is fitted the right way: cathode to +12 V).
- If the heater cuts out after a while, F1 may be tripping: the heater plus the logic draw more than ~1.5 A.

## Expected performance

- Sampling: one cycle (CH1, CH2, CH0) every 6 ms, up to ~167 rows/s; the PID averages all cycles between its 500 ms updates
- Resolution at 65 °C: ~20 codes/°C (PID sensor), ~37 codes/°C (AUX); 12 V supply ~4.5 mV per code
- Accuracy: temperatures not yet calibrated on the PCB (expect ~±2 °C until they are); 12 V supply about ±3 % uncalibrated
- Logging: 50-row buffer written to the SD card, ~115 bytes per row (20 columns): ~70 MB/h at the full rate, ~2 MB/h with averaging on (32 cycles per row)
- Supply current: ~35–45 mA at 12 V with the heater off
