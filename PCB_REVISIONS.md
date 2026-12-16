# PCB revisions

The `pcb_voltage_logging` board's revision history, checked against what the project needs: a standalone logger and heater controller, powered from its 12 V supply and run unattended for up to 6 hours. Fabrication notes are in [PCB_IMPLEMENTATION.md](PCB_IMPLEMENTATION.md); the current wiring is in [WIRING_GUIDE.md](WIRING_GUIDE.md).

- **Rev A** (fab outputs of 2026-11-13): first PCB. MCP3208 ADC, on-board microSD, WS2812B status LED. Logic powered only from the NodeMCU's USB.
- **Rev B** (current, BOM `pcb_voltage_logging_latest.csv`): 12 V → 5 V regulator, reverse-polarity protection, filtered ADC supply, 12 V supply monitor, SD chip-select pull-down, new heater MOSFET. Measured: 37–38 mA from 12 V after start-up with the heater off.

This document reflects a review of the rev B schematic netlist (`../pcb_voltage_logging/pcb_voltage_logging.kicad_sch`), not of the copper layout, except where noted.

## Status

| # | Item | Rev B | Firmware |
|---|---|---|---|
| 1 | 12 V → 5 V regulator feeding VIN | **Done**: AP63205 (U4) | None needed |
| 2 | Reverse-polarity protection on J1 | **Done**: AO3407A P-FET (Q2) | None needed |
| 3 | Hardware over-temperature cut-off for the heater | **Open** | None needed |
| 4 | SD chip select vs. the GPIO15 boot pin | **Done**: R17 2.2k pull-down (CS kept on D8) | None needed |
| 5 | 12 V supply monitor on CH0 | **Done**: R14/R15/C14 | **Done**: logged in `voltage`, shown on the page, low-supply warning |
| 6 | Filtered analog supply for VREF and the NTC dividers | **Done**: +3V3A via R16/C15 | None needed |
| 7 | J7 spare header | **Partly**: nets renamed ADC_CH3…7; still reversed, no input protection | Channel map comment |
| 8 | microSD card-detect | Open | Would need a pin and a check |
| 9 | Test points, power LED | Open (none in the netlist) | None |
| 10 | Heater return current kept away from the ADC ground | Check on the board | None |
| 11 | Regulator capacitor derating (C11, C12/C13) | New check | None |
| 12 | +3V3A as the 12 V monitor's reference | New note | None |

---

## Done in rev B

### 1. 12 V → 5 V regulator (U4, AP63205WU)
On rev A, the 12 V input only fed the heater. All the logic ran from the NodeMCU's USB, so the board needed two supplies, and a loose USB cable ended a run.

Rev B:
- U4 runs from +12V after the fuse, with EN tied to VIN. It drives L1 (Bourns SRN4018, 4.7 µH) and C12/C13 (2 × 22 µF) to make +5V_BUCK.
- C11 (10 µF, 25 V) is the input capacitor; C10 (100 nF) is the bootstrap capacitor.
- D4 (B5819W) feeds +5V_BUCK into +5V_VIN, which supplies the NodeMCU's VIN, the WS2812B and U3, at about 4.7 V.
- With USB also connected, the higher 5 V supply wins, and D4 stops the regulator pushing current into the PC's USB port.

Measured: 37–38 mA from 12 V after start-up with the heater off. That is about 0.45 W, or ~80 mA at 5 V after the regulator's losses, which is in line with the ESP8266 running its WiFi access point.

### 2. Reverse-polarity protection (Q2 AO3407A, D3, R13)
- Q2 is a P-channel MOSFET (30 V, ≤ 48 mΩ at −10 V) in the +12 V line: drain to J1, source to +12V_IN.
- R13 (10k) pulls the gate to GND, and D3 (BZT52C15) clamps gate-to-source at 15 V, which is inside Q2's ±20 V gate rating.
- With J1 the right way round, the body diode conducts first and the gate then turns the FET fully on: ~0.1 W at 1.5 A. With J1 reversed, Q2 stays off.
- On rev A, a reversed supply shorted through Q1's body diode and D1 until the fuse tripped.

### 4. SD chip select and the GPIO15 boot pin (R17)
GPIO15 (D8) must be low at reset or the ESP8266 won't boot. An SD card's internal pull-up on CS can be as strong as 10 kΩ, which could beat the NodeMCU's own pull-down (~10–12 kΩ) and stop the board booting with some cards inserted.

Rev B keeps CS on D8 and adds R17 (2.2k) to GND on the card side of R11. Even against a 10k card pull-up, that holds D8 at ~0.5 V at reset. The cost is ~1.5 mA through R17 whenever CS is high, which is fine.

### 5. 12 V supply monitor (R14, R15, C14 → CH0)
- +12V (after F1) feeds R14 (100k 1 %) into CH0, with R15 (22k 1 %) and C14 (100 nF) to GND.
- 12 V gives 2.16 V at CH0 (code ~2686), and full scale is ~18.3 V.
- The firmware reads CH0 every sample cycle and logs it in the `voltage` column (always 0 on rev A).
- It shows the reading on the page, and warns if the heater is on while the supply is below 10 V for 2 s. That catches a missing supply, a tripped fuse or a sagging supply. See README.md, "12 V supply monitor".

### 6. Filtered analog supply (+3V3A: R16, C15, C7)
+3V3A is the NodeMCU's +3V3 through R16 (47 Ω), with C15 (22 µF) and C7 (1 µF). It feeds the MCP3208 VREF, the tops of R1 and R2, and J7 pin 6. The MCP3208's VDD stays on +3V3.

On rev A, WiFi and SD current spikes on +3V3 reached VREF directly but reached the thermistor inputs only through their RC filters, so they didn't cancel. Now both see the same filtered node.

### Also changed in rev B
- **Q1** is now an Infineon IPD031N03L: 30 V, logic level, Vgs(th) 1.0–2.2 V, ≤ 3.1 mΩ at 10 V and ≤ 4.4 mΩ at 4.5 V. Rev A used an AOD4144. The 3.3 V gate drive from GPIO16 through R4 is plenty at ≤ 1.5 A.
- **C3** (on +3V3) is now 22 µF.
- **F1** now carries the logic (~40 mA) as well as the heater. Keep the heater under ~1.4 A (≥ ~9 Ω at 12 V).

---

## Still open

### 3. Hardware over-temperature cut-off: **Must**
All the over-temperature protection is still in firmware:
- the 130 °C shutdown
- the sensor-fault shutdown
- the 6 h limit
- the watchdog

None of it helps if Q1 fails short (the usual MOSFET failure mode) or the gate is stuck high. The heater then runs at full power from 12 V, during runs meant to be left alone for hours.

**Fix without a new board:** a normally-closed thermal cut-off mounted on the heater sheet and wired in series with the heater on J2, between J2 pin 2 and the heater's negative lead (or the positive side). For example:
- a KSD9700 bimetal thermostat opening at ~130–140 °C, above the 120 °C sheet limit and the 130 °C firmware limit
- or a one-shot thermal fuse

**For rev C:** a second 2-pin connector in series with J2 (heater → J2 → cut-off connector → Q1 drain), with a jumper footprint across it for bench testing. Optionally, route the cut-off's state to a spare GPIO (D2/GPIO4), so the firmware can report "hardware cut-off open" instead of seeing the heater do nothing. Once the cut-off opens, the 12 V monitor still reads normally, because it is measured before the heater.

### 7. J7 spare header: finish it
Rev B renamed the nets ADC_CH3…ADC_CH7, but J7 is still reversed (pin 1 = CH7 … pin 5 = CH3), and the inputs go straight to the MCP3208 pins. For rev C:
- Either reverse the order (pin 1 = CH3) or silkscreen each pin with its channel.
- Put a 1k series resistor and a 100 nF cap to GND (footprints at least) on each input, so a sensor plugged in live, or a voltage above 3.3 V, can only push limited current into the MCP3208's clamp diodes.
- Note that J7 pin 6 is +3V3A, the ADC reference (see #12). Keep any load on it small: a thermistor divider is fine, a module drawing milliamps is not.

### 8. microSD card-detect: nice to have
The DM3AT's card-detect switch still isn't connected, so the firmware only finds out there's no card when `SD.begin()` fails.
- **Option:** route it to D2/GPIO4, which is free and not a boot pin, with a 10k pull-up to +3V3.
- **Firmware use:** show "no SD card" on the page and LED, or refuse Start Logging straight away.

### 9. Test points and a power LED: nice to have
- **Test points:**
  - +12V (after F1), +5V_BUCK, +5V_VIN, +3V3, +3V3A, GND (two)
  - V12_SENSE, PID_NTC and AUX_NTC (the C14/C8/C9 pads are used today)
  - SCK, MISO, MOSI, ADC_CS and SD CS, for a logic analyser
- **Power LEDs:** a small LED on +5V_BUCK, and one on +12V after F1, would show at a glance which supply is present and whether F1 has tripped. The 12 V reading on the page now covers part of this.

### 10. Heater return current: check on the board
The heater current (up to ~1.4 A, switched at 32 Hz) returns to J1 through the board's ground. If that path runs under U2, or between U2's AGND and the J4/J5 ground pins, the PWM edges appear between the NTC ground and the ADC ground as heater-synchronous noise.

**Test:** log raw rows (averaging off) with the heater at 50 % and look for a 32 Hz pattern in `thermistor_adc` and `aux_adc`. Also look for a dip in `voltage_adc`, which is expected: it shows the supply sagging under load.

**For rev C, if it shows:** take the heater return from Q1's source straight to J1's GND pin with its own wide trace or pour, joined to the logic ground at one point near J1.

### 11. Regulator capacitors: check derating
Ceramic capacitors lose much of their capacitance at their working DC voltage.

**C11 (10 µF, 25 V, 1206) at 12 V:**
- X5R/X7R parts like this keep only around 40–60 % of their value at 12 V.
- C4 (100 µF electrolytic) is on the same +12V net and covers the bulk.
- Keep C11 right at U4's VIN and GND pins, since it is what handles the switching current.

**C12/C13 (22 µF, 0805) at 5 V:**
- The AP63205 datasheet uses 2 × 22 µF on the output.
- 22 µF 0805 parts rated 6.3–10 V can drop to roughly half at 5 V.
- **Check:** the regulator is stable and the 5 V ripple is small (a scope on C12 with WiFi transmitting).
- **For rev C:** 1206 parts or 16 V-rated parts keep more of their value.

### 12. +3V3A as the 12 V monitor's reference: note
The thermistor readings are ratiometric, so +3V3A's exact voltage doesn't matter for them. The 12 V monitor does depend on it.
- R16 (47 Ω) carries the MCP3208 reference current plus both thermistor dividers.
- The AUX divider (R2 2k) draws ~0.3 mA at 25 °C and ~1 mA near 100 °C. So +3V3A sits roughly 15–50 mV below +3V3 depending on the AUX temperature, which shifts the 12 V reading by up to ~1 %.
- That is within the ±3 % the firmware states for the 12 V reading, and a multimeter check plus `SUPPLY_CALIBRATION_GAIN` takes out the fixed part.
- **For rev C, if better accuracy matters:** feed the 12 V divider's reading into a channel referenced to a fixed voltage reference, or give the MCP3208 VREF its own low-dropout reference. Moving VREF would mean the thermistor dividers need the same reference to stay ratiometric.

---

## Already fine (no change needed)

- **WS2812B data from RX/GPIO3** through the 74AHCT1G125 works with the firmware's NeoPixelBus DMA driver. The cost is a TX-only serial port and some LED flicker while flashing. If RX is ever wanted back for serial input, move LED_DATA to D4/GPIO2 and switch the firmware to NeoPixelBus's UART1 method, which is fixed to GPIO2.
- **MCP3208 and SD card on the shared SPI bus**, with series resistors on SCK, MOSI and SD CS. The firmware gives each its own SPI settings (1 MHz for the ADC).
- **D3/GPIO0 and D4/GPIO2 left floating.** The NodeMCU pulls them up.
- **VIN at ~4.7 V** (5.0 V minus D4) is fine for the NodeMCU's 3.3 V regulator, the WS2812B (≥ 3.5 V) and the 74AHCT1G125. Its VIH of 2.0 V still takes the 3.3 V data signal.

## Sources

- AP63205 datasheet (Diodes Inc.): input 3.8–32 V, fixed 5.0 V, 2 A, 1.1 MHz, TSOT-26; 4.7 µH, 10 µF in, 2 × 22 µF out, 100 nF bootstrap. https://www.mouser.com/datasheet/2/115/AP63200_AP63201_AP63203_AP63205-1525010.pdf
- AO3407A datasheet (Alpha & Omega): −30 V, RDS(on) < 48 mΩ at VGS = −10 V, < 78 mΩ at −4.5 V. https://aosmd.com/res/datasheets/AO3407A.pdf
- IPD031N03L G (Infineon OptiMOS 3): 30 V, RDS(on) ≤ 3.1 mΩ at 10 V, VGS(th) 1.0–2.2 V. https://www.digikey.at/en/products/detail/infineon-technologies/IPD031N03LGATMA1/1785597 and https://uk.rs-online.com/web/p/mosfets/1656560
- Rev A and rev B netlists: `../pcb_voltage_logging/pcb_voltage_logging.kicad_sch`
