# Open tasks

## Hardware test: live plot stream with several viewers (added 2026-12-16)
The dashboard now plots every row the board reads (`src/plot_stream.cpp`, see "Live plot stream" in
`SAFETY_REVIEW.md`). The send cost is only estimated (~3–5 ms per update with 3 viewers); check it on the board.

1. Flash firmware and filesystem (`make deploy`), open the dashboard on one phone/PC.
2. Averaging off (raw, ~167 rows/s). Open Diagnostics: note "Plot stream" (row cap, last / highest send ms,
   rows lost) and "Heater pauses".
3. Open the dashboard on 2 more devices (3 viewers). Leave them 5–10 min with the PID running at a normal
   setpoint, logging on.
4. Pass if: row cap stays at 100, highest send time well under the 20 ms budget, no rows lost, no heater pauses,
   no "Thinned" warning on the Statistics card, temperature control as steady as with one viewer.
5. Also try: one phone locked / walked out of Wi-Fi range while streaming (stalled client); the others keep
   updating and any heater pause shows in Events.
6. If the highest time gets near 20 ms or the cap drops: lower `PLOT_MAX_ROWS` in `src/plot_stream.cpp`
   (or use averaging) and repeat. Write the measured numbers into `SAFETY_REVIEW.md` in place of the estimates.
7. While there: take a noise floor with "Measure noise for 30 s" (heater off, steady room temperature),
   with averaging off and at a few averaging settings.

## Before giving boards to others
- Change `AP_PASSWORD` in `src/device_config.h`.
- Thermal cut-off in series with the heater (`PCB_REVISIONS.md`, `SAFETY_REVIEW.md` residual risk 1).
