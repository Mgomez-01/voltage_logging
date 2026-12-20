#ifndef CONTROL_SERVICE_H
#define CONTROL_SERVICE_H

// Keeps the heater control and the safety checks running while the main loop
// is busy with something long: SD card writes, file downloads, deleting log
// files. Call it every few ms to tens of ms from any such loop.
//
// It feeds the watchdog, takes a sensor sample when one is due (live values,
// PID average and page readout; no log row), runs the heater safety checks
// (over-temperature, sensor fault, 6 h limit) and the PID, and turns the
// heater output back on after a stalled-loop cut. It does not touch the SD
// card, serve web requests or run the tuning test / setpoint program.
//
// Feeding the watchdog here is only right because every caller bounds its own
// run time (write timeouts, download stall timeout).
void serviceControl();
// Same, but the sample is logged as usual when logging is on (may write the
// buffer to the SD card). Only for callers that are not themselves in the
// middle of an SD card write, e.g. while sending a page or another log file.
void serviceControlAndLogging();
bool inControlService();            // True while serviceControl() is running
extern unsigned long rowsNotLogged; // Log rows skipped while inside serviceControl()

#endif // CONTROL_SERVICE_H
