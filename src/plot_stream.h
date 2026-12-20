#ifndef PLOT_STREAM_H
#define PLOT_STREAM_H

#include <Arduino.h>

// Live plot rows for the page, at the rate the data is read and logged:
// with averaging off one row per sample cycle (~6 ms), with averaging on one
// row per averageSamples cycles (the same averaging as the log rows).
// readSensors() adds every cycle; each WebSocket update (every 0.5 s) sends the
// rows since the last update as one batch, plus the exact noise statistics of
// all of them. A batch carries at most plotRowCap rows: past that the rows are
// thinned evenly (the statistics still cover every row) and the page says so.
// The cap drops by half when a broadcast takes longer than PLOT_SEND_BUDGET_US
// and grows back slowly (see SAFETY_REVIEW.md).
// Size: the build uses lwIP "low memory" (TCP_MSS 536, so a 1072-byte TCP send
// buffer per client). A write bigger than the free buffer waits for the phone to
// acknowledge earlier data, a Wi-Fi round trip (tens to hundreds of ms with
// phone power saving). So the rows go as a compact binary frame (6 bytes a row):
// a full 0.5 s update of raw rows is ~400 B of status text + ~500 B of rows.

extern const uint16_t PLOT_BUFFER_ROWS;     // Rows held between two updates
extern const uint16_t PLOT_MAX_ROWS;        // Highest rows per batch
extern const uint16_t PLOT_MIN_ROWS;        // Lowest the cap goes
extern const unsigned long PLOT_SEND_BUDGET_US;  // Broadcast time that halves the cap

extern const unsigned long SAMPLE_INTERVAL;   // Sample cycle, ms (main.cpp)
extern bool plotStreaming;          // Set when the page is open (WebSocket clients)
extern uint16_t plotRowCap;         // Rows per batch right now
extern unsigned long plotRowsLost;  // Rows that didn't fit the buffer (loop stalled > ~1 s)
extern unsigned long plotLastSendUs, plotMaxSendUs;   // Broadcast time, last and highest

// One sample cycle: raw codes and the temperatures readSensors() already worked out
void addPlotCycle(unsigned long now, uint16_t pidAdc, uint16_t auxAdc, float pidTemp, float auxTemp);
// Takes the rows since the last call: appends ,"pb":..,"pn":..,"ps":[..],"pa":[..]
// to the update and fills the binary frame (plotBatchData/Size) sent right after it
void appendPlotBatch(String& msg);
const uint8_t* plotBatchData();
size_t plotBatchSize();
// After the broadcast: adjusts the cap to the time it took
void notePlotSendTime(unsigned long us);

#endif
