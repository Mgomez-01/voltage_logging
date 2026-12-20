#include "plot_stream.h"
#include "sensor_manager.h"
#include "data_manager.h"

const uint16_t PLOT_BUFFER_ROWS = 192;          // 1.5 KB; ~1.1 s of raw cycles
const uint16_t PLOT_MAX_ROWS = 100;             // A 0.5 s batch of raw cycles is ~83 rows
const uint16_t PLOT_MIN_ROWS = 20;
const unsigned long PLOT_SEND_BUDGET_US = 20000;   // 20 ms

static const int16_t PLOT_FAULT = INT16_MIN;    // Sensor fault: sent as null

struct PlotRow {
  uint32_t t;      // millis() of the row (last cycle in it)
  int16_t s, a;    // Sheet and sample, 0.01 °C
};
static PlotRow ring[PLOT_BUFFER_ROWS];
// The rows of one update as a binary WebSocket frame: uint32 time of the first
// row (millis), then per row uint16 ms since the previous row, int16 sheet,
// int16 sample (0.01 °C, -32768 = fault), all little-endian. 6 bytes a row
// instead of ~13 as text, so an update fits the TCP send buffer (see .h).
static uint8_t binBuf[4 + 6 * 100];
static size_t binLen = 0;
static uint16_t ringHead = 0, ringCount = 0;   // Oldest row, number of rows

bool plotStreaming = false;
uint16_t plotRowCap = PLOT_MAX_ROWS;
unsigned long plotRowsLost = 0;
unsigned long plotLastSendUs = 0, plotMaxSendUs = 0;

// Rows being averaged (averaging on)
static uint32_t sumPid = 0, sumAux = 0;
static uint8_t sumCount = 0;
static bool sumPidBad = false, sumAuxBad = false;

static int16_t toCenti(float t) {
  if (isnan(t) || t <= -100 || t > 320) return PLOT_FAULT;
  return (int16_t)lroundf(t * 100);
}

static void pushRow(unsigned long now, int16_t s, int16_t a) {
  if (ringCount == PLOT_BUFFER_ROWS) {   // Full: drop the oldest
    ringHead = (ringHead + 1) % PLOT_BUFFER_ROWS;
    ringCount--;
    plotRowsLost++;
  }
  PlotRow& r = ring[(ringHead + ringCount) % PLOT_BUFFER_ROWS];
  r.t = now; r.s = s; r.a = a;
  ringCount++;
}

void addPlotCycle(unsigned long now, uint16_t pidAdc, uint16_t auxAdc, float pidTemp, float auxTemp) {
  if (!plotStreaming) { ringCount = 0; sumCount = 0; return; }
  if (!averagingEnabled || averageSamples < 2) {
    sumCount = 0;
    pushRow(now, toCenti(pidTemp), toCenti(auxTemp));
    return;
  }
  // Same averaging as the log rows: mean of the raw codes, then converted
  if (sumCount == 0) { sumPid = sumAux = 0; sumPidBad = sumAuxBad = false; }
  sumPid += pidAdc; sumAux += auxAdc; sumCount++;
  if (isnan(pidTemp) || pidTemp <= -100) sumPidBad = true;
  if (isnan(auxTemp) || auxTemp <= -100) sumAuxBad = true;
  if (sumCount < averageSamples) return;
  float n = sumCount;
  int16_t s = sumPidBad ? PLOT_FAULT : toCenti(convertThermistorToTemperature(sumPid / n));
  int16_t a = sumAuxBad ? PLOT_FAULT : toCenti(convertAuxThermistorToTemperature(sumAux / n));
  sumCount = 0;
  pushRow(now, s, a);
}

// Count, mean, standard deviation, min and max (Welford), in °C
struct RowStats {
  uint16_t n = 0; float mean = 0, m2 = 0, lo = 0, hi = 0;
  void add(int16_t v) {
    if (v == PLOT_FAULT) return;
    float x = v / 100.0f;
    if (n == 0) { lo = hi = x; }
    if (x < lo) lo = x;
    if (x > hi) hi = x;
    n++;
    float d = x - mean; mean += d / n; m2 += d * (x - mean);
  }
  void append(String& msg) const {
    msg += '['; msg += n;
    if (n) {
      msg += ','; msg += String(mean, 3);
      msg += ','; msg += String(n > 1 ? sqrtf(m2 / (n - 1)) : 0.0f, 4);
      msg += ','; msg += String(lo, 2);
      msg += ','; msg += String(hi, 2);
    }
    msg += ']';
  }
};

static void put16(uint16_t v) { binBuf[binLen++] = v & 0xFF; binBuf[binLen++] = v >> 8; }
const uint8_t* plotBatchData() { return binBuf; }
size_t plotBatchSize() { return binLen; }

void appendPlotBatch(String& msg) {
  uint16_t n = ringCount;   // Rows added from here on go in the next batch
  RowStats ss, sa;
  uint16_t cap = plotRowCap;
  if (cap > PLOT_MAX_ROWS) cap = PLOT_MAX_ROWS;
  bool first = true;
  uint32_t prev = 0;
  uint16_t sent = 0;
  binLen = 0;
  for (uint16_t i = 0; i < n; i++) {
    const PlotRow& r = ring[(ringHead + i) % PLOT_BUFFER_ROWS];
    ss.add(r.s); sa.add(r.a);
    // Over the cap: keep `cap` rows, evenly spread
    if (n > cap && (uint32_t)i * cap % n >= cap) continue;
    if (first) {
      prev = r.t;
      first = false;
      binBuf[0] = r.t & 0xFF; binBuf[1] = (r.t >> 8) & 0xFF; binBuf[2] = (r.t >> 16) & 0xFF; binBuf[3] = r.t >> 24;
      binLen = 4;
    }
    uint32_t dt = r.t - prev;                     // ms since the previous row sent
    put16(dt > 65535 ? 65535 : dt);
    put16((uint16_t)r.s); put16((uint16_t)r.a);
    prev = r.t;
    sent++;
  }
  msg += F(",\"pb\":"); msg += sent;           // Rows in the binary frame that follows
  msg += F(",\"pn\":"); msg += n;              // Rows in the batch (sent or not)
  msg += F(",\"ps\":"); ss.append(msg);
  msg += F(",\"pa\":"); sa.append(msg);
  ringHead = (ringHead + n) % PLOT_BUFFER_ROWS;
  ringCount -= n;
}

void notePlotSendTime(unsigned long us) {
  plotLastSendUs = us;
  if (us > plotMaxSendUs) plotMaxSendUs = us;
  if (us > PLOT_SEND_BUDGET_US) {
    plotRowCap = max((uint16_t)(plotRowCap / 2), PLOT_MIN_ROWS);
  } else if (us < PLOT_SEND_BUDGET_US / 2 && plotRowCap < PLOT_MAX_ROWS) {
    plotRowCap = min((uint16_t)(plotRowCap + 5), PLOT_MAX_ROWS);
  }
}
