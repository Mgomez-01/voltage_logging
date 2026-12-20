#include "event_log.h"
#include <stdarg.h>

struct EventEntry {
  uint32_t ms;
  uint16_t seq;
  char text[EVENT_TEXT_LEN];
};

static EventEntry events[EVENT_LOG_SIZE];
static uint16_t nextSeq = 1;
static uint8_t head = 0;    // Next slot to write
static uint8_t count = 0;

void logEvent(PGM_P format, ...) {
  EventEntry& e = events[head];
  va_list args;
  va_start(args, format);
  vsnprintf_P(e.text, sizeof(e.text), format, args);
  va_end(args);
  e.ms = millis();
  e.seq = nextSeq++;
  if (nextSeq == 0) nextSeq = 1;
  head = (head + 1) % EVENT_LOG_SIZE;
  if (count < EVENT_LOG_SIZE) count++;
  Serial.print(F("EVENT: "));
  Serial.println(e.text);
}

uint16_t lastEventSeq() {
  return count ? events[(head + EVENT_LOG_SIZE - 1) % EVENT_LOG_SIZE].seq : 0;
}

// Appends s to out as a JSON string (quotes and backslashes escaped)
static void appendJsonString(String& out, const char* s) {
  out += '"';
  for (; *s; s++) {
    char c = *s;
    if (c == '"' || c == '\\') { out += '\\'; out += c; }
    else if ((uint8_t)c < 0x20) out += ' ';
    else out += c;
  }
  out += '"';
}

void writeEventsJson(String& out, uint16_t since) {
  out.reserve(out.length() + 80 + count * 80);
  out += F("{\"seq\":");
  out += lastEventSeq();
  out += F(",\"now\":");
  out += millis();
  out += F(",\"ev\":[");
  bool first = true;
  for (uint8_t i = 0; i < count; i++) {
    const EventEntry& e = events[(head + EVENT_LOG_SIZE - count + i) % EVENT_LOG_SIZE];
    // Sequence numbers only wrap after 65535 events; treat a wrap as "send all"
    if (since != 0 && e.seq <= since && since <= lastEventSeq()) continue;
    if (!first) out += ',';
    first = false;
    out += '[';
    out += e.seq;
    out += ',';
    out += e.ms;
    out += ',';
    appendJsonString(out, e.text);
    out += ']';
  }
  out += F("]}");
}
