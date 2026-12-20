#include "data_manager.h"
#include "safety_system.h"
#include "heater_controller.h"  // PID gains written with each row
#include "sensor_manager.h"     // thermistorAdcToVoltage()
#include "control_service.h"    // serviceControl() during long SD operations
#include "event_log.h"

// CSV header. The first six columns are the original format; the rest were
// appended so older analysis scripts that read by column name keep working.
// temperature / thermistor_adc / thermistor_v = PID Temp Sensor (channel 1)
// aux_temp / aux_adc / aux_v                  = AUX Temp Sensor (channel 2)
// samples = sample cycles in the row (1 = raw; N = averaged, *_adc are means)
// control = sensor the PID controls (0 = PID Temp Sensor, 1 = AUX Temp Sensor);
//           target_temp applies to that sensor
// step    = setpoint program step (1-100) when the row was sampled, 0 = none
// adc_fs  = ADC full scale for the *_adc columns: 4096 on the PCB (MCP3208,
//           12-bit). Logs from the old board have no adc_fs column and are
//           0-1023 (ESP8266 A0).
// voltage  = 12 V supply voltage (V) from MCP3208 CH0 (R14/R15 divider);
//            on the old board this column was the A0 voltage channel
// voltage_adc = its CH0 code (0-4095)
// Stored in flash (PROGMEM) to save RAM; print it with printCsvHeader().
const char CSV_HEADER[] PROGMEM =
    "timestamp,voltage,temperature,heater_state,target_temp,pid_output,"
    "voltage_adc,thermistor_adc,thermistor_v,pid_enabled,kp,ki,kd,"
    "aux_temp,aux_adc,aux_v,samples,control,step,adc_fs";

static void printCsvHeader(File& f) {
  f.println(FPSTR(CSV_HEADER));
}

// File system (SD card)
File dataFile;
char logFileName[20] = "";  // Current log file; stays empty if the SD card was not ready at boot

// Statistics for debugging
unsigned long totalReadings = 0;

// Buffer constants and variables
const int BUFFER_SIZE = 50;  // Reduced from 100 to save 1,400 bytes RAM
SensorReading readings[BUFFER_SIZE];
int bufferIndex = 0;
bool bufferFull = false;

// File rotation settings
const unsigned long MAX_FILE_SIZE = 50000000;  // 50MB max per file (prevents 4GB FAT32 limit)

// Averaging (oversampling), see data_manager.h
bool averagingEnabled = false;                 // Off: log every sample cycle raw
const uint8_t MIN_AVERAGE_SAMPLES = 2;
const uint8_t MAX_AVERAGE_SAMPLES = 100;
const uint8_t DEFAULT_AVERAGE_SAMPLES = 32;    // 32 cycles x ~6 ms = ~0.2 s per row
uint8_t averageSamples = DEFAULT_AVERAGE_SAMPLES;

// Running sums of the raw counts for the row being averaged
static uint32_t avgThermistorSum = 0;
static uint32_t avgAuxSum = 0;
static uint32_t avgSupplySum = 0;
static uint8_t avgCount = 0;
static unsigned long avgFirstTime = 0;

void resetRowAverage() {
  avgThermistorSum = 0;
  avgAuxSum = 0;
  avgSupplySum = 0;
  avgCount = 0;
}

// Put one finished row in the RAM buffer; write the buffer to the SD card when full
static void storeRow(const SensorReading& row) {
  readings[bufferIndex] = row;
  totalReadings++;
  bufferIndex++;
  if (bufferIndex >= BUFFER_SIZE) {
    Serial.print("Buffer full, writing to file... ");
    bufferIndex = 0;
    bufferFull = true;
    writeBufferToFile();
    Serial.println("done");
  }
}

void addSampleCycle(const SensorReading& cycle) {
  if (!averagingEnabled) {
    if (avgCount > 0) resetRowAverage();
    storeRow(cycle);
    return;
  }

  // Averaging: sum the raw counts. Averaging counts (not temperatures) keeps the
  // conversion's open/short checks working and lets noise resolve fractions of
  // a count.
  if (avgCount == 0) avgFirstTime = cycle.timestamp;
  avgThermistorSum += (uint32_t)cycle.thermistorAdc;
  avgAuxSum += (uint32_t)cycle.auxThermistorAdc;
  avgSupplySum += (uint32_t)cycle.voltageAdc;
  avgCount++;
  if (avgCount < averageSamples) return;

  // Heater/PID state and target come from the last cycle; the timestamp is the
  // middle of the window (first and last PID Temp Sensor samples).
  SensorReading row = cycle;
  float n = avgCount;
  row.timestamp = avgFirstTime + (cycle.timestamp - avgFirstTime) / 2;
  row.voltageAdc = avgSupplySum / n;   // 12 V supply, CH0
  row.thermistorAdc = avgThermistorSum / n;
  row.auxThermistorAdc = avgAuxSum / n;
  row.voltage = adcToSupplyVoltage(row.voltageAdc);
  row.temperature = convertThermistorToTemperature(row.thermistorAdc);
  row.samples = avgCount;
  resetRowAverage();
  storeRow(row);
}

// Raw rows print whole counts, as before; averaged rows print the mean to 2 decimals
static void printAdc(File& f, const SensorReading& r, float adc) {
  if (r.samples > 1) f.print(adc, 2);
  else f.print((int)adc);
}

// Write operation safety
bool writeInProgress = false;
unsigned long writeStartTime = 0;
const unsigned long MAX_WRITE_TIME = 5000;  // 5 second max write time (less than 8 sec watchdog)

bool initializeSDCard() {
  // SD.begin() returns at once when the card is already mounted, so this is
  // cheap to call before every SD operation
  static bool reported = false;
  if (!SD.begin(SS)) {
    Serial.println("ERROR: SD card initialization failed!");
    reported = false;
    return false;
  }
  if (!reported) Serial.println("SD card initialized.");
  reported = true;
  return true;
}

// data.log, data_1.log ... data_99999.log: the only names the web page may
// download or delete (no paths, nothing else on the card)
bool isSafeLogName(const char* name) {
  if (strncmp(name, "data", 4) != 0) return false;
  const char* p = name + 4;
  if (*p == '_') {
    p++;
    int digits = 0;
    while (*p >= '0' && *p <= '9') { p++; digits++; }
    if (digits < 1 || digits > 5) return false;
  }
  return strcmp(p, ".log") == 0;
}

void getNewLogFileName() {
  strcpy(logFileName, "data.log");
  if (SD.exists(logFileName)) {
    int n = 1;
    do {
      sprintf(logFileName, "data_%d.log", n++);
    } while (SD.exists(logFileName));
  }
}

void writeBufferToFile() {
    // Check if a write is already in progress (prevent concurrent writes)
    if (writeInProgress) {
        unsigned long elapsed = millis() - writeStartTime;
        if (elapsed > MAX_WRITE_TIME) {
            Serial.println("ERROR: Previous write operation timed out!");
            Serial.print("ERROR: Write took ");
            Serial.print(elapsed);
            Serial.println("ms (max allowed: 5000ms)");
            
            // Force close any open file handle
            if (dataFile) {
                dataFile.close();
                Serial.println("ERROR: Forced file close after timeout");
            }
            
            writeInProgress = false;
            
            // Clear buffer to prevent repeated failed writes
            bufferIndex = 0;
            bufferFull = false;
            Serial.println("ERROR: Buffer cleared to prevent corruption loop");
        } else {
            Serial.println("SKIP: Write already in progress, skipping this batch");
        }
        return;
    }
    
    // Mark write as in progress
    writeInProgress = true;
    writeStartTime = millis();
    
    // Keep control and the safety checks running during the write (SD card
    // operations can take from ms to seconds); see control_service.h
    serviceControl();
    
    // Check if we need to rotate to a new file (prevent 4GB limit crash)
    if (SD.exists(logFileName)) {
        serviceControl();
        File sizeCheck = SD.open(logFileName, FILE_READ);
        if (sizeCheck) {
            unsigned long currentSize = sizeCheck.size();
            sizeCheck.close();
            serviceControl();
            
            if (currentSize >= MAX_FILE_SIZE) {
                Serial.print("FILE ROTATION: Current file reached ");
                Serial.print(currentSize / 1000000);
                Serial.print("MB (limit: ");
                Serial.print(MAX_FILE_SIZE / 1000000);
                Serial.println("MB)");
                
                serviceControl();
                
                // Get next available log filename
                getNewLogFileName();
                
                // Create new file with header
                File newFile = SD.open(logFileName, FILE_WRITE);
                if (newFile) {
                    printCsvHeader(newFile);
                    newFile.close();
                    serviceControl();
                    Serial.print("FILE ROTATION: Created new log file: ");
                    Serial.println(logFileName);
                    logEvent(PSTR("Log file full, now writing %s"), logFileName);
                } else {
                    Serial.println("FILE ROTATION: ERROR - Could not create new file!");
                    writeInProgress = false;
                    return;
                }
            }
        }
    }
    
    // Open file for appending with timeout protection
    unsigned long openStart = millis();
    dataFile = SD.open(logFileName, FILE_WRITE);
    
    if (!dataFile) {
        Serial.println("ERROR: Could not open data file for writing!");
        writeInProgress = false;
        return; // Exit if file cannot be opened
    }
    
    unsigned long openTime = millis() - openStart;
    if (openTime > 1000) {
        Serial.print("WARNING: File open took ");
        Serial.print(openTime);
        Serial.println("ms (slow SD card?)");
    }

    // Every log file starts with the CSV header. A file that is empty here was
    // just (re)created: e.g. the current log file was deleted from the web page
    // or the card, and SD.open() made a new, empty one under the same name.
    if (dataFile.size() == 0) {
        printCsvHeader(dataFile);
        Serial.print("Log file was empty or missing - wrote CSV header to ");
        Serial.println(logFileName);
    }
    
    serviceControl();

    // Determine how many readings to write
    int readingsToWrite = bufferFull ? BUFFER_SIZE : bufferIndex;
    if (readingsToWrite == 0) {
        dataFile.close();
        writeInProgress = false;
        return; // Nothing to write
    }

    float batchTempMin = 999.0, batchTempMax = -999.0, batchTempSum = 0.0;
    float batchAuxMin = 999.0, batchAuxMax = -999.0, batchAuxSum = 0.0;
    int batchCount = 0;
    int validTempCount = 0;
    int validAuxCount = 0;

    // Write with frequent watchdog feeding and timeout checking
    for (int i = 0; i < readingsToWrite; i++) {
        // Check for timeout during write
        if (millis() - writeStartTime > MAX_WRITE_TIME) {
            Serial.print("ERROR: Write timeout after ");
            Serial.print(i);
            Serial.print("/");
            Serial.print(readingsToWrite);
            Serial.println(" readings");
            dataFile.close();
            writeInProgress = false;
            // Don't clear buffer - will retry next time
            return;
        }
        
        // Every 10 rows: sample, safety checks, PID (and the watchdog)
        if (i % 10 == 9) {
            serviceControl();
        }
        
        dataFile.print(readings[i].timestamp);
        dataFile.print(",");
        dataFile.print(readings[i].voltage, 6);
        dataFile.print(",");
        dataFile.print(readings[i].temperature, 3);
        dataFile.print(",");
        dataFile.print(readings[i].heaterState ? 1 : 0);
        dataFile.print(",");
        dataFile.print(readings[i].targetTemp, 2);
        dataFile.print(",");
        dataFile.print(readings[i].pidValue, 2);
        // Columns added after the original six (see CSV_HEADER)
        dataFile.print(",");
        printAdc(dataFile, readings[i], readings[i].voltageAdc);
        dataFile.print(",");
        printAdc(dataFile, readings[i], readings[i].thermistorAdc);
        dataFile.print(",");
        dataFile.print(thermistorAdcToVoltage(readings[i].thermistorAdc), 4);
        dataFile.print(",");
        dataFile.print(readings[i].pidEnabled ? 1 : 0);
        dataFile.print(",");
        dataFile.print(pidKp, 3);
        dataFile.print(",");
        dataFile.print(pidKi, 3);
        dataFile.print(",");
        dataFile.print(pidKd, 3);
        // AUX Temp Sensor (channel 2), computed from the raw count
        float aux = convertAuxThermistorToTemperature(readings[i].auxThermistorAdc);
        dataFile.print(",");
        dataFile.print(aux, 3);
        dataFile.print(",");
        printAdc(dataFile, readings[i], readings[i].auxThermistorAdc);
        dataFile.print(",");
        dataFile.print(thermistorAdcToVoltage(readings[i].auxThermistorAdc), 4);
        dataFile.print(",");
        dataFile.print(readings[i].samples);
        dataFile.print(",");
        dataFile.print(readings[i].control);
        dataFile.print(",");
        dataFile.print(readings[i].step);
        dataFile.println(F(",4096"));   // adc_fs: MCP3208 full scale

        if (aux > -50 && aux < 150) {
            if (aux < batchAuxMin) batchAuxMin = aux;
            if (aux > batchAuxMax) batchAuxMax = aux;
            batchAuxSum += aux;
            validAuxCount++;
        }

        float t = readings[i].temperature;

        if (t > -50 && t < 150) {
            if (t < batchTempMin) batchTempMin = t;
            if (t > batchTempMax) batchTempMax = t;
            batchTempSum += t;
            validTempCount++;
        }
        batchCount++;
    }
    
    serviceControl();
    
    // Close with timeout tracking
    unsigned long closeStart = millis();
    dataFile.close();
    unsigned long closeTime = millis() - closeStart;
    
    if (closeTime > 1000) {
        Serial.print("WARNING: File close took ");
        Serial.print(closeTime);
        Serial.println("ms (slow SD card?)");
    }
    
    serviceControl();
    
    // Mark write as complete
    writeInProgress = false;
    unsigned long totalWriteTime = millis() - writeStartTime;

    Serial.print("Wrote ");
    Serial.print(batchCount);
    Serial.print(" sensor readings to file in ");
    Serial.print(totalWriteTime);
    Serial.println("ms");

    if (validTempCount > 0) {
      Serial.print(F("  PID Temp Sensor - Min=")); Serial.print(batchTempMin, 2);
      Serial.print("°C, Max="); Serial.print(batchTempMax, 2);
      Serial.print("°C, Avg="); Serial.print(batchTempSum / validTempCount, 2); Serial.println("°C");
    } else {
      Serial.println(F("  PID Temp Sensor - No valid readings (thermistor not connected?)"));
    }
    if (validAuxCount > 0) {
      Serial.print(F("  AUX Temp Sensor - Min=")); Serial.print(batchAuxMin, 2);
      Serial.print("°C, Max="); Serial.print(batchAuxMax, 2);
      Serial.print("°C, Avg="); Serial.print(batchAuxSum / validAuxCount, 2); Serial.println("°C");
    } else {
      Serial.println(F("  AUX Temp Sensor - No valid readings (thermistor not connected?)"));
    }
    
    // Check if write took too long (warning threshold)
    if (totalWriteTime > 2000) {
        Serial.print("⚠️  WARNING: Slow SD write (");
        Serial.print(totalWriteTime);
        Serial.println("ms). Consider replacing SD card.");
    }

    // Reset buffer index only after successful write
    bufferIndex = 0;
    bufferFull = false; // Reset full flag
}

void initializeDataFile() {
  if (initializeSDCard()) {
    getNewLogFileName();
    dataFile = SD.open(logFileName, FILE_WRITE);
    if (dataFile) {
      printCsvHeader(dataFile);
      dataFile.close();
      Serial.print("Created new data file: ");
      Serial.println(logFileName);
    } else {
      Serial.println("ERROR: Could not create data file!");
    }
  }
}

// Deletes every data*.log file except the one being written. The names are
// collected first (removing entries while iterating the directory can skip
// files), and control keeps running between deletes. Returns the number of
// files deleted; *failed (optional) gets the number that could not be.
int deleteAllLogs(int* failed) {
  int removed = 0, errors = 0;
  if (!initializeSDCard()) { if (failed) *failed = 0; return -1; }
  const int MAX_BATCH = 32;          // Names per pass (24 bytes each on the stack)
  char names[MAX_BATCH][24];
  for (int pass = 0; pass < 20; pass++) {
    int n = 0;
    bool more = false;
    File root = SD.open("/");
    while (root) {
      File entry = root.openNextFile();
      if (!entry) break;
      const char* name = entry.name();
      if (!entry.isDirectory() && isSafeLogName(name) && strcmp(name, logFileName) != 0) {
        if (n < MAX_BATCH) { strncpy(names[n], name, sizeof(names[n]) - 1); names[n][sizeof(names[n]) - 1] = '\0'; n++; }
        else more = true;
      }
      entry.close();
      serviceControl();
    }
    if (root) root.close();
    for (int i = 0; i < n; i++) {
      if (SD.remove(names[i])) {
        removed++;
        Serial.print("Removed: ");
        Serial.println(names[i]);
      } else {
        errors++;
      }
      serviceControl();
    }
    if (!more || n == 0) break;
  }
  if (failed) *failed = errors;
  return removed;
}

void flushDataBuffer() {
  if (bufferIndex > 0) {
    Serial.println("Flushing remaining buffer to file...");
    writeBufferToFile(); // Ensure buffer is flushed
  } else {
    Serial.println("Buffer empty, nothing to flush.");
  }
}

void emergencyFileCleanup() {
  // Force close any open file handle
  if (dataFile) {
    Serial.println("EMERGENCY: Forcing file close");
    dataFile.close();
  }
  
  // Reset write-in-progress flag
  if (writeInProgress) {
    Serial.println("EMERGENCY: Clearing write-in-progress flag");
    writeInProgress = false;
  }
  
  Serial.println("EMERGENCY: File cleanup complete");
}
