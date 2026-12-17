/*
 * encoder_esp32s3 — external reference encoder for the MKS driver bench rig
 *
 * Purpose
 *   Counts the Aideepen 600 PPR encoder coupled to the MKS SERVO42D shaft and streams the
 *   count to the laptop, so every motor command can be checked against a position
 *   measurement that does not come from the motor itself.
 *
 * Hardware
 *   Encoder A -> GPIO 4, B -> GPIO 5. Each line has an external 4.7 kOhm pull-up to 3.3 V,
 *   because the encoder outputs are NPN open collector and S3 pins are not 5 V tolerant.
 *   The S3's PCNT peripheral counts the edges in hardware (via ESP32Encoder), so counting
 *   continues while the CPU is busy printing.
 *
 * Output: one line per sample at SAMPLE_RATE_HZ (500 Hz)
 *   <timestamp_us>,<count>\n
 *     timestamp_us : esp_timer_get_time(), microseconds since boot (64-bit, does not wrap)
 *     count        : full-quadrature count, 2400 counts per revolution, signed 64-bit
 *   Lines that start with '#' are status messages, not samples. Parsers must skip them.
 *
 * Commands: one letter followed by a newline
 *   z = zero the count    s = stop streaming    g = go (resume streaming)
 *   i = info/diagnostics  h = help
 */

#include <Arduino.h>
#include <ESP32Encoder.h>
#include "esp_timer.h"

// ---------------- Configuration ----------------

#ifndef SERIAL_BAUD
#define SERIAL_BAUD 921600   // used on the UART port only; native USB ignores the baud rate
#endif

static const int PIN_ENC_A = 4;                     // encoder channel A
static const int PIN_ENC_B = 5;                     // encoder channel B
static const uint32_t SAMPLE_RATE_HZ = 500;         // must match bench/encoder_reader.py
static const int64_t SAMPLE_PERIOD_US = 1000000 / SAMPLE_RATE_HZ;   // 2000 us

// Hardware glitch filter in 80 MHz APB cycles (12.5 ns each; max 1023): 250 -> 3.125 us.
// Pulses shorter than this are ignored as noise. The shortest real pulse is half a
// channel period at the encoder's 2000 RPM limit, 25 us, so real edges are never filtered.
static const uint16_t GLITCH_FILTER = 250;

static const char *FW_NAME = "encoder_esp32s3";
static const char *FW_VERSION = "1.0";

// ---------------- State ----------------

ESP32Encoder encoder;

static bool streaming = true;        // stream samples from boot so the reader can start at once
static int64_t nextSampleUs = 0;     // scheduled time of the next sample
static uint32_t samplesSent = 0;     // samples written to Serial
static uint32_t droppedLines = 0;    // samples skipped because the TX buffer was full
static uint32_t resyncs = 0;         // times the loop fell >10 periods behind and skipped ahead
static char cmdBuf[16];              // current command line being received
static size_t cmdLen = 0;

// ---------------- Helpers ----------------

// Status messages start with "# " so the host can tell them apart from samples.
static void status(const char *msg) {
  Serial.print("# ");
  Serial.println(msg);
}

// One line with everything needed to check the firmware is healthy.
static void printInfo() {
  char buf[200];
  snprintf(buf, sizeof(buf),
           "%s v%s rate_hz=%lu pins=A%d,B%d filter=%u count=%lld streaming=%d "
           "sent=%lu dropped=%lu resyncs=%lu",
           FW_NAME, FW_VERSION, (unsigned long)SAMPLE_RATE_HZ, PIN_ENC_A, PIN_ENC_B,
           (unsigned)GLITCH_FILTER, (long long)encoder.getCount(), streaming ? 1 : 0,
           (unsigned long)samplesSent, (unsigned long)droppedLines, (unsigned long)resyncs);
  status(buf);
}

static void printHelp() {
  status("commands: z=zero count, s=stop stream, g=go (resume), i=info, h=help");
  status("sample format: timestamp_us,count (2400 counts/rev)");
}

// Execute one complete command line.
static void handleCommand(const char *cmd) {
  switch (cmd[0]) {
    case 'z':
      encoder.clearCount();
      status("zeroed");
      break;
    case 's':
      streaming = false;
      status("stream stopped");
      break;
    case 'g':
      streaming = true;
      nextSampleUs = esp_timer_get_time();   // restart the schedule from now, no backlog
      status("stream started");
      break;
    case 'i':
      printInfo();
      break;
    case 'h':
      printHelp();
      break;
    case '\0':
      break;                                 // empty line: ignore
    default: {
      char b[48];
      snprintf(b, sizeof(b), "unknown command '%c' (h for help)", cmd[0]);
      status(b);
      break;
    }
  }
}

// Collect incoming characters into a line; run the command when the newline arrives.
static void readCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;                 // accept both LF and CRLF line endings
    if (c == '\n') {
      cmdBuf[cmdLen] = '\0';
      handleCommand(cmdBuf);
      cmdLen = 0;
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;                  // extra characters beyond the buffer are dropped
    }
  }
}

// Write one sample line without ever blocking. If the host stops reading, the TX buffer
// fills; skipping a sample (and counting it) is better than stalling the loop, because a
// stall would also delay command handling and the sample schedule.
static void sendSample(int64_t tUs, int64_t count) {
  char line[40];
  int n = snprintf(line, sizeof(line), "%lld,%lld\n", (long long)tUs, (long long)count);
  if (Serial.availableForWrite() >= n) {
    Serial.write((const uint8_t *)line, n);
    samplesSent++;
  } else {
    droppedLines++;
  }
}

// ---------------- Arduino entry points ----------------

void setup() {
  Serial.begin(SERIAL_BAUD);

  // External 4.7 kOhm pull-ups are fitted, so the S3's internal pulls stay off.
  // Older library versions spell this: ESP32Encoder::useInternalWeakPullResistors = NONE;
  ESP32Encoder::useInternalWeakPullResistors = puType::none;

  // Full quadrature: every rising and falling edge of A and B is counted,
  // 4 x 600 = 2400 counts per revolution. Swap the pins to flip the count direction.
  encoder.attachFullQuad(PIN_ENC_A, PIN_ENC_B);
  encoder.setFilter(GLITCH_FILTER);
  encoder.clearCount();

  delay(200);                                // give the host time to open the port
  status("encoder_esp32s3 v1.0 ready");
  printInfo();
  nextSampleUs = esp_timer_get_time();
}

void loop() {
  readCommands();
  if (!streaming) return;

  if (esp_timer_get_time() < nextSampleUs) return;   // not time for the next sample yet

  // Read the timestamp and the count back to back so the timestamp describes this count.
  int64_t tUs = esp_timer_get_time();
  int64_t count = encoder.getCount();
  sendSample(tUs, count);

  // Fixed-rate schedule: advance by exactly one period so the average stays at 500 Hz
  // even when one iteration runs late. If the loop falls far behind (e.g. during a long
  // status print), skip ahead instead of sending a burst of catch-up samples.
  nextSampleUs += SAMPLE_PERIOD_US;
  if (tUs - nextSampleUs > 10 * SAMPLE_PERIOD_US) {
    nextSampleUs = tUs + SAMPLE_PERIOD_US;
    resyncs++;
  }
}
