#include <Arduino.h>
#include <ctype.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

constexpr int STEP_PIN = 25;
constexpr int DIR_PIN = 26;
constexpr uint32_t PULSE_US = 10;
constexpr uint32_t REPORT_MS = 1000;
constexpr long MAX_RATE = 50000;

long requested = 0;
long sent = 0;
long rate = 0;
int direction = 1;
uint32_t periodUs = 0;
uint32_t lastPulseUs = 0;
uint32_t lastReportMs = 0;
bool moving = false;
char line[64];
size_t length = 0;
bool lineTooLong = false;

void report(const char *state) {
  Serial.printf("%s %c: %ld/%ld pulses sent, %ld remaining, target %ld pulses/s\n",
                state, direction > 0 ? '+' : '-', sent, requested,
                requested - sent, rate);
}

void updateMotor() {
  if (!moving) return;

  uint32_t now = micros();
  if (now - lastPulseUs >= periodUs) {
    lastPulseUs = now;
    digitalWrite(STEP_PIN, HIGH);  // Turns the low-side MOSFET on.
    delayMicroseconds(PULSE_US);
    digitalWrite(STEP_PIN, LOW);
    if (++sent == requested) {
      moving = false;
      report("DONE");
    }
  }

  if (moving && millis() - lastReportMs >= REPORT_MS) {
    lastReportMs = millis();
    report("MOVING");
  }
}

void handleCommand(char *command) {
  while (isspace((unsigned char)*command)) ++command;
  char *end = command + strlen(command);
  while (end > command && isspace((unsigned char)end[-1])) --end;
  *end = '\0';
  if (!*command) return;

  if (strcasecmp(command, "STOP") == 0) {
    moving = false;
    report("STOPPED");
    return;
  }
  if (strcmp(command, "?") == 0) {
    report(moving ? "MOVING" : "IDLE");
    return;
  }
  if (toupper((unsigned char)*command) != 'M' ||
      !isspace((unsigned char)command[1])) {
    Serial.println("Use M <signed pulses> <pulses/s>, STOP, or ?");
    return;
  }
  if (moving) {
    Serial.println("BUSY. Send STOP before starting another move.");
    return;
  }

  const char *args = command + 1;
  char *afterCount;
  errno = 0;
  long count = strtol(args, &afterCount, 10);
  if (errno || afterCount == args || !isspace((unsigned char)*afterCount) ||
      count == 0 || count < -1000000000L || count > 1000000000L) {
    Serial.println("Invalid pulse count.");
    return;
  }
  errno = 0;
  long newRate = strtol(afterCount, &end, 10);
  if (errno || *end || newRate < 1 || newRate > MAX_RATE) {
    Serial.printf("Rate must be 1 to %ld pulses/s.\n", MAX_RATE);
    return;
  }

  direction = count > 0 ? 1 : -1;
  digitalWrite(DIR_PIN, direction > 0 ? HIGH : LOW);
  requested = labs(count);
  sent = 0;
  rate = newRate;
  periodUs = (1000000UL + rate - 1) / rate;
  report("START");
  lastPulseUs = micros();  // The first pulse follows at least one full period later.
  lastReportMs = millis();
  moving = true;
}

void readSerial() {
  for (int i = 0; i < 32 && Serial.available(); ++i) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineTooLong) {
        Serial.println("Command too long.");
      } else {
        line[length] = '\0';
        handleCommand(line);
      }
      length = 0;
      lineTooLong = false;
    } else if (!lineTooLong) {
      if (length < sizeof(line) - 1) {
        line[length++] = c;
      } else {
        lineTooLong = true;
      }
    }
  }
}

void setup() {
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
  Serial.begin(115200);
  delay(1000);
  Serial.println("Ready. Use M <signed pulses> <pulses/s>, STOP, or ?");
}

void loop() {
  readSerial();
  updateMotor();
}
