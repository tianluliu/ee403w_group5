#include <Arduino.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

constexpr uint8_t LEFT_PWM = 5;
constexpr uint8_t LEFT_DIR = 4;
constexpr uint8_t RIGHT_PWM = 6;
constexpr uint8_t RIGHT_DIR = 7;
constexpr uint8_t LEFT_A = 2;
constexpr uint8_t RIGHT_A = 3;
constexpr uint8_t LEFT_B = 8;
constexpr uint8_t RIGHT_B = 12;
constexpr uint32_t BAUD = 115200;
constexpr int16_t MAX_DUTY = 500;
constexpr uint16_t LINK_TIMEOUT_MS = 500;
constexpr uint16_t MAX_TTL_MS = 1000;
constexpr uint8_t MAX_FRAME = 64;

static char rx[MAX_FRAME];
static char tx[MAX_FRAME + 1];
static uint8_t rxLength, txLength;
static bool armed, linkFault;
static int16_t leftDuty, rightDuty;
static uint16_t commandTtl;
static uint32_t bootTime, linkTime, commandTime;

// Store modulo-2^32 bits to avoid signed overflow in the ISR. ENC reports signed values.
static volatile uint32_t leftCount, rightCount;
static uint8_t leftPhase, rightPhase;

static uint8_t phase(uint8_t portD, uint8_t portB, uint8_t a, uint8_t b) {
  return (((portD >> a) & 1) << 1) | ((portB >> b) & 1);
}

static void sampleEncoders() {
  static const int8_t delta[] = {
      0, 1, -1, 0,
     -1, 0,  0, 1,
      1, 0,  0,-1,
      0,-1,  1, 0,
  };
  const uint8_t d = PIND;
  const uint8_t b = PINB;
  const uint8_t left = phase(d, b, LEFT_A, LEFT_B - 8);
  const uint8_t right = phase(d, b, RIGHT_A, RIGHT_B - 8);
  leftCount += delta[(leftPhase << 2) | left];
  rightCount += delta[(rightPhase << 2) | right];
  leftPhase = left;
  rightPhase = right;
}

// Both channels of each encoder use CHANGE via the two pin-change groups.
ISR(PCINT2_vect) { sampleEncoders(); }
ISR(PCINT0_vect) { sampleEncoders(); }

static void setMotor(uint8_t pwm, uint8_t dir, int16_t duty, int16_t previous) {
  if (duty == previous) {
    return;
  }
  if (duty == 0) {
    analogWrite(pwm, 0);
    return;
  }
  if ((duty < 0) != (previous < 0)) {
    analogWrite(pwm, 0);
  }
  digitalWrite(dir, duty < 0 ? HIGH : LOW);
  // D5/D6 use Timer0 fast PWM (OCR + 1 high ticks per 256). The core
  // treats analogWrite(0) as steady LOW, including sub-resolution duties.
  const int highTicks = static_cast<uint32_t>(abs(duty)) * 256 / 1000;
  analogWrite(pwm, max(0, highTicks - 1));
}

static void setOutputs(int16_t left, int16_t right) {
  setMotor(LEFT_PWM, LEFT_DIR, left, leftDuty);
  setMotor(RIGHT_PWM, RIGHT_DIR, right, rightDuty);
  leftDuty = left;
  rightDuty = right;
}

static void stopOutputs() {
  setOutputs(0, 0);
  commandTtl = 0;
}

static void checkDeadlines(uint32_t now) {
  if (!armed) {
    return;
  }
  if (now - linkTime >= LINK_TIMEOUT_MS) {
    stopOutputs();
    armed = false;
    linkFault = true;
  } else if (commandTtl && now - commandTime >= commandTtl) {
    stopOutputs();
  }
}

static void reply(const char *format, ...) {
  va_list args;
  va_start(args, format);
  int length = vsnprintf(tx + 1, sizeof(tx) - 1, format, args);
  va_end(args);
  if (length < 0 || length > MAX_FRAME - 5) {
    return;
  }
  uint8_t checksum = 0;
  for (int i = 1; i <= length; ++i) {
    checksum ^= tx[i];
  }
  const char hex[] = "0123456789ABCDEF";
  tx[0] = '$';
  tx[length + 1] = '*';
  tx[length + 2] = hex[checksum >> 4];
  tx[length + 3] = hex[checksum & 15];
  tx[length + 4] = '\n';
  txLength = length + 5;
}

static const char *state() {
  return armed ? "ARMED" : "DISARMED";
}

static void reject(unsigned seq, const char *reason, bool drive) {
  if (drive && armed) {
    stopOutputs();
  }
  reply("NAK,%u,%s", seq, reason);
}

static bool number(const char *token, bool allowNegative, long &value) {
  if (!token) {
    return false;
  }
  const bool negative = allowNegative && *token == '-';
  token += negative;
  uint8_t digits = 0;
  value = 0;
  for (; *token; ++token) {
    if (*token < '0' || *token > '9' || ++digits > 5) {
      return false;
    }
    value = value * 10 + (*token - '0');
  }
  if (negative) {
    value = -value;
  }
  return digits != 0;
}

static long signedCount(uint32_t bits) {
  // Explicit two's-complement conversion, including INT32_MIN.
  return bits <= INT32_MAX ? static_cast<long>(bits)
                           : -1L - static_cast<long>(UINT32_MAX - bits);
}

static void handleFrame(uint32_t now) {
  char *cmd = strtok(rx + 1, ",");
  long parsedSeq;
  const bool validSeq = number(strtok(nullptr, ","), false, parsedSeq) &&
                        parsedSeq <= 65535;
  const unsigned seq = validSeq ? parsedSeq : 0;
  char *arg = strtok(nullptr, ",");
  const bool drive = strcmp(cmd, "DRV") == 0;
  const bool hello = strcmp(cmd, "HELLO") == 0;
  const bool arm = strcmp(cmd, "ARM") == 0;
  const bool disarm = strcmp(cmd, "DISARM") == 0;
  const bool stop = strcmp(cmd, "STOP") == 0;
  const bool enc = strcmp(cmd, "ENC") == 0;
  const bool stat = strcmp(cmd, "STAT") == 0;

  if (!(drive || hello || arm || disarm || stop || stat || enc || strcmp(cmd, "PING") == 0)) {
    return reject(seq, "UNKNOWN_CMD", false);
  }
  if (!validSeq || (!drive && arg)) {
    return reject(seq, "BAD_ARGS", drive);
  }

  if (drive) {
    long left, right, ttl;
    if (!number(arg, true, left) || !number(strtok(nullptr, ","), true, right) ||
        !number(strtok(nullptr, ","), true, ttl) || strtok(nullptr, ",")) {
      return reject(seq, "BAD_ARGS", true);
    }
    if (!armed) {
      return reject(seq, "NOT_ARMED", false);
    }
    if (left < -MAX_DUTY || left > MAX_DUTY || right < -MAX_DUTY || right > MAX_DUTY) {
      return reject(seq, "RANGE", true);
    }
    if (ttl < 1 || ttl > MAX_TTL_MS) {
      return reject(seq, "TTL", true);
    }
    setOutputs(left, right);
    commandTime = now;
    commandTtl = ttl;
  } else if (hello) {
    return reply("HELLO,%u,1,uno-1.1,03,%s", seq, state());
  } else if (enc) {
    uint32_t left, right, sample;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      left = leftCount;
      right = rightCount;
      sample = millis() - bootTime;
    }
    return reply("ENC,%u,%ld,%ld,%lu,%s", seq, signedCount(left), signedCount(right),
                 static_cast<unsigned long>(sample), state());
  } else if (stat) {
    const unsigned remaining = commandTtl ? commandTtl - (now - commandTime) : 0;
    return reply("STAT,%u,%s,%d,%d,%u,%s,%lu", seq, state(), leftDuty, rightDuty,
                 remaining, linkFault ? "LINK_TIMEOUT" : "NONE",
                 static_cast<unsigned long>(now - bootTime));
  } else if (arm || disarm || stop) {
    stopOutputs();
    if (arm) {
      linkFault = false;
      armed = true;
    } else if (disarm) {
      armed = false;
    }
  }
  reply("ACK,%u,%s", seq, state());
}

static int8_t hexDigit(char c) {
  if (c >= '0' && c <= '9') {
    return c - '0';
  }
  return c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

static bool validateFrame(uint8_t length) {
  if (length && rx[length - 1] == '\r') {
    --length;
  }
  if (length < 5 || rx[length - 3] != '*') {
    return false;
  }
  const uint8_t star = length - 3;
  const int8_t hi = hexDigit(rx[star + 1]);
  const int8_t lo = hexDigit(rx[star + 2]);
  if (hi < 0 || lo < 0) {
    return false;
  }
  uint8_t checksum = 0;
  bool empty = true;
  for (uint8_t i = 1; i < star; ++i) {
    const uint8_t byte = rx[i];
    if (byte <= ' ' || byte >= 127 || byte == '*' || byte == '$' ||
        (byte == ',' && empty)) {
      return false;
    }
    empty = byte == ',';
    checksum ^= byte;
  }
  rx[star] = '\0';
  return !empty && checksum == ((hi << 4) | lo);
}

static void receiveByte(uint8_t byte) {
  if (byte == '$') {
    if (rxLength) {
      reject(0, "BAD_FRAME", false);
    }
    rx[0] = '$';
    rxLength = 1;
  } else if (rxLength && byte == '\n') {
    const uint8_t length = rxLength;
    rxLength = 0;
    if (!validateFrame(length)) {
      return reject(0, "BAD_FRAME", false);
    }
    const uint32_t now = millis();
    checkDeadlines(now);
    linkTime = now;
    handleFrame(now);
  } else if (rxLength == MAX_FRAME - 1) {
    rxLength = 0;
    reject(0, "BAD_FRAME", false);
  } else if (rxLength) {
    rx[rxLength++] = byte;
  }
}

void setup() {
  digitalWrite(LEFT_PWM, LOW);
  digitalWrite(RIGHT_PWM, LOW);
  pinMode(LEFT_PWM, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);
  digitalWrite(LEFT_DIR, LOW);
  digitalWrite(RIGHT_DIR, LOW);
  pinMode(LEFT_DIR, OUTPUT);
  pinMode(RIGHT_DIR, OUTPUT);

  pinMode(LEFT_A, INPUT_PULLUP);
  pinMode(LEFT_B, INPUT_PULLUP);
  pinMode(RIGHT_A, INPUT_PULLUP);
  pinMode(RIGHT_B, INPUT_PULLUP);
  noInterrupts();
  PCMSK0 = _BV(LEFT_B - 8) | _BV(RIGHT_B - 8);
  PCMSK2 = _BV(LEFT_A) | _BV(RIGHT_A);
  PCIFR = _BV(PCIF0) | _BV(PCIF2);
  const uint8_t d = PIND;
  const uint8_t b = PINB;
  leftPhase = phase(d, b, LEFT_A, LEFT_B - 8);
  rightPhase = phase(d, b, RIGHT_A, RIGHT_B - 8);
  PCICR = _BV(PCIE0) | _BV(PCIE2);
  interrupts();

  Serial.begin(BAUD);
  bootTime = millis();
}

void loop() {
  checkDeadlines(millis());
  if (txLength) {
    // Stream even a full-size reply without blocking the watchdog on UART TX.
    static uint8_t sent = 0;
    const uint8_t available = Serial.availableForWrite();
    const uint8_t remaining = txLength - sent;
    const uint8_t count = min(available, remaining);
    if (count) {
      sent += Serial.write(reinterpret_cast<const uint8_t *>(tx + sent), count);
      if (sent == txLength) {
        sent = txLength = 0;
      }
    }
  } else if (Serial.available()) {
    receiveByte(Serial.read());
  }
}
