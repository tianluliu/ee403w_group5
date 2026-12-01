#pragma once
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <vector>

using std::max;
using std::min;
constexpr int LOW = 0, HIGH = 1, OUTPUT = 1, INPUT_PULLUP = 2;
constexpr int PCIF0 = 0, PCIF2 = 2, PCIE0 = 0, PCIE2 = 2;
#define _BV(bit) (1 << (bit))

static uint8_t PIND, PINB, PCMSK0, PCMSK2, PCIFR, PCICR;
static uint32_t fakeMillis;
static int pins[14], modes[14];
inline void pinMode(int pin, int mode) { modes[pin] = mode; }
inline void digitalWrite(int pin, int value) { pins[pin] = value; }
inline void analogWrite(int pin, int value) { pins[pin] = value; }
inline void noInterrupts() {}
inline void interrupts() {}
inline uint32_t millis() { return fakeMillis; }

static struct FakeSerial {
  uint32_t baud = 0;
  int capacity = 63;
  std::deque<uint8_t> input;
  std::vector<uint8_t> output;

  void begin(uint32_t rate) { baud = rate; }
  int availableForWrite() { return capacity; }
  int available() { return input.size(); }
  int read() {
    int byte = input.front();
    input.pop_front();
    return byte;
  }
  size_t write(const uint8_t *bytes, size_t count) {
    output.insert(output.end(), bytes, bytes + count);
    return count;
  }
} Serial;
