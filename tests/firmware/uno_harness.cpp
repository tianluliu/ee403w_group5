#include <cassert>
#include <cstdio>
#include <iostream>
#include <string>

#include "../../firmware/rover_uno/rover_uno.ino"

static void checkEncoders() {
  assert(PCMSK0 == 0x11 && PCMSK2 == 0x0c && PCICR == 0x05);
  // Left 00 -> 01 -> 11 -> 10 -> 00, right in reverse.
  PINB = _BV(0);
  PCINT0_vect();
  PIND = _BV(2) | _BV(3);
  PCINT2_vect();
  PINB = _BV(4);
  PCINT0_vect();
  PIND = 0;
  PCINT2_vect();
  PINB = 0;
  PCINT0_vect();
  assert(leftCount == 4 && rightCount == UINT32_MAX - 3);
  PCINT0_vect();  // unchanged sample
  assert(leftCount == 4 && rightCount == UINT32_MAX - 3);
  PINB = _BV(0);
  PIND = _BV(2);
  PCINT2_vect();  // invalid two-bit jump
  assert(leftCount == 4);
}

int main() {
  // Start near rollover so the same scenarios exercise wrapping deadlines.
  fakeMillis = UINT32_MAX - 200;
  setup();
  checkEncoders();
  assert(Serial.baud == 115200 && modes[5] == OUTPUT && modes[6] == OUTPUT);
  assert(pins[5] == 0 && pins[6] == 0 && !armed);

  std::string line;
  while (std::getline(std::cin, line)) {
    const size_t space = line.find(' ');
    fakeMillis = bootTime + static_cast<uint32_t>(std::stoul(line.substr(0, space)));
    const int capacity = std::stoi(line.substr(space + 1));
    Serial.capacity = capacity;
    const size_t data = line.find(' ', space + 1) + 1;
    for (size_t i = data; i < line.size(); i += 2) {
      Serial.input.push_back(std::stoul(line.substr(i, 2), nullptr, 16));
    }
    loop();
    while (txLength ? capacity : Serial.available()) {
      loop();
    }
    for (uint8_t byte : Serial.output) {
      std::printf("%02x", static_cast<unsigned>(byte));
    }
    Serial.output.clear();
    std::printf(" %d %d %d %d\n", pins[5], pins[6], pins[4], pins[7]);
  }
}
