#pragma once
#include <Arduino.h>

class BumperSensor {
public:
  static constexpr uint8_t PIN = 10;  // D10 = PB4 = PCINT4

  explicit BumperSensor(uint16_t debounceMs = 30);

  // Pin, pull-up and PCINT4 setup. Call once in setup().
  void begin();

  // True once per accepted bump (clears the event). Call from loop().
  bool consumeTrigger();

  // Live contact state from the pin: true = bumper pressed (D10 LOW).
  bool isPressed() const;

  // Accepted bumps since boot (wraps at 65535). For sensitivity tests.
  uint16_t triggerCount() const;

  // Called only by the PCINT0 ISR.
  static void onPinChangeIsr();

private:
  void handlePinChange();

  static BumperSensor *instance_;

  const uint16_t debounceMs_;
  volatile bool triggered_;
  volatile uint16_t count_;
  volatile uint8_t lastLevel_;        // PB4 bit as last seen by the ISR
  volatile unsigned long lastEdgeMs_; // time of the last edge (any direction)
};
