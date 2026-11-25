#include "BumperSensor.h"
#include <avr/interrupt.h>
#include <util/atomic.h>

BumperSensor *BumperSensor::instance_ = nullptr;

BumperSensor::BumperSensor(uint16_t debounceMs)
  : debounceMs_(debounceMs), triggered_(false), count_(0), lastLevel_(_BV(PINB4)), lastEdgeMs_(0) {}

void BumperSensor::begin() {
  pinMode(PIN, INPUT_PULLUP);
  delayMicroseconds(50);  // let the pull-up settle before taking the first level

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    instance_ = this;
    lastLevel_ = PINB & _BV(PINB4);
    lastEdgeMs_ = millis();
    triggered_ = false;
    PCMSK0 |= _BV(PCINT4);  // only PB4 in this group
    PCIFR = _BV(PCIF0);     // drop any change seen before now (write 1 to clear)
    PCICR |= _BV(PCIE0);    // enable pin change group 0
  }
}

bool BumperSensor::consumeTrigger() {
  bool t;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    t = triggered_;
    triggered_ = false;
  }
  return t;
}

bool BumperSensor::isPressed() const {
  return (PINB & _BV(PINB4)) == 0;
}

uint16_t BumperSensor::triggerCount() const {
  uint16_t c;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { c = count_; }
  return c;
}

void BumperSensor::handlePinChange() {
  uint8_t level = PINB & _BV(PINB4);
  if (level == lastLevel_) return;  // another pin of the group, or a bounce already settled
  lastLevel_ = level;

  unsigned long now = millis();
  bool quiet = (now - lastEdgeMs_) >= debounceMs_;
  lastEdgeMs_ = now;

  if (level == 0 && quiet) {
    triggered_ = true;
    count_++;
  }
}

void BumperSensor::onPinChangeIsr() {
  if (instance_) instance_->handlePinChange();
}

ISR(PCINT0_vect) {
  BumperSensor::onPinChangeIsr();
}
