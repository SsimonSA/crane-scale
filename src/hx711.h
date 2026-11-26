// Minimal non-blocking HX711 driver: channel A, gain 128.
#pragma once
#include <Arduino.h>

class Hx711 {
 public:
  void begin(int pinDout, int pinSck) {
    _dout = pinDout;
    _sck = pinSck;
    pinMode(_dout, INPUT);
    pinMode(_sck, OUTPUT);
    digitalWrite(_sck, LOW);  // SCK low = powered up
  }

  // True when a conversion is waiting (DOUT low).
  bool ready() const { return digitalRead(_dout) == LOW; }

  // Clock out one 24-bit sample. Call only when ready(). Takes about 60 us.
  // Interrupts are masked so SCK can never sit high long enough (60 us) to
  // put the chip into power-down mid-read.
  int32_t read() {
    uint32_t v = 0;
    portENTER_CRITICAL(&_mux);
    for (int i = 0; i < 24; i++) {
      digitalWrite(_sck, HIGH);
      delayMicroseconds(1);
      v = (v << 1) | (uint32_t)digitalRead(_dout);
      digitalWrite(_sck, LOW);
      delayMicroseconds(1);
    }
    // 25th pulse: next conversion is channel A, gain 128.
    digitalWrite(_sck, HIGH);
    delayMicroseconds(1);
    digitalWrite(_sck, LOW);
    portEXIT_CRITICAL(&_mux);
    if (v & 0x800000) v |= 0xFF000000;  // sign-extend 24 -> 32 bits
    return (int32_t)v;
  }

  // SCK high for more than 60 us powers the chip (and bridge excitation) down.
  void powerDown() { digitalWrite(_sck, HIGH); }
  void powerUp() { digitalWrite(_sck, LOW); }

 private:
  int _dout = -1;
  int _sck = -1;
  portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;
};
