#pragma once

#include <stdint.h>

// Estimates the hours of battery left from how fast the charge drops, for boards that
// can only measure the battery voltage. The voltage is smoothed, turned into a charge
// level with a typical LiPo discharge curve, and sampled every 5 minutes over the last
// 3 hours: hours left = charge left / rate of drop over that window.
// No estimate during the first 30 minutes on battery, and none on external power.
class BatteryRuntimeEstimator {
public:
  static const int UNKNOWN = -1;

  // charge level in tenths of a percent (0..1000) for a single LiPo cell
  static uint16_t charge10(uint16_t mv) {
    static const uint16_t curve[][2] = {   // { mV, % }
      { 4200, 100 }, { 4110, 90 }, { 4020, 80 }, { 3950, 70 }, { 3870, 60 }, { 3840, 50 },
      { 3800, 40 },  { 3770, 30 }, { 3730, 20 }, { 3690, 10 }, { 3610, 5 },  { 3270, 0 },
    };
    const uint8_t n = sizeof(curve) / sizeof(curve[0]);
    if (mv >= curve[0][0]) return 1000;
    if (mv <= curve[n - 1][0]) return 0;
    for (uint8_t i = 1; i < n; i++) {
      if (mv >= curve[i][0]) {   // between curve[i] and curve[i - 1]
        const uint32_t dv = curve[i - 1][0] - curve[i][0];
        const uint32_t dp = (curve[i - 1][1] - curve[i][1]) * 10;
        return curve[i][1] * 10 + (uint16_t)(((uint32_t)(mv - curve[i][0]) * dp) / dv);
      }
    }
    return 0;
  }

  void reset() {
    _count = 0;
    _ema16 = 0;
  }

  // Call every few seconds with the battery voltage and whether external power is on.
  void update(uint16_t mv, bool externalPower, unsigned long now) {
    if (externalPower || mv == 0) {
      reset();
      return;
    }
    // exponential average over ~16 readings: radio TX makes the voltage dip
    _ema16 = (_ema16 == 0) ? (uint32_t)mv * 16 : _ema16 - _ema16 / 16 + mv;
    if (_count == 0 || (uint32_t)(now - _lastSample) >= SAMPLE_MS) {
      push(charge10((uint16_t)(_ema16 / 16)));
      _lastSample = now;
    }
  }

  // Hours of battery left, or UNKNOWN until the battery has been watched long enough.
  int hoursLeft() const {
    if (_count < 2) return UNKNOWN;
    const uint32_t span_min = (uint32_t)(_count - 1) * (SAMPLE_MS / 60000UL);
    if (span_min < MIN_SPAN_MIN) return UNKNOWN;
    const uint16_t oldest = _charge[(_head + SLOTS - _count) % SLOTS];
    const uint16_t newest = _charge[(_head + SLOTS - 1) % SLOTS];
    if (newest == 0) return 0;
    if (oldest <= newest) return MAX_HOURS;   // no measurable drop
    const uint32_t hours = ((uint32_t)newest * span_min) / ((uint32_t)(oldest - newest) * 60UL);
    return hours > MAX_HOURS ? MAX_HOURS : (int)hours;
  }

  static const int MAX_HOURS = 999;

private:
  static const uint8_t SLOTS = 37;                 // 3 hours of 5 minute samples
  static const uint32_t SAMPLE_MS = 300000UL;
  static const uint32_t MIN_SPAN_MIN = 30;

  uint16_t _charge[SLOTS];
  uint8_t _head = 0;
  uint8_t _count = 0;
  uint32_t _ema16 = 0;
  unsigned long _lastSample = 0;

  void push(uint16_t charge) {
    _charge[_head] = charge;
    _head = (_head + 1) % SLOTS;
    if (_count < SLOTS) _count++;
  }
};
