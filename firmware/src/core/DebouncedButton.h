//
// DebouncedButton — asymmetric debounce for an active-LOW push button that is
// polled from a board's NavigationImpl::update().
//
// Why asymmetric: the old symmetric filter needed the pin to sit still for
// 150 ms before a level counted, so a quick tap (typically 40–120 ms) never
// became "pressed" and was dropped (lshaf/unigeek#128). Contact bounce only
// matters for the *release*, so:
//
//   press   → reported once the pin has read LOW for NAV_BTN_PRESS_MS
//             (default 0 = the first LOW sample; a pulled-up button line does
//             not go LOW on its own).
//   release → reported only after the pin has read HIGH continuously for
//             NAV_BTN_RELEASE_MS. Bounce blips during that window restart it,
//             so one physical press is always exactly one event.
//
// Both thresholds can be overridden per env in build_flags, e.g.
//   -DNAV_BTN_RELEASE_MS=25
//
// ── Measuring ─────────────────────────────────────────────────────────────
// Build with -DNAV_TIMING_LOG and open `pio device monitor`. Every press then
// prints the real, interrupt-timed signal of the switch:
//
//   [BTN] SELECT hold=78.4ms pressBounce=0.9ms releaseBounce=3.2ms edges=6 pollGap=12ms
//         worst: pressBounce=1.4ms releaseBounce=4.1ms shortestHold=41.0ms maxPollGap=19ms
//
//   hold           time the contact was solidly closed
//   pressBounce    chatter before the contact settled closed
//   releaseBounce  chatter after the contact opened
//   pollGap        longest gap between two update() calls during the press
//
// Pick NAV_BTN_RELEASE_MS a bit above the worst releaseBounce. A tap is only
// lost if it is shorter than pollGap, which the debounce cannot fix.
// The probe uses a CHANGE interrupt on the pin; light sleep's GPIO wake
// config clears it, so after a sleep/wake cycle reboot to measure again.
// Debug aid only: leave the flag off in release builds.
//

#pragma once

#include <Arduino.h>

#ifndef NAV_BTN_PRESS_MS
#define NAV_BTN_PRESS_MS   0
#endif
#ifndef NAV_BTN_RELEASE_MS
#define NAV_BTN_RELEASE_MS 30
#endif

class DebouncedButton
{
public:
  void begin(uint8_t pin, const char* name = "BTN") {
    _pin  = pin;
    _name = name;
    pinMode(pin, INPUT_PULLUP);
#ifdef NAV_TIMING_LOG
    attachInterruptArg(digitalPinToInterrupt(pin), _isr, this, CHANGE);
#endif
  }

  // Call once per Nav::update(). Returns the debounced "held" state.
  bool update(unsigned long now) {
    bool low = (digitalRead(_pin) == LOW);

    if (low) {
      if (!_rawLow) { _rawLow = true; _lowSince = now; }
      if (!_pressed && now - _lowSince >= NAV_BTN_PRESS_MS) {
        _pressed = true;
#ifdef NAV_TIMING_LOG
        _maxPollGap = 0;
#endif
      }
    } else {
      if (_rawLow) { _rawLow = false; _highSince = now; }
      if (_pressed && now - _highSince >= NAV_BTN_RELEASE_MS) {
        _pressed = false;
#ifdef NAV_TIMING_LOG
        _report();
#endif
      }
    }

#ifdef NAV_TIMING_LOG
    if (_lastPoll && _pressed) {
      unsigned long gap = now - _lastPoll;
      if (gap > _maxPollGap) _maxPollGap = gap;
    }
    _lastPoll = now;
#endif
    return _pressed;
  }

  bool pressed() const { return _pressed; }

private:
  uint8_t       _pin       = 0;
  const char*   _name      = "BTN";
  bool          _rawLow    = false;
  bool          _pressed   = false;
  unsigned long _lowSince  = 0;
  unsigned long _highSince = 0;

#ifdef NAV_TIMING_LOG
  static constexpr uint8_t kMaxEdges = 64;

  // Written by the ISR, read in _report() under _mux.
  volatile uint32_t _edgeUs[kMaxEdges] = {};
  volatile uint8_t  _edgeLvl[kMaxEdges] = {};
  volatile uint8_t  _edgeCount = 0;
  volatile bool     _overflow  = false;
  portMUX_TYPE      _mux = portMUX_INITIALIZER_UNLOCKED;

  unsigned long _lastPoll   = 0;
  unsigned long _maxPollGap = 0;

  // Worst case seen since boot.
  uint32_t      _worstPressUs   = 0;
  uint32_t      _worstReleaseUs = 0;
  uint32_t      _shortestHoldUs = UINT32_MAX;
  unsigned long _worstPollGap   = 0;

  // Defined out of line in DebouncedButton.cpp: an IRAM_ATTR function that
  // is inline (in-class) fails to link on Xtensa ("literal placed after use").
  static void IRAM_ATTR _isr(void* arg);

  void _report() {
    uint32_t us[kMaxEdges];
    uint8_t  lv[kMaxEdges];
    uint8_t  n;
    bool     ovf;
    portENTER_CRITICAL(&_mux);
    n   = _edgeCount;
    ovf = _overflow;
    for (uint8_t i = 0; i < n; i++) { us[i] = _edgeUs[i]; lv[i] = _edgeLvl[i]; }
    _edgeCount = 0;
    _overflow  = false;
    portEXIT_CRITICAL(&_mux);

    if (n < 2) {
      Serial.printf("[BTN] %s press seen by polling only (edges=%u)\n", _name, n);
      return;
    }

    // The longest LOW stretch between two edges is the real contact closure;
    // everything before it is press bounce, everything after release bounce.
    uint32_t holdUs = 0, holdStart = us[0], holdEnd = us[n - 1];
    for (uint8_t i = 0; i + 1 < n; i++) {
      if (lv[i] != 0) continue;
      uint32_t d = us[i + 1] - us[i];
      if (d > holdUs) { holdUs = d; holdStart = us[i]; holdEnd = us[i + 1]; }
    }
    uint32_t pressUs   = holdStart - us[0];
    uint32_t releaseUs = us[n - 1] - holdEnd;

    if (pressUs   > _worstPressUs)   _worstPressUs   = pressUs;
    if (releaseUs > _worstReleaseUs) _worstReleaseUs = releaseUs;
    if (holdUs && holdUs < _shortestHoldUs) _shortestHoldUs = holdUs;
    if (_maxPollGap > _worstPollGap) _worstPollGap = _maxPollGap;

    Serial.printf("[BTN] %s hold=%.1fms pressBounce=%.1fms releaseBounce=%.1fms edges=%u%s pollGap=%lums\n",
                  _name, holdUs / 1000.0f, pressUs / 1000.0f, releaseUs / 1000.0f,
                  n, ovf ? "+" : "", _maxPollGap);
    Serial.printf("      worst: pressBounce=%.1fms releaseBounce=%.1fms shortestHold=%.1fms maxPollGap=%lums\n",
                  _worstPressUs / 1000.0f, _worstReleaseUs / 1000.0f,
                  _shortestHoldUs == UINT32_MAX ? 0.0f : _shortestHoldUs / 1000.0f,
                  _worstPollGap);
  }
#endif
};
