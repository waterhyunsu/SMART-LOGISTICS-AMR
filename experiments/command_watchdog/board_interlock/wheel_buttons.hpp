// Opt-in Waffle bench trial only. SW1 is raw bit 0, SW2 bit 1.
// A gesture may span several short board reviews, never a loss of lock evidence.
// Only a *new*, still-current review can be consumed, after stable release.
#pragma once
#include <stdint.h>

class WheelButtons {
  enum class State { initial, low, ready, down, released };
  State state = State::initial;
  uint32_t last = 0, since = 0, last_high = 0;
  bool low_seen = false;
public:
  void reset() { state = State::initial; low_seen = false; }

  // Every guard read can invalidate a gesture. Only poll may finish it.
  void observe(uint8_t raw) {
    if (raw > 1 || (raw && (state == State::low || state == State::released || low_seen)))
      reset();
    else if (!raw && state == State::down) low_seen = true;
  }

  bool sample(uint32_t now, uint8_t raw, uint32_t last_read, uint32_t review_started) {
    observe(raw);
    if (raw > 1 || (state != State::initial && now - last > 40)) {
      reset();
      return false;
    }
    last = now;
    switch (state) {
    case State::initial:
      if (!raw) { since = now; state = State::low; }
      break;
    case State::low:
      if (raw) reset();
      else if (now - since >= 40) state = State::ready;
      break;
    case State::ready:
      if (raw) { last_high = since = now; state = State::down; }
      break;
    case State::down:
      if (now - since > 1500) reset();
      else if (raw) last_high = now;
      else {
        if (last_high - since < 200) reset();
        else { since = now; state = State::released; }
      }
      break;
    case State::released:
      if (raw || now - since > 300) reset();
      else if (now - since >= 250 && now != review_started &&
               now - last_read < now - since && now - review_started < now - since) {
        reset();
        return true;
      }
      break;
    }
    return false;
  }
};
