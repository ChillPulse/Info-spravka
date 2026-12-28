// =============================================================================
//  kratos_bd37534_amp - nec_decoder.cpp
//
//  NEC timing, in 50 us ticks (the tick of the Timer2 sampling ISR):
//    9.00 ms leader mark   = 180 ticks
//    4.50 ms leader space  =  90 ticks
//    2.25 ms repeat space  =  45 ticks
//    0.56 ms mark / space  =  11 ticks  (bit 0)
//    1.69 ms space         =  34 ticks  (bit 1)
//  Tolerances are ~ +/-20..25 %, the same order as IRremote uses.
// =============================================================================
#include "nec_decoder.h"

#if __cplusplus < 201703L
constexpr uint32_t NecDecoder::REPEAT_CODE;
#endif

namespace {

constexpr int kBitMark = 11;
constexpr int kBitMarkTolerance = 4;
constexpr int kSpaceZero = 11;
constexpr int kSpaceZeroTolerance = 5;
constexpr int kSpaceOne = 34;
constexpr int kSpaceOneTolerance = 9;
constexpr int kLeaderMark = 180;
constexpr int kLeaderMarkTolerance = 30;
constexpr int kLeaderSpace = 90;
constexpr int kLeaderSpaceTolerance = 16;
constexpr int kRepeatSpace = 45;
constexpr int kRepeatSpaceTolerance = 10;
constexpr uint8_t kBitsPerFrame = 32;

}  // namespace

bool NecDecoder::near(int value, int target, int tolerance) {
  return value >= (target - tolerance) && value <= (target + tolerance);
}

void NecDecoder::reset() {
  state_ = STATE_LEADER_MARK;
  bits_ = 0;
  bitCount_ = 0;
  ready_ = false;
  code_ = 0;
}

void NecDecoder::emit(uint32_t code) {
  code_ = code;
  ready_ = true;
}

void NecDecoder::onPulse(bool isMark, uint8_t ticks) {
  const int duration = ticks;

  // A leader mark always re-synchronises the parser, whatever it was doing.
  if (isMark && near(duration, kLeaderMark, kLeaderMarkTolerance)) {
    state_ = STATE_LEADER_SPACE;
    return;
  }

  switch (state_) {
    case STATE_LEADER_SPACE:
      if (isMark) {
        state_ = STATE_LEADER_MARK;
        return;
      }
      if (near(duration, kLeaderSpace, kLeaderSpaceTolerance)) {
        bits_ = 0;
        bitCount_ = 0;
        state_ = STATE_BIT_MARK;
      } else if (near(duration, kRepeatSpace, kRepeatSpaceTolerance)) {
        state_ = STATE_REPEAT_MARK;
      } else {
        state_ = STATE_LEADER_MARK;
      }
      return;

    case STATE_REPEAT_MARK:
      if (isMark && near(duration, kBitMark, kBitMarkTolerance)) {
        emit(REPEAT_CODE);
      }
      state_ = STATE_LEADER_MARK;
      return;

    case STATE_BIT_MARK:
      if (!isMark || !near(duration, kBitMark, kBitMarkTolerance)) {
        state_ = STATE_LEADER_MARK;
        return;
      }
      state_ = STATE_BIT_SPACE;
      return;

    case STATE_BIT_SPACE:
      if (isMark) {
        state_ = STATE_LEADER_MARK;
        return;
      }
      if (near(duration, kSpaceZero, kSpaceZeroTolerance)) {
        // bit 0: nothing to add, NEC sends the least significant bit first
      } else if (near(duration, kSpaceOne, kSpaceOneTolerance)) {
        bits_ |= (uint32_t)1 << bitCount_;
      } else {
        state_ = STATE_LEADER_MARK;
        return;
      }
      if (++bitCount_ >= kBitsPerFrame) {
        emit(bits_);
        state_ = STATE_LEADER_MARK;
      } else {
        state_ = STATE_BIT_MARK;
      }
      return;

    default:
      state_ = STATE_LEADER_MARK;
      return;
  }
}

bool NecDecoder::takeFrame(uint32_t &code) {
  if (!ready_) return false;
  code = code_;
  ready_ = false;
  return true;
}
