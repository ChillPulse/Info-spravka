// =============================================================================
//  kratos_bd37534_amp - nec_decoder.h
// -----------------------------------------------------------------------------
//  NEC / "IR_10" repeat frame decoder, pure logic, no Arduino dependency, so
//  it can be unit tested on a PC (see test/nec_host_test.cpp).
//
//  Why own code instead of the IRremote library of v1.17?
//    * IRremote 2.8 links a decoder for every protocol it knows: 5.7 KB of
//      flash on an ATmega328P (measured with avr-gcc 7.3.0, -Os), which
//      simply does not fit next to the rest of the firmware on a Nano.
//    * IRremote 2.x and the MsTimer2 of v1.17 both use Timer2.
//  The remote control is a plain NEC one, so the firmware decodes NEC only.
//  The IR codes themselves are unchanged (config.h, IR_1 .. IR_11).
//
//  The decoder is fed with the durations of the demodulated signal, measured
//  by the 50 us Timer2 tick of ir_receiver.cpp.
// =============================================================================
#pragma once

#include <stdint.h>

class NecDecoder {
 public:
  // NEC repeat frame ("key still held"), the IR_10 of v1.17
  static constexpr uint32_t REPEAT_CODE = 0xFFFFFFFFUL;

  void reset();

  // One completed pulse of the demodulated receiver signal.
  //   isMark - true while the 38 kHz carrier was present (TSOP output LOW)
  //   ticks  - duration of that pulse in 50 us units, saturated at 255
  void onPulse(bool isMark, uint8_t ticks);

  // True (and consumes it) when a complete frame is available.
  bool takeFrame(uint32_t &code);

 private:
  enum State : uint8_t {
    STATE_LEADER_MARK = 0,  // waiting for the 9 ms leader mark
    STATE_LEADER_SPACE,     // 4.5 ms (data frame) or 2.25 ms (repeat frame)
    STATE_BIT_MARK,         // 560 us mark in front of every bit
    STATE_BIT_SPACE,        // 560 us = 0, 1690 us = 1
    STATE_REPEAT_MARK,      // 560 us mark that closes a repeat frame
  };

  static bool near(int value, int target, int tolerance);

  void emit(uint32_t code);

  State state_ = STATE_LEADER_MARK;
  uint32_t bits_ = 0;
  uint8_t bitCount_ = 0;
  bool ready_ = false;
  uint32_t code_ = 0;
};
