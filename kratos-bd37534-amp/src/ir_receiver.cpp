// =============================================================================
//  kratos_bd37534_amp - ir_receiver.cpp
// =============================================================================
#include "ir_receiver.h"

#include <avr/interrupt.h>
#include <avr/io.h>

#include "config.h"
#include "nec_decoder.h"

// The ISR reads PORTD bit 3 directly: D3 of the 2017 board is frozen.
static_assert(cfg::PIN_IR == 3, "the NEC sampling ISR reads PD3 (pin D3)");
constexpr uint8_t kIrPortBit = _BV(PD3);
constexpr uint8_t kTimerCompare = 99;   // 100 ticks of 0.5 us = 50 us

namespace {

NecDecoder decoder;

volatile uint8_t pulseTicks = 0;     // 50 us ticks since the last edge
volatile bool lastLevel = true;      // a TSOP output idles HIGH

}  // namespace

// 16 MHz / 8 = 2 MHz, OCR2A = 99 -> one interrupt every 50 us.
ISR(TIMER2_COMPA_vect) {
  const bool level = (PIND & kIrPortBit) != 0;
  if (level == lastLevel) {
    if (pulseTicks < 255) ++pulseTicks;
    return;
  }
  const uint8_t duration = pulseTicks;
  pulseTicks = 0;
  lastLevel = level;
  // The pulse that just ended was a mark while the line is high now.
  decoder.onPulse(!level, duration);
}

void irBegin() {
  pinMode(cfg::PIN_IR, INPUT);
  lastLevel = (PIND & kIrPortBit) != 0;
  pulseTicks = 0;
  decoder.reset();

  const uint8_t sreg = SREG;
  cli();
  TCCR2A = _BV(WGM21);       // CTC mode
  TCCR2B = _BV(CS21);        // prescaler 8
  OCR2A = kTimerCompare;
  TCNT2 = 0;
  TIFR2 = _BV(OCF2A);        // clear a possibly pending flag
  TIMSK2 = _BV(OCIE2A);
  SREG = sreg;
}

bool irTakeFrame(uint32_t &code) {
  const uint8_t sreg = SREG;
  cli();
  const bool available = decoder.takeFrame(code);
  SREG = sreg;
  return available;
}
