// =============================================================================
//  kratos_bd37534_amp - bd_audio.h
// -----------------------------------------------------------------------------
//  Thin, cached layer over the BD37534FV library.
//
//  v1.17 re-loaded all 17 registers of the audio processor on every encoder
//  click and inside menu 3 / menu 4 on every pass of loop() (~17 I2C
//  transactions, several milliseconds on a 100 kHz bus).
//  Here the already-sent value of every register is remembered and a register
//  is transmitted only when its content really changes - a single click now
//  costs one or two I2C transactions.
//
//  It also owns the two helpers of the anti-pop logic:
//    * hardware mute (BD37534FV input-gain mute bit) around relay / input
//      switching,
//    * a soft volume ramp back to the listening level.
// =============================================================================
#pragma once

#include <Arduino.h>

namespace bd {

// Copy the whole parameter set of settings.h into the audio processor.
// Registers whose value did not change are not sent (cheap to call).
void sync();

// Initialisation: mixing, setup 1 and the complete parameter set.
void begin();

// Mute bit of the input-gain register.
void setUserMute(bool on);   // user pressed MUTE
void setHwMute(bool on);     // anti-pop mute, owned by the mode/relay logic

// Volume. setVolTarget() remembers the listening level of settings.h, while
// startRamp()/rampTick() walk from (target - RAMP_START_DB) back to it.
void setVolTarget(int8_t db);
void startRamp();
bool ramping();
void rampTick(uint32_t now);
void cancelRamp();

uint16_t writeCount();   // diagnostic: I2C transactions done so far

}  // namespace bd
