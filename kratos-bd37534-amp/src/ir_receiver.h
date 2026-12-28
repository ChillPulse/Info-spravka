// =============================================================================
//  kratos_bd37534_amp - ir_receiver.h
// -----------------------------------------------------------------------------
//  Timer2 sampling front end for the NEC decoder (pin D3 / PD3, the IR
//  receiver of the 2017 board).  The ISR runs every 50 us - exactly the
//  sampling rate IRremote used - and forwards the measured pulse lengths to
//  NecDecoder.  No Timer2 user is left in the firmware, so there is no
//  conflict with anything else (v1.17 shared Timer2 between IRremote and
//  MsTimer2).
// =============================================================================
#pragma once

#include <Arduino.h>

// Start the 50 us sampling of the IR receiver pin.
void irBegin();

// True (and copies it) when a complete NEC frame is waiting.
// key still held -> NecDecoder::REPEAT_CODE (the IR_10 of the remote).
bool irTakeFrame(uint32_t &code);
