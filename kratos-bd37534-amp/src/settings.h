// =============================================================================
//  kratos_bd37534_amp - settings.h
// -----------------------------------------------------------------------------
//  The adjustable parameters.  The variable names, units and EEPROM addresses
//  are the ones of v1.17, so an EEPROM written by the old firmware keeps
//  working (only the magic byte 0xA5 at address 50 is new).
//
//  Types are signed on purpose: every check for "below the minimum" must be
//  done while the value can still be negative (see README, fix #5).
// =============================================================================
#pragma once

#include <Arduino.h>

// ------------------------------------------------------ tone / volume -------
extern int8_t vol;      //  -79 .. +15 dB
extern int8_t treb;     //  -20 .. +20 dB
extern int8_t middle;   //  -20 .. +20 dB
extern int8_t bass;     //  -20 .. +20 dB

// -------------------------------------------------------------- inputs -----
extern int8_t in;       //  0 .. INPUT_COUNT-1
extern int8_t gain1;    //   0 .. +20 dB, input 0 (Bluetooth)
extern int8_t gain2;    //   0 .. +20 dB, input 1 (RCA A)
extern int8_t gain3;    //   0 .. +20 dB, input 2 (IN 1)
extern int8_t gain4;    //   0 .. +20 dB, input 3 (IN 2)
extern int8_t gain;     //  gain of the input selected right now

// ------------------------------------------------------------ loudness -----
extern int8_t lon;      //   0 .. +20 dB
extern int8_t lon_f;    //  0..3 = 250 Hz, 400 Hz, 800 Hz, closed

// ------------------------------------------------- output / subwoofer ------
extern int8_t lf;       // left  front  -79 .. +15 dB
extern int8_t rf;       // right front  -79 .. +15 dB
extern int8_t lt;       // left  rear   -79 .. +15 dB
extern int8_t rt;       // right rear   -79 .. +15 dB
extern int8_t sub;      // subwoofer    -79 .. +15 dB
extern int8_t sub_out;  // 0..3 = LPF, SPK, HED, BAN (runtime only, as in v1.17)
extern int8_t sub_f;    // 0..4 = closed, 55, 85, 120, 160 Hz
extern int8_t faza;     // 0..1 = 0 deg, 180 deg

// ----------------------------------------------------------- equalizer -----
extern int8_t bas_c;    // 0..3 = 60, 80, 100, 120 Hz
extern int8_t bas_q;    // 0..3 = 0.5, 1.0, 1.5, 2.0
extern int8_t mid_c;    // 0..3 = 0.5, 1.0, 1.5, 2.5 kHz
extern int8_t mid_q;    // 0..3 = 0.75, 1.00, 1.25, 1.50
extern int8_t treb_c;   // 0..3 = 7.5, 10.0, 12.5, 15.0 kHz
extern int8_t treb_q;   // 0..1 = 0.75, 1.25

// ------------------------------------------------------------ system ------
extern int8_t light;     // 0/1 night backlight (used when entering STANDBY)
extern int8_t wait_sec;  // 5..30 s, menu returns to the main screen
extern int8_t phone;     // 0 = speakers (relay on), 1 = headphones (relay off)
extern int8_t mute;      // 0/1 user mute (runtime only, not stored)

// ----------------------------------------------------------- interface -----
void settingsLoad();              // read EEPROM, restore defaults on a virgin chip
void settingsMarkDirty();         // a parameter changed -> schedule a save
void settingsTick(uint32_t now);  // write the EEPROM after EEPROM_SAVE_MS of silence
void settingsSaveNow();           // write immediately (entering STANDBY)
