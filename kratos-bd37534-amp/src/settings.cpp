// =============================================================================
//  kratos_bd37534_amp - settings.cpp
// -----------------------------------------------------------------------------
//  EEPROM layout - unchanged from v1.17 for the addresses 0..28:
//
//    addr  content          stored as            range        default
//    ----  ---------------  -------------------  -----------  -------
//     0    volume           vol   + 79           0  .. 94      39  (-40 dB)
//     1    treble           treb  + 20           0  .. 40      20  ( 0 dB)
//     2    middle           middle+ 20           0  .. 40      20  ( 0 dB)
//     3    bass             bass  + 20           0  .. 40      20  ( 0 dB)
//     4    input            in                    0  ..  3       0
//     5    gain, input 0    gain1                 0  .. 20       0
//     6    gain, input 1    gain2                 0  .. 20       0
//     7    gain, input 2    gain3                 0  .. 20       0
//     8    gain, input 3    gain4                 0  .. 20       0
//     9    loudness gain    lon                   0  .. 20       0
//    10    loudness centre  lon_f                 0  ..  3       0
//    11    right front      rf    + 79           0  .. 94      79  ( 0 dB)
//    12    left  front      lf    + 79           0  .. 94      79  ( 0 dB)
//    13    right rear       rt    + 79           0  .. 94      79  ( 0 dB)
//    14    left  rear       lt    + 79           0  .. 94      79  ( 0 dB)
//    15    subwoofer        sub   + 79           0  .. 94      79  ( 0 dB)
//    16    treble centre    treb_c                0  ..  3       0
//    17    middle centre    mid_c                 0  ..  3       0
//    18    bass centre      bas_c                 0  ..  3       0
//    19    subwoofer LPF    sub_f                 0  ..  4       0
//    20    treble Q         treb_q                0  ..  1       0
//    21    middle Q         mid_q                 0  ..  3       0
//    22    bass Q           bas_q                 0  ..  3       0
//    23    LPF phase        faza                  0  ..  1       0
//    24    night backlight  light                 0  ..  1       0
//    25    menu timeout     wait_sec              5  .. 30      10
//    26    (never used, was never written by v1.17 either)
//    27    headphones       phone                 0  ..  1       0
//    28    input gain again gain                  0  .. 20       0
//    50    magic byte       0xA5                  -             -
//
//  Values are clamped while loading, so a corrupted cell can not produce an
//  out of range parameter (and never a negative value inside a uint8_t).
// =============================================================================
#include "settings.h"

#include <EEPROM.h>

#include "config.h"

int8_t vol = -40;
int8_t treb = 0;
int8_t middle = 0;
int8_t bass = 0;

int8_t in = 0;
int8_t gain1 = 0;
int8_t gain2 = 0;
int8_t gain3 = 0;
int8_t gain4 = 0;
int8_t gain = 0;

int8_t lon = 0;
int8_t lon_f = 0;

int8_t lf = 0;
int8_t rf = 0;
int8_t lt = 0;
int8_t rt = 0;
int8_t sub = 0;
int8_t sub_out = 0;
int8_t sub_f = 0;
int8_t faza = 0;

int8_t bas_c = 0;
int8_t bas_q = 0;
int8_t mid_c = 0;
int8_t mid_q = 0;
int8_t treb_c = 0;
int8_t treb_q = 0;

int8_t light = 0;
int8_t wait_sec = 10;
int8_t phone = 0;
int8_t mute = 0;

namespace {

bool savePending = false;
uint32_t lastChangeMs = 0;

// Read one cell, remove the offset and clamp it into its legal range.
int8_t readParam(uint8_t addr, int8_t offset, int8_t lo, int8_t hi) {
  int16_t value = (int16_t)EEPROM.read(addr) - offset;
  if (value < lo) value = lo;
  if (value > hi) value = hi;
  return (int8_t)value;
}

void writeParam(uint8_t addr, int8_t offset, int8_t value) {
  EEPROM.update(addr, (uint8_t)(value + offset));
}

void applyDefaults() {
  vol = -40;                 // safe level on a first start
  treb = 0;
  middle = 0;
  bass = 0;
  in = 0;
  gain1 = 0;
  gain2 = 0;
  gain3 = 0;
  gain4 = 0;
  gain = 0;
  lon = 0;
  lon_f = 0;
  lf = 0;
  rf = 0;
  lt = 0;
  rt = 0;
  sub = 0;
  sub_out = 0;
  sub_f = 0;
  faza = 0;
  bas_c = 0;
  bas_q = 0;
  mid_c = 0;
  mid_q = 0;
  treb_c = 0;
  treb_q = 0;
  light = 0;
  wait_sec = 10;
  phone = 0;
  mute = 0;
}

}  // namespace

void settingsLoad() {
  if (EEPROM.read(cfg::EE_MAGIC_ADDR) != cfg::EE_MAGIC) {
    // Virgin or foreign EEPROM: never start with whatever garbage is there.
    applyDefaults();
    settingsSaveNow();
    return;
  }

  vol = readParam(0, 79, cfg::VOL_MIN, cfg::VOL_MAX);
  treb = readParam(1, 20, cfg::TONE_MIN, cfg::TONE_MAX);
  middle = readParam(2, 20, cfg::TONE_MIN, cfg::TONE_MAX);
  bass = readParam(3, 20, cfg::TONE_MIN, cfg::TONE_MAX);
  in = readParam(4, 0, 0, (int8_t)(cfg::INPUT_COUNT - 1));
  gain1 = readParam(5, 0, cfg::GAIN_MIN, cfg::GAIN_MAX);
  gain2 = readParam(6, 0, cfg::GAIN_MIN, cfg::GAIN_MAX);
  gain3 = readParam(7, 0, cfg::GAIN_MIN, cfg::GAIN_MAX);
  gain4 = readParam(8, 0, cfg::GAIN_MIN, cfg::GAIN_MAX);
  lon = readParam(9, 0, cfg::LOUD_MIN, cfg::LOUD_MAX);
  lon_f = readParam(10, 0, 0, 3);
  rf = readParam(11, 79, cfg::VOL_MIN, cfg::VOL_MAX);
  lf = readParam(12, 79, cfg::VOL_MIN, cfg::VOL_MAX);
  rt = readParam(13, 79, cfg::VOL_MIN, cfg::VOL_MAX);
  lt = readParam(14, 79, cfg::VOL_MIN, cfg::VOL_MAX);
  sub = readParam(15, 79, cfg::VOL_MIN, cfg::VOL_MAX);
  treb_c = readParam(16, 0, 0, 3);
  mid_c = readParam(17, 0, 0, 3);
  bas_c = readParam(18, 0, 0, 3);
  sub_f = readParam(19, 0, 0, 4);
  treb_q = readParam(20, 0, 0, 1);
  mid_q = readParam(21, 0, 0, 3);
  bas_q = readParam(22, 0, 0, 3);
  faza = readParam(23, 0, 0, 1);
  light = readParam(24, 0, 0, 1);
  wait_sec = readParam(25, 0, cfg::WAIT_MIN, cfg::WAIT_MAX);
  phone = readParam(27, 0, 0, 1);
  gain = readParam(28, 0, cfg::GAIN_MIN, cfg::GAIN_MAX);

  sub_out = 0;   // not stored in v1.17, not stored now
  mute = 0;      // the amplifier always boots into STANDBY
}

void settingsMarkDirty() {
  savePending = true;
  lastChangeMs = millis();
}

void settingsTick(uint32_t now) {
  if (savePending && (now - lastChangeMs) >= cfg::EEPROM_SAVE_MS) {
    settingsSaveNow();
  }
}

void settingsSaveNow() {
  writeParam(0, 79, vol);
  writeParam(1, 20, treb);
  writeParam(2, 20, middle);
  writeParam(3, 20, bass);
  writeParam(4, 0, in);
  writeParam(5, 0, gain1);
  writeParam(6, 0, gain2);
  writeParam(7, 0, gain3);
  writeParam(8, 0, gain4);
  writeParam(9, 0, lon);
  writeParam(10, 0, lon_f);
  writeParam(11, 79, rf);
  writeParam(12, 79, lf);
  writeParam(13, 79, rt);
  writeParam(14, 79, lt);
  writeParam(15, 79, sub);
  writeParam(16, 0, treb_c);
  writeParam(17, 0, mid_c);
  writeParam(18, 0, bas_c);
  writeParam(19, 0, sub_f);
  writeParam(20, 0, treb_q);
  writeParam(21, 0, mid_q);
  writeParam(22, 0, bas_q);
  writeParam(23, 0, faza);
  writeParam(24, 0, light);
  writeParam(25, 0, wait_sec);
  writeParam(27, 0, phone);
  writeParam(28, 0, gain);
  EEPROM.update(cfg::EE_MAGIC_ADDR, cfg::EE_MAGIC);

  savePending = false;
}
