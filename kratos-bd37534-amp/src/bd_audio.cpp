// =============================================================================
//  kratos_bd37534_amp - bd_audio.cpp
//
//  The register map and the bit layout of the data bytes are the ones of
//  liman324/BD37534FV (and of the BD37534FV datasheet); the helper functions
//  below only recompute the byte that the library is about to send, so that
//  an unchanged register can be skipped.
// =============================================================================
#include "bd_audio.h"

#include <BD37534FV.h>
#include <Wire.h>

#include "config.h"
#include "settings.h"

namespace {

BD37534FV chip;   // its constructor calls Wire.begin()

enum Reg : uint8_t {
  REG_SETUP1 = 0,   // 0x01
  REG_SETUP2,       // 0x02
  REG_SETUP3,       // 0x03  loudness centre
  REG_INPUT,        // 0x05
  REG_INPUT_GAIN,   // 0x06  gain + mute bit
  REG_VOLUME,       // 0x20
  REG_FRONT1,       // 0x28
  REG_FRONT2,       // 0x29
  REG_REAR1,        // 0x2A
  REG_REAR2,        // 0x2B
  REG_SUB,          // 0x2C
  REG_MIXING,       // 0x30
  REG_BASS_SETUP,   // 0x41
  REG_MID_SETUP,    // 0x44
  REG_TREB_SETUP,   // 0x47
  REG_BASS_GAIN,    // 0x51
  REG_MID_GAIN,     // 0x54
  REG_TREB_GAIN,    // 0x57
  REG_LOUD_GAIN,    // 0x75
  REG_COUNT
};

uint8_t shadow[REG_COUNT];       // last data byte handed to the chip
uint32_t shadowValid = 0;        // bitmap: shadow[x] is meaningful
uint16_t i2cWrites = 0;

bool muteUser = false;
bool muteHw = false;

int8_t volTarget = cfg::VOL_MIN;
bool rampActive = false;
int8_t rampValue = cfg::VOL_MIN;
uint32_t rampNextMs = 0;

int8_t clampI8(int16_t value, int8_t lo, int8_t hi) {
  if (value < (int16_t)lo) return lo;
  if (value > (int16_t)hi) return hi;
  return (int8_t)value;
}

// Volume / fader registers: 128 - gain for a boost, 128 + |gain| for an
// attenuation (0x80 = 0 dB, 0x71 = +15 dB, 0xCF = -79 dB).
uint8_t encodeFader(int8_t db) {
  return (uint8_t)(db > 0 ? 128 - (int16_t)db : 128 + (int16_t)(-db));
}

// Bass / middle / treble gain: plain value for a boost, 0x80 + |gain| for an
// attenuation (0x80 = 0 dB, 0x14 = +20 dB, 0x94 = -20 dB).
uint8_t encodeTone(int8_t db) {
  return (uint8_t)(db > 0 ? (int16_t)db : 128 + (int16_t)(-db));
}

// Remember the byte and tell the caller whether it has to be transmitted.
bool push(Reg reg, uint8_t value) {
  const uint32_t bit = (uint32_t)1 << reg;
  if ((shadowValid & bit) != 0 && shadow[reg] == value) return false;
  shadow[reg] = value;
  shadowValid |= bit;
  ++i2cWrites;
  return true;
}

void writeVolume(int16_t db) {
  const int8_t level = clampI8(db, cfg::VOL_MIN, cfg::VOL_MAX);
  if (push(REG_VOLUME, encodeFader(level))) chip.setVol(level);
}

void applyInputGain() {
  const int8_t level = clampI8(gain, cfg::GAIN_MIN, cfg::GAIN_MAX);
  const bool muted = muteUser || muteHw;
  const uint8_t byte = (uint8_t)(level + (muted ? 0x80 : 0x00));
  if (push(REG_INPUT_GAIN, byte)) chip.setIn_gain(level, muted ? 1 : 0);
}

void writeInput(int8_t index) {
  const int8_t value = clampI8(index, 0, (int8_t)(cfg::INPUT_COUNT - 1));
  if (push(REG_INPUT, (uint8_t)value)) chip.setIn(value);
}

void writeLoudnessCentre(int8_t index) {
  const int8_t value = clampI8(index, 0, 3);
  if (push(REG_SETUP3, (uint8_t)(0x01 + (value << 3)))) chip.setLoudness_f(value);
}

void writeFader(Reg reg, int8_t db) {
  const int8_t level = clampI8(db, cfg::VOL_MIN, cfg::VOL_MAX);
  if (!push(reg, encodeFader(level))) return;
  switch (reg) {
    case REG_FRONT1: chip.setFront_1(level); break;
    case REG_FRONT2: chip.setFront_2(level); break;
    case REG_REAR1: chip.setRear_1(level); break;
    case REG_REAR2: chip.setRear_2(level); break;
    case REG_SUB: chip.setSub(level); break;
    default: break;
  }
}

void writeToneGain(Reg reg, int8_t db) {
  const int8_t level = clampI8(db, cfg::TONE_MIN, cfg::TONE_MAX);
  if (!push(reg, encodeTone(level))) return;
  switch (reg) {
    case REG_BASS_GAIN: chip.setBass_gain(level); break;
    case REG_MID_GAIN: chip.setMiddle_gain(level); break;
    case REG_TREB_GAIN: chip.setTreble_gain(level); break;
    default: break;
  }
}

void writeBassSetup(int8_t q, int8_t centre) {
  const int8_t qq = clampI8(q, 0, 3);
  const int8_t cc = clampI8(centre, 0, 3);
  if (push(REG_BASS_SETUP, (uint8_t)(qq + (cc << 4)))) chip.setBass_setup(qq, cc);
}

void writeMiddleSetup(int8_t q, int8_t centre) {
  const int8_t qq = clampI8(q, 0, 3);
  const int8_t cc = clampI8(centre, 0, 3);
  if (push(REG_MID_SETUP, (uint8_t)(qq + (cc << 4)))) chip.setMiddle_setup(qq, cc);
}

void writeTrebleSetup(int8_t q, int8_t centre) {
  const int8_t qq = clampI8(q, 0, 1);
  const int8_t cc = clampI8(centre, 0, 3);
  if (push(REG_TREB_SETUP, (uint8_t)(qq + (cc << 4)))) chip.setTreble_setup(qq, cc);
}

void writeLoudnessGain(int8_t db) {
  const int8_t value = clampI8(db, cfg::LOUD_MIN, cfg::LOUD_MAX);
  if (push(REG_LOUD_GAIN, (uint8_t)value)) chip.setLoudness_gain(value);
}

void writeSetup2() {
  const int8_t subFilter = clampI8(sub_f, 0, 4);
  const int8_t subOutput = clampI8(sub_out, 0, 3);
  const int8_t phase = clampI8(faza, 0, 1);
  const uint8_t byte = (uint8_t)(subFilter + (subOutput << 4) + (phase << 7));
  if (push(REG_SETUP2, byte)) chip.setSetup_2(subFilter, subOutput, 0, phase);
}

}  // namespace

namespace bd {

void begin() {
  if (push(REG_MIXING, 0xFF)) chip.mix();          // mixer: all inputs summed, 0x30
  if (push(REG_SETUP1, 0xA4)) chip.setSetup_1(1, 2, 0);  // soft switch, 1.5 V/uS
  sync();
}

void sync() {
  writeLoudnessCentre(lon_f);
  writeInput(in);
  applyInputGain();
  setVolTarget(vol);
  writeFader(REG_FRONT1, lf);
  writeFader(REG_FRONT2, rf);
  writeFader(REG_REAR1, lt);
  writeFader(REG_REAR2, rt);
  writeFader(REG_SUB, sub);
  writeBassSetup(bas_q, bas_c);
  writeMiddleSetup(mid_q, mid_c);
  writeTrebleSetup(treb_q, treb_c);
  writeToneGain(REG_BASS_GAIN, bass);
  writeToneGain(REG_MID_GAIN, middle);
  writeToneGain(REG_TREB_GAIN, treb);
  writeLoudnessGain(lon);
  writeSetup2();
}

void setUserMute(bool on) {
  if (muteUser == on) return;
  muteUser = on;
  applyInputGain();
}

void setHwMute(bool on) {
  if (muteHw == on) return;
  muteHw = on;
  applyInputGain();
}

void setVolTarget(int8_t db) {
  volTarget = clampI8(db, cfg::VOL_MIN, cfg::VOL_MAX);
  if (!rampActive) writeVolume(volTarget);
}

void startRamp() {
  // Never start above the target: for very low levels the ramp simply
  // begins at the target value itself.
  int16_t start = (int16_t)volTarget - cfg::RAMP_START_DB;
  if (start < (int16_t)cfg::VOL_MIN) start = cfg::VOL_MIN;
  rampValue = (int8_t)start;
  rampActive = true;
  rampNextMs = millis();
  writeVolume(rampValue);
}

bool ramping() { return rampActive; }

void rampTick(uint32_t now) {
  if (!rampActive) return;
  if ((int32_t)(now - rampNextMs) < 0) return;      // overflow safe compare
  if (rampValue >= volTarget) {
    rampActive = false;
    writeVolume(volTarget);
    return;
  }
  int16_t next = (int16_t)rampValue + cfg::RAMP_STEP_DB;
  if (next > (int16_t)volTarget) next = volTarget;
  rampValue = (int8_t)next;
  writeVolume(rampValue);
  rampNextMs = now + cfg::RAMP_STEP_MS;
}

void cancelRamp() {
  if (!rampActive) return;
  rampActive = false;
  writeVolume(volTarget);
}

uint16_t writeCount() { return i2cWrites; }

}  // namespace bd
