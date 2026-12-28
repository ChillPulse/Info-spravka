// =============================================================================
//  kratos_bd37534_amp - config.h
// -----------------------------------------------------------------------------
//  HARDWARE DESCRIPTION OF THE 2017 BOARD - DO NOT CHANGE.
//
//  The PCB is soldered, the enclosure is drilled and the IR remote is in use
//  since 2017.  Therefore every pin number, signal polarity, I2C address and
//  IR code below is frozen: they are kept byte for byte from
//  legacy/AMPLIFIER_BD37534FV_TDA7293_v1.17.ino.
// =============================================================================
#pragma once

#include <Arduino.h>

namespace cfg {

// ---------------------------------------------------------------- pins ------
// Digital pins
constexpr uint8_t PIN_BT_POWER   = 2;   // OUTPUT  HIGH only while input 0 (BT) is selected
constexpr uint8_t PIN_IR         = 3;   // INPUT   TSOP IR receiver (IRrecv)
constexpr uint8_t PIN_LED_MENU   = 6;   // OUTPUT  MENU button backlight
constexpr uint8_t PIN_LED_POWER  = 7;   // OUTPUT  POWER/STANDBY button backlight
constexpr uint8_t PIN_LED_MUTE   = 8;   // OUTPUT  MUTE button backlight
constexpr uint8_t PIN_LED_PHONES = 9;   // OUTPUT  HEADPHONES button backlight
constexpr uint8_t PIN_ENC_CLK    = 10;  // INPUT   rotary encoder CLK
constexpr uint8_t PIN_ENC_DT     = 11;  // INPUT   rotary encoder DT
constexpr uint8_t PIN_ENC_SW     = 12;  // INPUT   encoder push button, active LOW (sub-menu)
constexpr uint8_t PIN_RELAY      = 13;  // OUTPUT  HIGH = speakers, LOW = headphones / STANDBY

// Analog button inputs (one common divider, pressed when the reading is > 900)
constexpr uint8_t PIN_BTN_PHONES = A0;
constexpr uint8_t PIN_BTN_MUTE   = A1;
constexpr uint8_t PIN_BTN_POWER  = A2;
constexpr uint8_t PIN_BTN_MENU   = A3;
constexpr int BTN_ACTIVE_ABOVE   = 900;  // v1.17 threshold, kept

// ------------------------------------------------------------- I2C bus ------
// One shared bus (SDA/SCL) for the display, the audio processor and the RTC.
constexpr uint8_t LCD_ADDR       = 0x27;  // PCF8574 + HD44780, 20x4
constexpr uint8_t LCD_COLS       = 20;
constexpr uint8_t LCD_ROWS       = 4;
constexpr uint8_t BD37534FV_ADDR = 0x40;  // 0b1000000, see the BD37534FV library
constexpr uint8_t DS3231_ADDR    = 0x68;  // RTC, register 0x03 = day of week

// --------------------------------------------------------- input map --------
// The 2017 board wires four sources to the BD37534FV inputs A, B, C, D.
// The chip itself can select 0..6 (A, B, C, D single ended + E1 / E2), the
// hardware only ever uses the first four, so keep 4 here.
constexpr uint8_t INPUT_COUNT = 4;        // in = 0..3 (0 = Bluetooth, 1 = RCA A ...)

// ------------------------------------------------------------ IR codes ------
// Codes of the original remote control (NEC).  Print them in the serial
// monitor to learn the codes of another remote.
constexpr uint32_t IR_1  = 0xFF02FD;  // menu down
constexpr uint32_t IR_2  = 0xFFC23D;  // menu up
constexpr uint32_t IR_3  = 0xFF906F;  // volume +
constexpr uint32_t IR_4  = 0xFFA857;  // volume -
constexpr uint32_t IR_5  = 0xFF22DD;  // next menu
constexpr uint32_t IR_6  = 0xFFE01F;  // previous menu
constexpr uint32_t IR_7  = 0xFFA25D;  // POWER/STANDBY
constexpr uint32_t IR_8  = 0xFFE21D;  // MUTE on/off
constexpr uint32_t IR_9  = 0xFFB04F;  // HEADPHONES
constexpr uint32_t IR_10 = 0xFFFFFFFF;  // NEC repeat frame
constexpr uint32_t IR_11 = 0xFF629D;  // main menu

// ---------------------------------------------------- value boundaries ------
constexpr int8_t VOL_MIN   = -79;
constexpr int8_t VOL_MAX   = 15;
constexpr int8_t TONE_MIN  = -20;
constexpr int8_t TONE_MAX  = 20;
constexpr int8_t GAIN_MIN  = 0;
constexpr int8_t GAIN_MAX  = 20;
constexpr int8_t LOUD_MIN  = 0;
constexpr int8_t LOUD_MAX  = 20;
constexpr int8_t WAIT_MIN  = 5;    // menu timeout, seconds
constexpr int8_t WAIT_MAX  = 30;
constexpr int16_t YEAR_MIN = 2020;
constexpr int16_t YEAR_MAX = 2050;

// ------------------------------------------------------------- timing -------
// All blocking delay() calls of v1.17 are replaced by these time slices.
constexpr uint16_t BTN_SCAN_MS        = 5;    // analog buttons, was delay(40)
constexpr uint16_t BTN_DEBOUNCE_MS    = 15;
constexpr uint16_t ENC_SW_DEBOUNCE_MS = 15;   // encoder switch, was delay(15)
constexpr uint8_t  ENC_DIVIDER        = 4;    // encoder counts per detent
constexpr uint16_t IR_REPEAT_MIN_MS   = 80;   // ignore bogus NEC repeats, was delay(150)
constexpr uint16_t MUTE_SETTLE_MS     = 30;   // anti-pop: mute before / after switching
constexpr uint16_t RAMP_STEP_MS       = 4;    // anti-pop volume ramp step
constexpr int8_t   RAMP_STEP_DB       = 2;
constexpr int8_t   RAMP_START_DB      = 20;   // start this much below the target volume
constexpr uint16_t CLOCK_POLL_MS      = 250;  // RTC is polled, the LCD redrawn per second
constexpr uint16_t TEMP_POLL_MS       = 10000;
constexpr uint32_t EEPROM_SAVE_MS     = 5000; // deferred save after the last change
constexpr uint16_t MESSAGE_MS         = 2000; // "TIME AND DATE SAVE!" was delay(2000)

// ------------------------------------------------------------ EEPROM --------
// Data addresses are identical to v1.17 (see settings.cpp for the full map).
constexpr uint8_t EE_MAGIC_ADDR = 50;
constexpr uint8_t EE_MAGIC      = 0xA5;  // written on the first start on a virgin EEPROM

}  // namespace cfg
