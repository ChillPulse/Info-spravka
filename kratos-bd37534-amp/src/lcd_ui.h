// =============================================================================
//  kratos_bd37534_amp - lcd_ui.h
// -----------------------------------------------------------------------------
//  Shadow-buffered 20x4 HD44780 front end (LiquidCrystal_I2C, 0x27).
//
//  The LCD sits on the same I2C bus as the audio processor and the RTC, and
//  every character costs two 4-byte I2C transactions.  v1.17 rewrote whole
//  screens (up to 80 characters ~ 70 ms of bus time) on every click.  This
//  wrapper keeps a copy of what is on the glass and sends only the characters
//  that really differ.
//
//  Timings of the anti-pop ramp and of the button scan are not disturbed,
//  because a click on the encoder now costs a handful of characters instead
//  of a full redraw.
// =============================================================================
#pragma once

#include <Arduino.h>
#include <LiquidCrystal_I2C.h>

#include "config.h"

class LcdUi {
 public:
  void begin();
  void clear();
  void backlight(bool on);

  // rows: 8 bytes of the custom character, copied by the library right away
  void createChar(uint8_t code, const uint8_t *rows);

  void setCursor(uint8_t col, uint8_t row);
  void put(char c);
  void puts(const char *text);                       // RAM string
  void puts_P(const __FlashStringHelper *text);      // F() / PROGMEM string
  void putInt(int16_t value);
  void putSigned(int8_t value);                      // '+', ' ' (zero) or '-' + digits
  void padTo(uint8_t col);                           // fill with spaces up to col
  void fillRowFrom(uint8_t row, uint8_t fromCol);    // blank the rest of a row
  uint8_t column() const { return col_; }            // current write column

 private:
  LiquidCrystal_I2C hw_{cfg::LCD_ADDR, cfg::LCD_COLS, cfg::LCD_ROWS};
  uint8_t shadow_[cfg::LCD_ROWS][cfg::LCD_COLS];
  uint8_t col_ = 0;
  uint8_t row_ = 0;
};

extern LcdUi lcd;
