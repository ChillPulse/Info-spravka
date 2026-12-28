// =============================================================================
//  kratos_bd37534_amp - lcd_ui.cpp
// =============================================================================
#include "lcd_ui.h"

LcdUi lcd;

void LcdUi::begin() {
  hw_.init();
  // 0xFF means "unknown": the first write of a cell is always transmitted.
  for (uint8_t r = 0; r < cfg::LCD_ROWS; ++r) {
    for (uint8_t c = 0; c < cfg::LCD_COLS; ++c) shadow_[r][c] = 0xFF;
  }
  col_ = 0;
  row_ = 0;
  clear();
}

void LcdUi::clear() {
  hw_.clear();
  for (uint8_t r = 0; r < cfg::LCD_ROWS; ++r) {
    for (uint8_t c = 0; c < cfg::LCD_COLS; ++c) shadow_[r][c] = ' ';
  }
  col_ = 0;
  row_ = 0;
}

void LcdUi::backlight(bool on) {
  if (on) {
    hw_.backlight();
  } else {
    hw_.noBacklight();
  }
}

void LcdUi::createChar(uint8_t code, const uint8_t *rows) {
  // The library only reads the 8 bytes, the const is dropped for its API.
  hw_.createChar(code, const_cast<uint8_t *>(rows));
}

void LcdUi::setCursor(uint8_t col, uint8_t row) {
  col_ = (col < cfg::LCD_COLS) ? col : (uint8_t)(cfg::LCD_COLS - 1);
  row_ = (row < cfg::LCD_ROWS) ? row : (uint8_t)(cfg::LCD_ROWS - 1);
}

void LcdUi::put(char c) {
  if (col_ >= cfg::LCD_COLS) return;   // never wrap into the next line
  const uint8_t value = (uint8_t)c;
  if (shadow_[row_][col_] != value) {
    shadow_[row_][col_] = value;
    hw_.setCursor(col_, row_);
    hw_.write(value);
  }
  ++col_;
}

void LcdUi::puts(const char *text) {
  while (*text != '\0') put(*text++);
}

void LcdUi::puts_P(const __FlashStringHelper *text) {
  const char *p = reinterpret_cast<const char *>(text);
  char c;
  while ((c = (char)pgm_read_byte(p++)) != '\0') put(c);
}

void LcdUi::putInt(int16_t value) {
  char digits[6];
  uint8_t count = 0;
  uint16_t magnitude;
  if (value < 0) {
    put('-');
    magnitude = (uint16_t)(-(int32_t)value);
  } else {
    magnitude = (uint16_t)value;
  }
  do {
    digits[count++] = (char)('0' + (magnitude % 10));
    magnitude /= 10;
  } while (magnitude != 0 && count < sizeof(digits));
  while (count > 0) put(digits[--count]);
}

void LcdUi::putSigned(int8_t value) {
  if (value > 0) {
    put('+');
  } else if (value == 0) {
    put(' ');
  }
  putInt(value);
}

void LcdUi::padTo(uint8_t col) {
  while (col_ < col && col_ < cfg::LCD_COLS) put(' ');
}

void LcdUi::fillRowFrom(uint8_t row, uint8_t fromCol) {
  row_ = (row < cfg::LCD_ROWS) ? row : (uint8_t)(cfg::LCD_ROWS - 1);
  col_ = (fromCol < cfg::LCD_COLS) ? fromCol : (uint8_t)(cfg::LCD_COLS - 1);
  padTo(cfg::LCD_COLS);
}
