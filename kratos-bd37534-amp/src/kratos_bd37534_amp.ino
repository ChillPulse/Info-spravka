// =============================================================================
//  kratos_bd37534_amp - main sketch
// -----------------------------------------------------------------------------
//  Integrated amplifier BD37534FV + TDA7293, ATmega328P (Arduino Nano / Uno),
//  20x4 I2C LCD, DS3231 RTC, NEC IR remote, rotary encoder, 4 analog buttons.
//
//  v2.00  - modernised firmware, based on AMPLIFIER_BD37534FV_TDA7293 v1.17
//           (the untouched original lives in legacy/).
//
//  The board was soldered in 2017, so pins, polarity, I2C addresses and IR
//  codes are frozen (see config.h).  What changed is the software:
//
//   1. dead code after an early closing brace in menu 0        (fix #1)
//   2. I2C flood in menu 3 / menu 4 removed                    (fix #2)
//   3. explicit unmute when leaving STANDBY                    (fix #3)
//   4. signed encoder counter, no MsTimer2 racing on Timer2    (fix #4)
//   5. no unsigned underflow in the menus                      (fix #5)
//   6. millis() overflow safe time comparisons                  (fix #6)
//   7. IR frame is consumed exactly once                       (fix #7)
//   8. EEPROM magic byte + safe defaults on a virgin chip      (fix #8)
//   9. anti-pop sequence (mute, relay / BT, mute, volume ramp)
//  10. deferred EEPROM save (5 s after the last change, always on STANDBY)
//  11. no delay() left in loop(): IR, buttons and encoder are polled
//  12. LCD is shadow buffered, only changed characters reach the bus
//  13. every LCD string lives in PROGMEM (F() macro)
// =============================================================================
#include <Wire.h>

#include <DS3231.h>
#include <Encoder.h>

#include "bd_audio.h"
#include "config.h"
#include "ir_receiver.h"
#include "lcd_ui.h"
#include "settings.h"

// ------------------------------------------------------------ constants -----
// Menus of the powered state (v1.17 numbering, kept: the IR codes and the
// muscle memory of the user depend on it).
constexpr int8_t MENU_MAIN = 0;
constexpr int8_t MENU_TONE = 1;
constexpr int8_t MENU_LOUD = 2;
constexpr int8_t MENU_INPUT = 3;
constexpr int8_t MENU_OUTPUT = 4;
constexpr int8_t MENU_NIGHT = 5;
constexpr int8_t MENU_MUTE = 9;
constexpr int8_t MENU_CLOCK = 10;
constexpr int8_t MENU_SETTIME = 11;

// Custom characters of the indicator font (powered state)
constexpr char CH_BAR_FULL = 0;
constexpr char CH_BAR_MID = 1;
constexpr char CH_BAR_LOW = 2;
constexpr char CH_ARROW = 3;
// Custom characters of the big clock (standby)
constexpr char CH_COLON = 6;
constexpr char CH_CLOCK_ARROW = 7;

// Column where a level bar starts
constexpr uint8_t BAR_COL_LEVEL = 9;    // volume / bass / middle / treble
constexpr uint8_t BAR_COL_GAIN = 13;    // input gain
constexpr uint16_t BAR_UNITS_MAX = 33;  // 11 cells of 3 units

// Button indices
constexpr uint8_t BTN_PHONES = 0;
constexpr uint8_t BTN_MUTE = 1;
constexpr uint8_t BTN_POWER = 2;
constexpr uint8_t BTN_MENU = 3;
constexpr uint8_t BTN_COUNT = 4;

// --------------------------------------------------------------- objects ----
Encoder encoder(cfg::PIN_ENC_DT, cfg::PIN_ENC_CLK);
DS3231 rtc;

// ------------------------------------------------------------- loop clock ---
uint32_t nowMs = 0;       // millis() of the current pass
bool secondTick = false;  // a new RTC second is available

// --------------------------------------------------------------- IR state ---
// irValue is the "ir.value" of v1.17: it holds the key of the current pass
// only and is cleared at the very end of loop() (fix #7).
uint32_t irValue = 0;
uint32_t irKey = 0;       // last "real" key, used to decode IR_10

// ----------------------------------------------------------- button state ---
struct AnalogButton {
  uint8_t pin;
  bool raw;
  bool stable;
  uint32_t changedMs;
  bool pressed;
};

AnalogButton buttons[BTN_COUNT] = {
    {cfg::PIN_BTN_PHONES, false, false, 0, false},
    {cfg::PIN_BTN_MUTE, false, false, 0, false},
    {cfg::PIN_BTN_POWER, false, false, 0, false},
    {cfg::PIN_BTN_MENU, false, false, 0, false},
};
bool encSwitchRaw = false;
bool encSwitchStable = false;
bool encSwitchPressed = false;
uint32_t encSwitchChangedMs = 0;
uint32_t lastButtonScanMs = 0;

// ---------------------------------------------------------- encoder state ---
int32_t encoderPosition = 0;
int32_t encoderDelta = 0;

// --------------------------------------------------------------- UI state ---
bool powerOn = false;
bool modeInitNeeded = true;
int8_t menu = MENU_CLOCK;
int8_t smenu0 = 0;   // menu 0: volume / bass / middle / treble
int8_t smenu1 = 0;   // menu 1: bass and treble centres / Q factors
int8_t smenu2 = 0;   // menu 2: loudness / middle
int8_t smenu3 = 0;   // menu 4: output channels
int8_t smenu4 = 0;   // menu 5: night backlight / wait
int8_t smenu5 = 0;   // menu 11: hour / minute / date / month / year / dow / save
bool redraw = true;
bool timeoutArmed = false;
uint32_t lastActivityMs = 0;
bool muteBlinkOn = true;
uint32_t muteBlinkMs = 0;

// ------------------------------------------------------------- RTC cache ----
RTCDateTime clockNow;
uint32_t clockPollMs = 0;
uint8_t clockSecond = 255;
uint32_t tempPollMs = 0;
int8_t temperature = 0;

// ------------------------------------------------- working time setters -----
int16_t setHour = 0;
int16_t setMin = 0;
int16_t setDate = 1;
int16_t setMon = 1;
int16_t setYear = 2024;
int16_t setDow = 1;
bool saveTimeRequested = false;
bool saveMessageVisible = false;
uint32_t saveMessageUntil = 0;
bool standbyBacklight = false;

// ------------------------------------------------------ anti-pop sequence ----
enum PathPhase : uint8_t {
  PATH_IDLE = 0,
  PATH_MUTE_HOLD,
  PATH_SWITCH_HOLD,
  PATH_RAMP,
};

uint8_t pathPhase = PATH_IDLE;
uint32_t pathPhaseMs = 0;
uint8_t pathPhoneTarget = 0;
int8_t pathInputTarget = 0;

// ------------------------------------------------------------- prototypes ---
void pollIr();
void pollButtons();
void readEncoder();
bool takePress(uint8_t index);
bool takeEncoderSwitch();
int32_t takeEncoderDelta();
void markActivity();
bool irKeyIs(uint32_t code);
bool irStep(uint32_t code);

int8_t clampI8(int32_t value, int8_t lo, int8_t hi);
int8_t wrapI8(int32_t value, int8_t lo, int8_t hi);

void pollClock();
int8_t readRtcTemperature();
void formatTime(char *out, const RTCDateTime &dt);
void formatDate(char *out, const RTCDateTime &dt);
void putTemperature();
void putDowLong(uint8_t dow);
void putDowShort(uint8_t dow);
uint8_t daysInMonth(int16_t year, int8_t month);
void writeDowRegister(uint8_t dow);

void createIndicatorChars();
void createClockChars();
void onPowerOn();
void onStandby();

void requestPathChange(bool phonesOn, int8_t input);
void applyPath();
void pathTick();

void enterMenu();
void pollPowerOn();
void pollStandby();

void uiMain();
void uiTone();
void uiLoud();
void uiInput();
void uiNight();
void uiOutput();
void uiMuteScreen();
void uiSetTime();

void drawMain();
void drawTone();
void drawLoud();
void drawInput();
void drawOutput();
void drawNight();
void drawMuteScreen();
void drawSetTime();
void drawBigClock();
void drawTimeRows();

void adjustMain(int32_t delta);
void adjustTone(int32_t delta);
void adjustLoud(int32_t delta);
void adjustInput(int32_t delta);
void adjustOutput(int32_t delta);
void adjustNight(int32_t delta);
void adjustSetTime(int32_t delta);

int8_t gainOfInput(uint8_t index);
void loadInputGain();
void storeInputGain();

void drawBar(uint8_t row, uint8_t startCol, uint16_t units);
uint16_t levelUnits(int8_t value, int8_t lo, int8_t hi);
char selector(bool active);

void putBassCentre(int8_t value);
void putBassQ(int8_t value);
void putTrebleCentre(int8_t value);
void putTrebleQ(int8_t value);
void putLoudCentre(int8_t value);
void putMidCentre(int8_t value);
void putMidQ(int8_t value);
void putSubOutput(int8_t value);
void putSubFilter(int8_t value);
void putPhase(int8_t value);

void enterSetTime();
void saveTime();

// =============================================================================
//  setup / loop
// =============================================================================
void setup() {
  Wire.begin();
  settingsLoad();
  loadInputGain();

  pinMode(cfg::PIN_RELAY, OUTPUT);
  pinMode(cfg::PIN_ENC_SW, INPUT);
  pinMode(cfg::PIN_ENC_DT, INPUT);
  pinMode(cfg::PIN_ENC_CLK, INPUT);
  pinMode(cfg::PIN_LED_PHONES, OUTPUT);
  pinMode(cfg::PIN_LED_MUTE, OUTPUT);
  pinMode(cfg::PIN_LED_POWER, OUTPUT);
  pinMode(cfg::PIN_LED_MENU, OUTPUT);
  pinMode(cfg::PIN_IR, INPUT);
  pinMode(cfg::PIN_BT_POWER, OUTPUT);
  pinMode(cfg::PIN_BTN_PHONES, INPUT);
  pinMode(cfg::PIN_BTN_MUTE, INPUT);
  pinMode(cfg::PIN_BTN_POWER, INPUT);
  pinMode(cfg::PIN_BTN_MENU, INPUT);

  digitalWrite(cfg::PIN_RELAY, LOW);       // speakers off: the unit boots into STANDBY
  digitalWrite(cfg::PIN_BT_POWER, LOW);
  digitalWrite(cfg::PIN_LED_PHONES, LOW);
  digitalWrite(cfg::PIN_LED_MUTE, LOW);
  digitalWrite(cfg::PIN_LED_POWER, LOW);
  digitalWrite(cfg::PIN_LED_MENU, LOW);

  lcd.begin();
  bd::begin();
  irBegin();
  rtc.begin();

  encoderPosition = encoder.read() / cfg::ENC_DIVIDER;
  nowMs = millis();
}

void loop() {
  nowMs = millis();
  secondTick = false;

  pollIr();
  pollButtons();
  readEncoder();
  pollClock();

  // ------------------------------------------------ POWER / STANDBY key ----
  if (takePress(BTN_POWER) || irKeyIs(cfg::IR_7)) {
    powerOn = !powerOn;
    modeInitNeeded = true;
    irValue = 0;   // consume the frame, it must not reach the menu below
  }

  if (modeInitNeeded) {
    modeInitNeeded = false;
    if (powerOn) {
      onPowerOn();
    } else {
      onStandby();
    }
  }

  if (powerOn) {
    pollPowerOn();
    // v1.17 returned to the main menu after "wait" seconds of inactivity.
    if (timeoutArmed && (nowMs - lastActivityMs) >= (uint32_t)wait_sec * 1000UL) {
      timeoutArmed = false;
      if (menu != MENU_MAIN || smenu0 != 0) {
        menu = MENU_MAIN;
        smenu0 = 0;
        lcd.clear();
        redraw = true;
      }
    }
  } else {
    pollStandby();
  }

  bd::rampTick(nowMs);
  pathTick();
  settingsTick(nowMs);

  // fix #7: the IR frame lives exactly one pass of loop()
  irValue = 0;
  encoderDelta = 0;
}

// =============================================================================
//  Input polling (everything non blocking)
// =============================================================================
void pollIr() {
  // No delay(150) of v1.17 here: the frame is taken once and the key stays
  // valid for exactly this pass of loop().
  static uint32_t lastRepeatMs = 0;
  uint32_t code;
  while (irTakeFrame(code)) {
    if (code == cfg::IR_10) {
      // Repeat frame ("key still held"): ignore spurious bursts that arrive
      // faster than the protocol can send them.
      if ((nowMs - lastRepeatMs) < cfg::IR_REPEAT_MIN_MS) continue;
      lastRepeatMs = nowMs;
      irValue = cfg::IR_10;
      continue;
    }
    irKey = code;
    irValue = code;
  }
}

void pollButtons() {
  if ((nowMs - lastButtonScanMs) < cfg::BTN_SCAN_MS) return;
  lastButtonScanMs = nowMs;

  for (uint8_t i = 0; i < BTN_COUNT; ++i) {
    const bool raw = analogRead(buttons[i].pin) > cfg::BTN_ACTIVE_ABOVE;
    if (raw != buttons[i].raw) {
      buttons[i].raw = raw;
      buttons[i].changedMs = nowMs;
      continue;
    }
    if (buttons[i].stable != raw && (nowMs - buttons[i].changedMs) >= cfg::BTN_DEBOUNCE_MS) {
      buttons[i].stable = raw;
      if (raw) buttons[i].pressed = true;
    }
  }

  const bool rawSwitch = digitalRead(cfg::PIN_ENC_SW) == LOW;
  if (rawSwitch != encSwitchRaw) {
    encSwitchRaw = rawSwitch;
    encSwitchChangedMs = nowMs;
  } else if (encSwitchStable != rawSwitch &&
             (nowMs - encSwitchChangedMs) >= cfg::ENC_SW_DEBOUNCE_MS) {
    encSwitchStable = rawSwitch;
    if (rawSwitch) encSwitchPressed = true;
  }
}

void readEncoder() {
  // Encoder::read() copies the counter with interrupts disabled, so there is
  // no 8-bit/32-bit race any more and MsTimer2 is not needed (fix #4).
  const int32_t position = encoder.read() / cfg::ENC_DIVIDER;
  if (position != encoderPosition) {
    encoderDelta += position - encoderPosition;
    encoderPosition = position;
  }
}

bool takePress(uint8_t index) {
  if (!buttons[index].pressed) return false;
  buttons[index].pressed = false;
  return true;
}

bool takeEncoderSwitch() {
  if (!encSwitchPressed) return false;
  encSwitchPressed = false;
  return true;
}

int32_t takeEncoderDelta() {
  const int32_t delta = encoderDelta;
  encoderDelta = 0;
  return delta;
}

void markActivity() {
  lastActivityMs = nowMs;
  timeoutArmed = true;
}

bool irKeyIs(uint32_t code) { return irValue == code; }

// true for the key itself and for its NEC repeat frames
bool irStep(uint32_t code) {
  return irValue == code || (irValue == cfg::IR_10 && irKey == code);
}

// =============================================================================
//  Small helpers
// =============================================================================
int8_t clampI8(int32_t value, int8_t lo, int8_t hi) {
  if (value < (int32_t)lo) return lo;
  if (value > (int32_t)hi) return hi;
  return (int8_t)value;
}

// Cyclic in both directions - this is what makes "one step below the minimum"
// jump to the maximum instead of underflowing (fix #5).
int8_t wrapI8(int32_t value, int8_t lo, int8_t hi) {
  const int32_t span = (int32_t)hi - lo + 1;
  int32_t offset = (value - lo) % span;
  if (offset < 0) offset += span;
  return (int8_t)(lo + offset);
}

char selector(bool active) { return active ? CH_ARROW : ' '; }

uint16_t levelUnits(int8_t value, int8_t lo, int8_t hi) {
  const int32_t span = (int32_t)hi - lo;
  int32_t offset = (int32_t)value - lo;
  if (offset <= 0) return 0;
  if (offset >= span) return BAR_UNITS_MAX;
  return (uint16_t)((offset * (int32_t)BAR_UNITS_MAX) / span);
}

void drawBar(uint8_t row, uint8_t startCol, uint16_t units) {
  lcd.setCursor(startCol, row);
  uint16_t left = units;
  while (left >= 3 && lcd.column() < cfg::LCD_COLS) {
    lcd.put(CH_BAR_FULL);
    left -= 3;
  }
  if (left == 2) {
    lcd.put(CH_BAR_MID);
  } else if (left == 1) {
    lcd.put(CH_BAR_LOW);
  }
  lcd.padTo(cfg::LCD_COLS);   // erase the tail of the row (artifacts of v1.17)
}

// =============================================================================
//  RTC helpers
// =============================================================================
void pollClock() {
  if ((nowMs - clockPollMs) < cfg::CLOCK_POLL_MS) return;
  clockPollMs = nowMs;
  clockNow = rtc.getDateTime();
  if (clockNow.second == clockSecond) return;
  clockSecond = clockNow.second;
  secondTick = true;

  if ((nowMs - tempPollMs) >= cfg::TEMP_POLL_MS) {
    tempPollMs = nowMs;
    temperature = readRtcTemperature();
  }
}

// The DS3231 returns a float; the screen shows whole degrees, so the two
// registers are read directly and no soft float code is linked at all.
int8_t readRtcTemperature() {
  Wire.beginTransmission(cfg::DS3231_ADDR);
  Wire.write((uint8_t)0x11);
  if (Wire.endTransmission() != 0) return temperature;
  if (Wire.requestFrom((uint8_t)cfg::DS3231_ADDR, (uint8_t)2) != 2) return temperature;
  const uint8_t integerPart = (uint8_t)Wire.read();   // signed, -40 .. +125 degC
  (void)Wire.read();                                  // 0.25 degC bits, not displayed
  return (int8_t)integerPart;
}

void formatTime(char *out, const RTCDateTime &dt) {
  out[0] = (char)('0' + dt.hour / 10);
  out[1] = (char)('0' + dt.hour % 10);
  out[2] = ':';
  out[3] = (char)('0' + dt.minute / 10);
  out[4] = (char)('0' + dt.minute % 10);
  out[5] = ':';
  out[6] = (char)('0' + dt.second / 10);
  out[7] = (char)('0' + dt.second % 10);
  out[8] = '\0';
}

void formatDate(char *out, const RTCDateTime &dt) {
  out[0] = (char)('0' + dt.day / 10);
  out[1] = (char)('0' + dt.day % 10);
  out[2] = '.';
  out[3] = (char)('0' + dt.month / 10);
  out[4] = (char)('0' + dt.month % 10);
  out[5] = '.';
  out[6] = (char)('0' + (dt.year / 1000) % 10);
  out[7] = (char)('0' + (dt.year / 100) % 10);
  out[8] = (char)('0' + (dt.year / 10) % 10);
  out[9] = (char)('0' + dt.year % 10);
  out[10] = '\0';
}

void putTemperature() { lcd.putInt(temperature); }

void putDowLong(uint8_t dow) {
  static const char kDays[7][10] PROGMEM = {"Monday", "Tuesday", "Wednesday", "Thursday",
                                            "Friday", "Saturday", "Sunday"};
  const uint8_t index = (uint8_t)((dow >= 1 && dow <= 7) ? dow - 1 : 0);
  for (uint8_t i = 0; i < 10; ++i) {
    const char c = (char)pgm_read_byte(&kDays[index][i]);
    if (c == '\0') break;
    lcd.put(c);
  }
}

void putDowShort(uint8_t dow) {
  static const char kDays[7][4] PROGMEM = {"MON", "TUE", "WED", "THU", "FRI", "SAT", "SUN"};
  const uint8_t index = (uint8_t)((dow >= 1 && dow <= 7) ? dow - 1 : 0);
  for (uint8_t i = 0; i < 3; ++i) lcd.put((char)pgm_read_byte(&kDays[index][i]));
}

uint8_t daysInMonth(int16_t year, int8_t month) {
  static const uint8_t kDays[12] PROGMEM = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  const int8_t m = clampI8(month, 1, 12);
  uint8_t days = pgm_read_byte(&kDays[m - 1]);
  const bool leap = ((year % 4) == 0 && (year % 100) != 0) || ((year % 400) == 0);
  if (m == 2 && leap) ++days;
  return days;
}

// The DS3231 library 2.x always derives the weekday from the date; v1.17 let
// the user pick it, so the register is written directly (BCD, 1..7).
void writeDowRegister(uint8_t dow) {
  Wire.beginTransmission(cfg::DS3231_ADDR);
  Wire.write((uint8_t)0x03);
  Wire.write((uint8_t)(((dow / 10) << 4) | (dow % 10)));
  Wire.endTransmission();
}

// =============================================================================
//  Custom characters
// =============================================================================
void createIndicatorChars() {
  const uint8_t full[8] = {21, 21, 21, 21, 21, 21, 21, 0};
  const uint8_t mid[8] = {20, 20, 20, 20, 20, 20, 20, 0};
  const uint8_t low[8] = {16, 16, 16, 16, 16, 16, 16, 0};
  const uint8_t arrow[8] = {24, 28, 30, 31, 30, 28, 24, 0};
  lcd.createChar((uint8_t)CH_BAR_FULL, full);
  lcd.createChar((uint8_t)CH_BAR_MID, mid);
  lcd.createChar((uint8_t)CH_BAR_LOW, low);
  lcd.createChar((uint8_t)CH_ARROW, arrow);
}

void createClockChars() {
  const uint8_t one[8] = {7, 7, 7, 7, 7, 7, 7, 7};
  const uint8_t two[8] = {28, 28, 28, 28, 28, 28, 28, 28};
  const uint8_t three[8] = {31, 31, 31, 0, 0, 0, 0, 0};
  const uint8_t four[8] = {28, 28, 28, 0, 0, 0, 0, 0};
  const uint8_t five[8] = {7, 7, 7, 0, 0, 0, 0, 0};
  const uint8_t colon[8] = {0, 0, 0, 0, 0, 12, 12, 0};
  const uint8_t arrow[8] = {24, 28, 30, 31, 30, 28, 24, 0};
  lcd.createChar(1, one);
  lcd.createChar(2, two);
  lcd.createChar(3, three);
  lcd.createChar(4, four);
  lcd.createChar(5, five);
  lcd.createChar((uint8_t)CH_COLON, colon);
  lcd.createChar((uint8_t)CH_CLOCK_ARROW, arrow);
}

// =============================================================================
//  Mode transitions
// =============================================================================
void onPowerOn() {
  mute = 0;
  bd::setUserMute(false);   // fix #3: the chip really leaves mute right now
  bd::setHwMute(true);      // ... and stays muted until the relay has settled
  menu = MENU_MAIN;
  smenu0 = 0;
  createIndicatorChars();
  lcd.backlight(true);
  lcd.clear();
  digitalWrite(cfg::PIN_LED_POWER, HIGH);
  digitalWrite(cfg::PIN_LED_MENU, HIGH);
  digitalWrite(cfg::PIN_LED_MUTE, LOW);
  redraw = true;
  timeoutArmed = false;
  requestPathChange(phone != 0, in);
}

void onStandby() {
  pathPhase = PATH_IDLE;
  menu = MENU_CLOCK;
  mute = 1;
  bd::setUserMute(true);    // silent first ...
  bd::setHwMute(false);
  bd::cancelRamp();         // ... then drop a running anti-pop ramp (inaudible)
  settingsSaveNow();        // the 220 V switch can be flipped any second

  createClockChars();
  lcd.clear();
  digitalWrite(cfg::PIN_LED_MENU, LOW);
  digitalWrite(cfg::PIN_LED_POWER, LOW);
  digitalWrite(cfg::PIN_LED_MUTE, LOW);
  digitalWrite(cfg::PIN_LED_PHONES, LOW);
  digitalWrite(cfg::PIN_BT_POWER, LOW);
  digitalWrite(cfg::PIN_RELAY, LOW);

  standbyBacklight = (light != 0);
  lcd.backlight(standbyBacklight);
  clockSecond = 255;   // force the next poll to refresh the big clock
  redraw = true;
  timeoutArmed = false;
}

// =============================================================================
//  Anti-pop sequence: mute -> switch relay / BT -> wait -> unmute + ramp
// =============================================================================
void requestPathChange(bool phonesOn, int8_t input) {
  pathPhoneTarget = phonesOn ? 1 : 0;
  pathInputTarget = input;
  bd::setHwMute(true);
  pathPhaseMs = millis();
  pathPhase = PATH_MUTE_HOLD;
}

void applyPath() {
  digitalWrite(cfg::PIN_RELAY, pathPhoneTarget != 0 ? LOW : HIGH);
  digitalWrite(cfg::PIN_LED_PHONES, pathPhoneTarget != 0 ? HIGH : LOW);
  digitalWrite(cfg::PIN_BT_POWER, pathInputTarget == 0 ? HIGH : LOW);
  bd::sync();   // input selector and gain are changed while the chip is muted
}

void pathTick() {
  switch (pathPhase) {
    case PATH_MUTE_HOLD:
      if ((nowMs - pathPhaseMs) >= cfg::MUTE_SETTLE_MS) {
        applyPath();
        pathPhaseMs = nowMs;
        pathPhase = PATH_SWITCH_HOLD;
      }
      break;
    case PATH_SWITCH_HOLD:
      if ((nowMs - pathPhaseMs) >= cfg::MUTE_SETTLE_MS) {
        bd::setHwMute(false);
        bd::startRamp();
        pathPhase = PATH_RAMP;
      }
      break;
    case PATH_RAMP:
      if (!bd::ramping()) pathPhase = PATH_IDLE;
      break;
    default:
      pathPhase = PATH_IDLE;
      break;
  }
}

// =============================================================================
//  Powered state
// =============================================================================
void enterMenu() {
  lcd.clear();
  redraw = true;
  markActivity();
}

void pollPowerOn() {
  // ------------------------------------------------------- HEADPHONES ------
  const bool phonesKey = takePress(BTN_PHONES) || irKeyIs(cfg::IR_9);
  if (phonesKey && mute == 0) {
    phone = (phone != 0) ? 0 : 1;
    settingsMarkDirty();
    requestPathChange(phone != 0, in);
    redraw = true;
    markActivity();
  }

  // ------------------------------------------------------------- MUTE ------
  if (takePress(BTN_MUTE) || irKeyIs(cfg::IR_8)) {
    mute = (mute != 0) ? 0 : 1;
    bd::setUserMute(mute != 0);
    lcd.clear();
    if (mute != 0) {
      menu = MENU_MUTE;
      digitalWrite(cfg::PIN_LED_MUTE, HIGH);
      digitalWrite(cfg::PIN_LED_MENU, LOW);
      timeoutArmed = false;
    } else {
      menu = MENU_MAIN;
      smenu0 = 0;
      digitalWrite(cfg::PIN_LED_MUTE, LOW);
      digitalWrite(cfg::PIN_LED_MENU, HIGH);
      bd::sync();
    }
    redraw = true;
  }

  // ------------------------------------------------------------- MENU ------
  const bool nextMenu = (takePress(BTN_MENU) || irKeyIs(cfg::IR_5)) && mute == 0;
  if (nextMenu) {
    menu = (menu >= MENU_NIGHT) ? MENU_MAIN : (int8_t)(menu + 1);
    enterMenu();
  } else if (irKeyIs(cfg::IR_6) && mute == 0) {
    menu = (menu <= MENU_MAIN) ? MENU_NIGHT : (int8_t)(menu - 1);
    enterMenu();
  } else if (irKeyIs(cfg::IR_11) && mute == 0) {
    menu = MENU_MAIN;
    smenu0 = 0;
    enterMenu();
  }

  switch (menu) {
    case MENU_MAIN: uiMain(); break;
    case MENU_TONE: uiTone(); break;
    case MENU_LOUD: uiLoud(); break;
    case MENU_INPUT: uiInput(); break;
    case MENU_OUTPUT: uiOutput(); break;
    case MENU_NIGHT: uiNight(); break;
    case MENU_MUTE: uiMuteScreen(); break;
    default:
      menu = MENU_MAIN;
      break;
  }
}

// ---------------------------------------------------------------- menu 0 ----
void adjustMain(int32_t delta) {
  switch (smenu0) {
    case 0: vol = clampI8(vol + delta, cfg::VOL_MIN, cfg::VOL_MAX); break;
    case 1: bass = clampI8(bass + delta, cfg::TONE_MIN, cfg::TONE_MAX); break;
    case 2: middle = clampI8(middle + delta, cfg::TONE_MIN, cfg::TONE_MAX); break;
    default: treb = clampI8(treb + delta, cfg::TONE_MIN, cfg::TONE_MAX); break;
  }
  settingsMarkDirty();
}

void uiMain() {
  if (takeEncoderSwitch() || irKeyIs(cfg::IR_1)) {
    smenu0 = (int8_t)((smenu0 + 1) % 4);
    redraw = true;
    markActivity();
  } else if (irKeyIs(cfg::IR_2)) {
    smenu0 = (int8_t)((smenu0 + 3) % 4);
    redraw = true;
    markActivity();
  }

  int32_t delta = takeEncoderDelta();
  if (irStep(cfg::IR_3)) ++delta;
  if (irStep(cfg::IR_4)) --delta;
  if (delta != 0) {
    adjustMain(delta);
    redraw = true;
    markActivity();
  }

  if (redraw) {
    drawMain();
    bd::sync();
    redraw = false;
  }
}

void drawMain() {
  lcd.setCursor(0, 0);
  lcd.put(selector(smenu0 == 0));
  lcd.puts_P(F("VOL "));
  lcd.putSigned(vol);
  lcd.padTo(BAR_COL_LEVEL);
  drawBar(0, BAR_COL_LEVEL, levelUnits(vol, cfg::VOL_MIN, cfg::VOL_MAX));

  lcd.setCursor(0, 1);
  lcd.put(selector(smenu0 == 1));
  lcd.puts_P(F("BAS "));
  lcd.putSigned(bass);
  lcd.padTo(BAR_COL_LEVEL);
  drawBar(1, BAR_COL_LEVEL, levelUnits(bass, cfg::TONE_MIN, cfg::TONE_MAX));

  lcd.setCursor(0, 2);
  lcd.put(selector(smenu0 == 2));
  lcd.puts_P(F("MID "));
  lcd.putSigned(middle);
  lcd.padTo(BAR_COL_LEVEL);
  drawBar(2, BAR_COL_LEVEL, levelUnits(middle, cfg::TONE_MIN, cfg::TONE_MAX));

  lcd.setCursor(0, 3);
  lcd.put(selector(smenu0 == 3));
  lcd.puts_P(F("TRE "));
  lcd.putSigned(treb);
  lcd.padTo(BAR_COL_LEVEL);
  drawBar(3, BAR_COL_LEVEL, levelUnits(treb, cfg::TONE_MIN, cfg::TONE_MAX));
}

// ---------------------------------------------------------------- menu 1 ----
void adjustTone(int32_t delta) {
  switch (smenu1) {
    case 0: bas_c = wrapI8(bas_c + delta, 0, 3); break;
    case 1: bas_q = wrapI8(bas_q + delta, 0, 3); break;
    case 2: treb_c = wrapI8(treb_c + delta, 0, 3); break;
    default: treb_q = wrapI8(treb_q + delta, 0, 1); break;
  }
  settingsMarkDirty();
}

void uiTone() {
  if (takeEncoderSwitch() || irKeyIs(cfg::IR_1)) {
    smenu1 = (int8_t)((smenu1 + 1) % 4);
    redraw = true;
    markActivity();
  } else if (irKeyIs(cfg::IR_2)) {
    smenu1 = (int8_t)((smenu1 + 3) % 4);
    redraw = true;
    markActivity();
  }

  int32_t delta = takeEncoderDelta();
  if (irStep(cfg::IR_3)) ++delta;
  if (irStep(cfg::IR_4)) --delta;
  if (delta != 0) {
    adjustTone(delta);
    redraw = true;
    markActivity();
  }

  if (redraw) {
    drawTone();
    bd::sync();
    redraw = false;
  }
}

void putBassCentre(int8_t value) {
  switch (value) {
    case 0: lcd.puts_P(F(" 60 Hz")); break;
    case 1: lcd.puts_P(F(" 80 Hz")); break;
    case 2: lcd.puts_P(F("100 Hz")); break;
    default: lcd.puts_P(F("120 Hz")); break;
  }
}

void putBassQ(int8_t value) {
  switch (value) {
    case 0: lcd.puts_P(F("0.5")); break;
    case 1: lcd.puts_P(F("1.0")); break;
    case 2: lcd.puts_P(F("1.5")); break;
    default: lcd.puts_P(F("2.0")); break;
  }
}

void putTrebleCentre(int8_t value) {
  switch (value) {
    case 0: lcd.puts_P(F(" 7.5 kHz")); break;
    case 1: lcd.puts_P(F("10.0 kHz")); break;
    case 2: lcd.puts_P(F("12.5 kHz")); break;
    default: lcd.puts_P(F("15.0 kHz")); break;
  }
}

void putTrebleQ(int8_t value) {
  lcd.puts_P(value == 0 ? F("0.75") : F("1.25"));
}

void drawTone() {
  lcd.setCursor(0, 0);
  lcd.put(selector(smenu1 == 0));
  lcd.puts_P(F("BASS FREQ. "));
  putBassCentre(bas_c);
  lcd.padTo(cfg::LCD_COLS);

  lcd.setCursor(0, 1);
  lcd.put(selector(smenu1 == 1));
  lcd.puts_P(F("BASS Q.FACTOR "));
  putBassQ(bas_q);
  lcd.padTo(cfg::LCD_COLS);

  lcd.setCursor(0, 2);
  lcd.put(selector(smenu1 == 2));
  lcd.puts_P(F("TREB FREQ. "));
  putTrebleCentre(treb_c);
  lcd.padTo(cfg::LCD_COLS);

  lcd.setCursor(0, 3);
  lcd.put(selector(smenu1 == 3));
  lcd.puts_P(F("TREB Q.FACTOR "));
  putTrebleQ(treb_q);
  lcd.padTo(cfg::LCD_COLS);
}

// ---------------------------------------------------------------- menu 2 ----
void adjustLoud(int32_t delta) {
  switch (smenu2) {
    case 0: lon = clampI8(lon + delta, cfg::LOUD_MIN, cfg::LOUD_MAX); break;
    case 1: lon_f = wrapI8(lon_f + delta, 0, 3); break;
    case 2: mid_c = wrapI8(mid_c + delta, 0, 3); break;
    default: mid_q = wrapI8(mid_q + delta, 0, 3); break;
  }
  settingsMarkDirty();
}

void uiLoud() {
  if (takeEncoderSwitch() || irKeyIs(cfg::IR_1)) {
    smenu2 = (int8_t)((smenu2 + 1) % 4);
    redraw = true;
    markActivity();
  } else if (irKeyIs(cfg::IR_2)) {
    smenu2 = (int8_t)((smenu2 + 3) % 4);
    redraw = true;
    markActivity();
  }

  int32_t delta = takeEncoderDelta();
  if (irStep(cfg::IR_3)) ++delta;
  if (irStep(cfg::IR_4)) --delta;
  if (delta != 0) {
    adjustLoud(delta);
    redraw = true;
    markActivity();
  }

  if (redraw) {
    drawLoud();
    bd::sync();
    redraw = false;
  }
}

void putLoudCentre(int8_t value) {
  switch (value) {
    case 0: lcd.puts_P(F("250Hz")); break;
    case 1: lcd.puts_P(F("400Hz")); break;
    case 2: lcd.puts_P(F("800Hz")); break;
    default: lcd.puts_P(F("CLOSE")); break;
  }
}

void putMidCentre(int8_t value) {
  switch (value) {
    case 0: lcd.puts_P(F("0.5 kHz")); break;
    case 1: lcd.puts_P(F("1.0 kHz")); break;
    case 2: lcd.puts_P(F("1.5 kHz")); break;
    default: lcd.puts_P(F("2.5 kHz")); break;
  }
}

void putMidQ(int8_t value) {
  switch (value) {
    case 0: lcd.puts_P(F("0.75")); break;
    case 1: lcd.puts_P(F("1.00")); break;
    case 2: lcd.puts_P(F("1.25")); break;
    default: lcd.puts_P(F("1.50")); break;
  }
}

void drawLoud() {
  lcd.setCursor(0, 0);
  lcd.put(selector(smenu2 == 0));
  lcd.puts_P(F("LOUDNESS "));
  lcd.putSigned(lon);
  lcd.padTo(cfg::LCD_COLS);

  lcd.setCursor(0, 1);
  lcd.put(selector(smenu2 == 1));
  lcd.puts_P(F("LOUD CENTER "));
  putLoudCentre(lon_f);
  lcd.padTo(cfg::LCD_COLS);

  lcd.setCursor(0, 2);
  lcd.put(selector(smenu2 == 2));
  lcd.puts_P(F("MIDD FREQ. "));
  putMidCentre(mid_c);
  lcd.padTo(cfg::LCD_COLS);

  lcd.setCursor(0, 3);
  lcd.put(selector(smenu2 == 3));
  lcd.puts_P(F("MIDD Q.FACTOR "));
  putMidQ(mid_q);
  lcd.padTo(cfg::LCD_COLS);
}

// ---------------------------------------------------------------- menu 3 ----
int8_t gainOfInput(uint8_t index) {
  switch (index) {
    case 0: return gain1;
    case 1: return gain2;
    case 2: return gain3;
    default: return gain4;
  }
}

void loadInputGain() { gain = gainOfInput((uint8_t)clampI8(in, 0, (int8_t)(cfg::INPUT_COUNT - 1))); }

void storeInputGain() {
  switch (in) {
    case 0: gain1 = gain; break;
    case 1: gain2 = gain; break;
    case 2: gain3 = gain; break;
    default: gain4 = gain; break;
  }
}

void adjustInput(int32_t delta) {
  gain = clampI8(gain + delta, cfg::GAIN_MIN, cfg::GAIN_MAX);
  storeInputGain();
  settingsMarkDirty();
}

void uiInput() {
  if (takeEncoderSwitch() || irKeyIs(cfg::IR_1)) {
    in = (int8_t)((in + 1) % cfg::INPUT_COUNT);
    loadInputGain();
    settingsMarkDirty();
    requestPathChange(phone != 0, in);
    redraw = true;
    markActivity();
  } else if (irKeyIs(cfg::IR_2)) {
    in = (int8_t)((in + cfg::INPUT_COUNT - 1) % cfg::INPUT_COUNT);
    loadInputGain();
    settingsMarkDirty();
    requestPathChange(phone != 0, in);
    redraw = true;
    markActivity();
  }

  int32_t delta = takeEncoderDelta();
  if (irStep(cfg::IR_3)) ++delta;
  if (irStep(cfg::IR_4)) --delta;
  if (delta != 0) {
    adjustInput(delta);
    redraw = true;
    markActivity();
  }

  if (redraw) {
    drawInput();
    bd::sync();
    redraw = false;
  }
}

void drawInput() {
  for (uint8_t i = 0; i < cfg::INPUT_COUNT; ++i) {
    lcd.setCursor(0, i);
    lcd.put(selector(in == (int8_t)i));
    switch (i) {
      case 0: lcd.puts_P(F("BT IN G ")); break;
      case 1: lcd.puts_P(F("RCA   A ")); break;
      case 2: lcd.puts_P(F("IN 1  I ")); break;
      default: lcd.puts_P(F("IN 2  N ")); break;
    }
    const int8_t value = gainOfInput(i);
    lcd.putSigned(value);
    lcd.padTo(BAR_COL_GAIN);
    drawBar(i, BAR_COL_GAIN, (uint16_t)(value < 0 ? 0 : value));
  }
}

// ---------------------------------------------------------------- menu 4 ----
void adjustOutput(int32_t delta) {
  switch (smenu3) {
    case 0: lf = clampI8(lf + delta, cfg::VOL_MIN, cfg::VOL_MAX); break;
    case 1: rf = clampI8(rf + delta, cfg::VOL_MIN, cfg::VOL_MAX); break;
    case 2: lt = clampI8(lt + delta, cfg::VOL_MIN, cfg::VOL_MAX); break;
    case 3: rt = clampI8(rt + delta, cfg::VOL_MIN, cfg::VOL_MAX); break;
    case 4: sub = clampI8(sub + delta, cfg::VOL_MIN, cfg::VOL_MAX); break;
    case 5: sub_out = wrapI8(sub_out + delta, 0, 3); break;
    case 6: sub_f = wrapI8(sub_f + delta, 0, 4); break;
    default: faza = wrapI8(faza + delta, 0, 1); break;
  }
  settingsMarkDirty();
}

void uiOutput() {
  if (takeEncoderSwitch() || irKeyIs(cfg::IR_1)) {
    smenu3 = (int8_t)((smenu3 + 1) % 8);
    redraw = true;
    markActivity();
  } else if (irKeyIs(cfg::IR_2)) {
    smenu3 = (int8_t)((smenu3 + 7) % 8);
    redraw = true;
    markActivity();
  }

  int32_t delta = takeEncoderDelta();
  if (irStep(cfg::IR_3)) ++delta;
  if (irStep(cfg::IR_4)) --delta;
  if (delta != 0) {
    adjustOutput(delta);
    redraw = true;
    markActivity();
  }

  if (redraw) {
    drawOutput();
    bd::sync();
    redraw = false;
  }
}

void putSubOutput(int8_t value) {
  switch (value) {
    case 0: lcd.puts_P(F("LPF")); break;
    case 1: lcd.puts_P(F("SPK")); break;
    case 2: lcd.puts_P(F("HED")); break;
    default: lcd.puts_P(F("BAN")); break;
  }
}

void putSubFilter(int8_t value) {
  switch (value) {
    case 0: lcd.puts_P(F("CLOSE")); break;
    case 1: lcd.puts_P(F("55 Hz")); break;
    case 2: lcd.puts_P(F("85 Hz")); break;
    case 3: lcd.puts_P(F("120Hz")); break;
    default: lcd.puts_P(F("160Hz")); break;
  }
}

void putPhase(int8_t value) { lcd.puts_P(value == 0 ? F("0  ") : F("180")); }

void drawOutput() {
  lcd.setCursor(0, 0);
  lcd.put(selector(smenu3 == 0));
  lcd.puts_P(F("L-SP "));
  lcd.putSigned(lf);
  lcd.padTo(10);
  lcd.put(selector(smenu3 == 1));
  lcd.puts_P(F("R-SP "));
  lcd.putSigned(rf);
  lcd.padTo(cfg::LCD_COLS);

  lcd.setCursor(0, 1);
  lcd.put(selector(smenu3 == 2));
  lcd.puts_P(F("L-PH "));
  lcd.putSigned(lt);
  lcd.padTo(10);
  lcd.put(selector(smenu3 == 3));
  lcd.puts_P(F("R-PH "));
  lcd.putSigned(rt);
  lcd.padTo(cfg::LCD_COLS);

  lcd.setCursor(0, 2);
  lcd.put(selector(smenu3 == 4));
  lcd.puts_P(F("SUBW "));
  lcd.putSigned(sub);
  lcd.padTo(10);
  lcd.put(selector(smenu3 == 5));
  lcd.puts_P(F("OUT  "));
  putSubOutput(sub_out);
  lcd.padTo(cfg::LCD_COLS);

  lcd.setCursor(0, 3);
  lcd.put(selector(smenu3 == 6));
  lcd.puts_P(F("FREQ "));
  putSubFilter(sub_f);
  lcd.padTo(12);
  lcd.put(selector(smenu3 == 7));
  lcd.puts_P(F("PHA "));
  putPhase(faza);
  lcd.padTo(cfg::LCD_COLS);
}

// ---------------------------------------------------------------- menu 5 ----
void adjustNight(int32_t delta) {
  switch (smenu4) {
    case 0: light = wrapI8(light + delta, 0, 1); break;
    case 1: wait_sec = clampI8(wait_sec + delta, cfg::WAIT_MIN, cfg::WAIT_MAX); break;
    default: break;
  }
  settingsMarkDirty();
}

void uiNight() {
  if (takeEncoderSwitch() || irKeyIs(cfg::IR_1)) {
    smenu4 = (int8_t)((smenu4 + 1) % 3);
    redraw = true;
    markActivity();
  } else if (irKeyIs(cfg::IR_2)) {
    smenu4 = (int8_t)((smenu4 + 2) % 3);
    redraw = true;
    markActivity();
  }

  int32_t delta = takeEncoderDelta();
  if (irStep(cfg::IR_3)) ++delta;
  if (irStep(cfg::IR_4)) --delta;
  if (delta != 0) {
    adjustNight(delta);
    redraw = true;
    markActivity();
  }

  if (redraw || secondTick) {
    drawNight();
    bd::sync();
    redraw = false;
  }
}

void drawNight() {
  lcd.setCursor(0, 0);
  lcd.put(selector(smenu4 == 0));
  lcd.puts_P(F("NIGHT BACKLIGHT "));
  lcd.puts_P(light != 0 ? F("ON ") : F("OFF"));
  lcd.padTo(cfg::LCD_COLS);

  lcd.setCursor(0, 1);
  lcd.put(selector(smenu4 == 1));
  lcd.puts_P(F("WAIT MENU (SEC) "));
  lcd.putInt(wait_sec);
  lcd.padTo(cfg::LCD_COLS);

  if (smenu4 == 2) {
    lcd.setCursor(0, 2);
    lcd.puts_P(F("FOR CHANGE POWER OFF"));
    lcd.padTo(cfg::LCD_COLS);
    lcd.setCursor(0, 3);
    lcd.puts_P(F("AND PRESS KEY 'MENU'"));
    lcd.padTo(cfg::LCD_COLS);
  } else {
    drawTimeRows();
  }
}

// --------------------------------------------------- menu 9 (MUTE screen) ---
void drawTimeRows() {
  char buffer[12];
  formatTime(buffer, clockNow);
  lcd.setCursor(0, 2);
  lcd.put(' ');
  lcd.puts(buffer);
  lcd.puts_P(F("  "));
  putDowLong(clockNow.dayOfWeek);
  lcd.padTo(cfg::LCD_COLS);

  formatDate(buffer, clockNow);
  lcd.setCursor(0, 3);
  lcd.put(' ');
  lcd.puts(buffer);
  lcd.puts_P(F("     "));
  putTemperature();
  lcd.put((char)223);
  lcd.put('C');
  lcd.padTo(cfg::LCD_COLS);
}

void drawMuteScreen() {
  lcd.setCursor(8, 0);
  lcd.puts_P(muteBlinkOn ? F("MUTE") : F("    "));
  lcd.padTo(cfg::LCD_COLS);
  drawTimeRows();
}

void uiMuteScreen() {
  if ((nowMs - muteBlinkMs) >= 1000UL) {
    muteBlinkMs = nowMs;
    muteBlinkOn = !muteBlinkOn;
    redraw = true;
  }
  if (redraw || secondTick) {
    drawMuteScreen();
    redraw = false;
  }
}

// =============================================================================
//  Standby
// =============================================================================
void pollStandby() {
  // One key toggles between the big clock and the time / date editor.
  if (takePress(BTN_MENU) || irKeyIs(cfg::IR_5) || irKeyIs(cfg::IR_6)) {
    if (menu == MENU_CLOCK) {
      enterSetTime();
    } else {
      menu = MENU_CLOCK;
      lcd.clear();
      clockSecond = 255;
      redraw = true;
    }
  }

  // The MUTE key only toggles the display backlight in STANDBY (as in v1.17).
  if (takePress(BTN_MUTE) || irKeyIs(cfg::IR_8)) {
    standbyBacklight = !standbyBacklight;
    lcd.backlight(standbyBacklight);
  }

  if (saveMessageVisible) {
    if ((int32_t)(nowMs - saveMessageUntil) >= 0) {
      saveMessageVisible = false;
      lcd.clear();
      clockSecond = 255;
      redraw = true;
    }
    return;
  }

  if (menu == MENU_CLOCK) {
    if (redraw || secondTick) {
      drawBigClock();
      redraw = false;
    }
  } else if (menu == MENU_SETTIME) {
    uiSetTime();
  }
}

void drawBigClock() {
  static const uint8_t kSegments[10][9] PROGMEM = {
      {1, 3, 2, 1, 32, 2, 5, 3, 4},    // 0
      {5, 2, 32, 32, 2, 32, 5, 3, 4},  // 1
      {5, 3, 2, 1, 3, 4, 5, 3, 4},     // 2
      {5, 3, 2, 32, 3, 2, 5, 3, 4},    // 3
      {1, 32, 2, 5, 3, 2, 32, 32, 4},  // 4
      {1, 3, 4, 5, 3, 2, 5, 3, 4},     // 5
      {1, 3, 4, 1, 3, 2, 5, 3, 4},     // 6
      {5, 3, 2, 32, 32, 2, 32, 32, 4}, // 7
      {1, 3, 2, 1, 3, 2, 5, 3, 4},     // 8
      {1, 3, 2, 5, 3, 2, 5, 3, 4},     // 9
  };
  static const uint8_t kColumns[6][3] PROGMEM = {
      {0, 1, 2}, {3, 4, 5}, {7, 8, 9}, {10, 11, 12}, {14, 15, 16}, {17, 18, 19}};

  const uint8_t digits[6] = {(uint8_t)(clockNow.hour / 10), (uint8_t)(clockNow.hour % 10),
                             (uint8_t)(clockNow.minute / 10), (uint8_t)(clockNow.minute % 10),
                             (uint8_t)(clockNow.second / 10), (uint8_t)(clockNow.second % 10)};

  for (uint8_t d = 0; d < 6; ++d) {
    const uint8_t digit = (uint8_t)(digits[d] % 10);
    for (uint8_t row = 0; row < 3; ++row) {
      for (uint8_t c = 0; c < 3; ++c) {
        lcd.setCursor(pgm_read_byte(&kColumns[d][c]), row);
        lcd.put((char)pgm_read_byte(&kSegments[digit][row * 3 + c]));
      }
    }
  }

  lcd.setCursor(6, 0);
  lcd.put(CH_COLON);
  lcd.setCursor(6, 1);
  lcd.put(CH_COLON);
  lcd.setCursor(13, 0);
  lcd.put(CH_COLON);
  lcd.setCursor(13, 1);
  lcd.put(CH_COLON);

  char buffer[12];
  formatDate(buffer, clockNow);
  lcd.setCursor(0, 3);
  lcd.puts(buffer);
  lcd.put(' ');
  putTemperature();
  lcd.put((char)223);
  lcd.put(' ');
  putDowShort(clockNow.dayOfWeek);
  lcd.put(' ');
  lcd.put((char)('0' + (clockNow.dayOfWeek % 8)));
  lcd.padTo(cfg::LCD_COLS);
}

// ------------------------------------------------- menu 11 (time setting) ---
void enterSetTime() {
  setHour = clockNow.hour;
  setMin = clockNow.minute;
  setDate = clockNow.day;
  setMon = clockNow.month;
  setYear = (int16_t)clockNow.year;
  setDow = clockNow.dayOfWeek;
  saveTimeRequested = false;
  smenu5 = 0;
  menu = MENU_SETTIME;
  lcd.clear();
  redraw = true;
}

void adjustSetTime(int32_t delta) {
  switch (smenu5) {
    case 0: setHour = wrapI8((int8_t)setHour + delta, 0, 23); break;
    case 1: setMin = wrapI8((int8_t)setMin + delta, 0, 59); break;
    case 2: setDate = wrapI8((int8_t)setDate + delta, 1, 31); break;
    case 3: setMon = wrapI8((int8_t)setMon + delta, 1, 12); break;
    case 4: setYear = clampI8((int8_t)(setYear - 2000 + delta), cfg::YEAR_MIN - 2000,
                              cfg::YEAR_MAX - 2000) + 2000; break;
    case 5: setDow = wrapI8((int8_t)setDow + delta, 1, 7); break;
    default: saveTimeRequested = true; break;   // "+/-" on the last line confirms
  }
}

void uiSetTime() {
  if (takeEncoderSwitch() || irKeyIs(cfg::IR_1)) {
    smenu5 = (int8_t)((smenu5 + 1) % 7);
    redraw = true;
  } else if (irKeyIs(cfg::IR_2)) {
    smenu5 = (int8_t)((smenu5 + 6) % 7);
    redraw = true;
  }

  int32_t delta = takeEncoderDelta();
  if (irStep(cfg::IR_3)) ++delta;
  if (irStep(cfg::IR_4)) --delta;
  if (delta != 0) {
    adjustSetTime(delta);
    redraw = true;
  }

  if (saveTimeRequested) {
    saveTimeRequested = false;
    saveTime();
    return;
  }

  if (redraw || secondTick) {
    drawSetTime();
    redraw = false;
  }
}

void drawSetTime() {
  lcd.setCursor(0, 0);
  lcd.put(smenu5 == 0 ? CH_CLOCK_ARROW : ' ');
  lcd.puts_P(F("HOUR "));
  lcd.putInt(setHour);
  lcd.padTo(10);
  lcd.put(smenu5 == 1 ? CH_CLOCK_ARROW : ' ');
  lcd.puts_P(F("MINUT "));
  lcd.putInt(setMin);
  lcd.padTo(cfg::LCD_COLS);

  lcd.setCursor(0, 1);
  lcd.put(smenu5 == 2 ? CH_CLOCK_ARROW : ' ');
  lcd.puts_P(F("DATE "));
  lcd.putInt(setDate);
  lcd.padTo(10);
  lcd.put(smenu5 == 3 ? CH_CLOCK_ARROW : ' ');
  lcd.puts_P(F("MONTH "));
  lcd.putInt(setMon);
  lcd.padTo(cfg::LCD_COLS);

  lcd.setCursor(0, 2);
  lcd.put(smenu5 == 4 ? CH_CLOCK_ARROW : ' ');
  lcd.puts_P(F("YEAR "));
  lcd.putInt(setYear);
  lcd.padTo(10);
  lcd.put(smenu5 == 5 ? CH_CLOCK_ARROW : ' ');
  lcd.puts_P(F("WEEKDAY "));
  lcd.putInt(setDow);
  lcd.padTo(cfg::LCD_COLS);

  lcd.setCursor(0, 3);
  if (smenu5 == 6) {
    lcd.put(CH_CLOCK_ARROW);
    lcd.puts_P(F("ENTER '+/-' TO SAVE"));
  } else {
    char buffer[12];
    formatTime(buffer, clockNow);
    lcd.puts(buffer);
    lcd.puts_P(F("  "));
    formatDate(buffer, clockNow);
    lcd.puts(buffer);
  }
  lcd.padTo(cfg::LCD_COLS);
}

void saveTime() {
  const uint8_t lastDay = daysInMonth(setYear, (int8_t)setMon);
  if (setDate > (int16_t)lastDay) setDate = lastDay;
  if (setDate < 1) setDate = 1;

  rtc.setDateTime((uint16_t)setYear, (uint8_t)setMon, (uint8_t)setDate, (uint8_t)setHour,
                  (uint8_t)setMin, 0);
  writeDowRegister((uint8_t)setDow);

  lcd.clear();
  lcd.puts_P(F("TIME AND DATE SAVE!"));
  saveMessageVisible = true;
  saveMessageUntil = millis() + cfg::MESSAGE_MS;   // was delay(2000)
  menu = MENU_CLOCK;
  clockSecond = 255;
  redraw = true;
}
