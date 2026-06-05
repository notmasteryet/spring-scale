#include <Arduino.h>
#include <Wire.h>
#include <HX711.h>
#include <VL53L0X.h>
#include <LiquidCrystal.h>
#include "pins.h"

// 20x4 HD44780, 8-bit bus, write-only (RW tied to GND -- PE0 is dead).
LiquidCrystal lcd(LCD_RS, LCD_EN,
                  LCD_D0, LCD_D1, LCD_D2, LCD_D3,
                  LCD_D4, LCD_D5, LCD_D6, LCD_D7);

constexpr uint8_t LCD_COLS = 20;
constexpr uint8_t LCD_ROWS = 4;

// HX711 load cell: calibration factor (raw counts per gram).
constexpr float CALIBRATION_FACTOR = 107.2f;

HX711   scale;
VL53L0X tof;
bool    scaleOk = false;
bool    tofOk   = false;

// ---- Unit modes ----------------------------------------------------------
enum Units : uint8_t { U_G_MM = 0, U_LB_FTIN = 1, U_N_M = 2, U_COUNT = 3 };
const char *const UNIT_LABEL[U_COUNT] = { "g+mm ", "lb+ft", "N+m  " };

// Conversion constants
constexpr float G_PER_LB = 453.59237f;
constexpr float N_PER_G  = 0.00980665f;   // g * (9.80665 / 1000)
constexpr float MM_PER_M = 1000.0f;
constexpr float MM_PER_IN = 25.4f;

// ---- Encoder + button: 1 kHz Timer2 ISR ---------------------------------
// ENC_A=PC0, ENC_B=PC1, BTN=PC2 (active-low w/ pull-ups). A/B swapped for
// desired direction.
static const int8_t ENC_TABLE[16] = {
  0, -1,  1,  0,
  1,  0,  0, -1,
 -1,  0,  0,  1,
  0,  1, -1,  0,
};

volatile long encPosition = 0;     // detent count (4 quarter-steps/detent)
volatile bool buttonEvent = false; // set on debounced press, cleared by loop

ISR(TIMER2_COMPA_vect) {
  uint8_t pinc = PINC;

  static uint8_t prev = 0;
  static int8_t  subStep = 0;
  uint8_t a = (pinc >> PC1) & 1;
  uint8_t b = (pinc >> PC0) & 1;
  uint8_t curr = (a << 1) | b;
  subStep += ENC_TABLE[((prev << 2) | curr) & 0x0F];
  prev = curr;
  if (subStep >= 4)       { encPosition++; subStep = 0; }
  else if (subStep <= -4) { encPosition--; subStep = 0; }

  static uint8_t btnState = 1;
  static uint8_t btnCount = 0;
  uint8_t btn = (pinc >> PC2) & 1;
  if (btn != btnState) {
    if (++btnCount >= 25) {
      btnState = btn;
      btnCount = 0;
      if (btnState == 0) buttonEvent = true;
    }
  } else {
    btnCount = 0;
  }
}

static void startInputTimer() {
  noInterrupts();
  TCCR2A = _BV(WGM21);             // CTC
  TCCR2B = _BV(CS22);             // /64 -> 125 kHz
  OCR2A  = 124;                   // 1000 Hz
  TIMSK2 = _BV(OCIE2A);
  interrupts();
}

static long readEncoder() {
  noInterrupts();
  long v = encPosition;
  interrupts();
  return v;
}

static Units currentUnits() {
  long m = readEncoder() % (long)U_COUNT;
  if (m < 0) m += U_COUNT;
  return (Units)m;
}

// ---- Display helpers -----------------------------------------------------
static void printWeight(Units u, float grams) {
  lcd.setCursor(0, 1);
  lcd.print(F("W: "));
  switch (u) {
    case U_G_MM:    lcd.print(grams,            1); lcd.print(F(" g "));  break;
    case U_LB_FTIN: lcd.print(grams / G_PER_LB, 2); lcd.print(F(" lb")); break;
    case U_N_M:     lcd.print(grams * N_PER_G,  2); lcd.print(F(" N "));  break;
    default: break;
  }
  lcd.print(F("        "));
}

static void printDistance(Units u, uint16_t mm, bool valid) {
  lcd.setCursor(0, 2);
  lcd.print(F("D: "));
  if (!valid) { lcd.print(F("---            ")); return; }

  switch (u) {
    case U_G_MM:                    // grams + millimetres
      lcd.print(mm);
      lcd.print(F(" mm        "));
      break;
    case U_LB_FTIN: {
      float inches = mm / MM_PER_IN;
      int   ft = (int)(inches / 12.0f);
      float in = inches - ft * 12.0f;
      if (ft > 0) { lcd.print(ft); lcd.print(F("ft ")); }
      lcd.print(in, 1);
      lcd.print(F("in        "));
      break;
    }
    case U_N_M:                     // newtons + metres
      lcd.print(mm / MM_PER_M, 3);
      lcd.print(F(" m         "));
      break;
    default: break;
  }
}

void setup() {
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(BTN,   INPUT_PULLUP);

  lcd.begin(LCD_COLS, LCD_ROWS);
  lcd.clear();
  lcd.print(F("Spring Scale"));

  Wire.begin();

  scale.begin(LC_DT, LC_CLK);          // DOUT=PD2, SCK=PD3, gain 128 (ch A)
  scaleOk = scale.wait_ready_timeout(1000);
  if (scaleOk) {
    scale.set_scale(CALIBRATION_FACTOR);
    scale.tare(20);
  }

  tof.setTimeout(500);
  tofOk = tof.init();
  if (tofOk) tof.startContinuous();

  startInputTimer();
}

void loop() {
  if (buttonEvent) {
    buttonEvent = false;
    if (scaleOk) scale.tare(10);
  }

  static uint32_t tLast = 0;
  if (millis() - tLast < 150) return;
  tLast = millis();

  Units u = currentUnits();

  // Title line shows the active unit mode.
  lcd.setCursor(13, 0);
  lcd.print(UNIT_LABEL[u]);

  // Weight (smoothed single sample so the encoder ISR isn't starved).
  static float filteredG = 0.0f;
  if (scaleOk && scale.is_ready())
    filteredG += 0.3f * (scale.get_units(1) - filteredG);
  if (scaleOk) printWeight(u, filteredG);
  else { lcd.setCursor(0, 1); lcd.print(F("W: no cell      ")); }

  // Distance.
  if (tofOk) {
    uint16_t mm = tof.readRangeContinuousMillimeters();
    bool valid = !tof.timeoutOccurred() && mm < 2000;   // ~2 m usable range
    printDistance(u, mm, valid);
  } else {
    lcd.setCursor(0, 2);
    lcd.print(F("D: no sensor   "));
  }

  lcd.setCursor(0, 3);
  lcd.print(F("enc=units btn=tare"));
}
