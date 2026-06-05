#include <Arduino.h>
#include <LiquidCrystal.h>
#include <HX711.h>
#include "pins.h"

// 20x4 HD44780, 8-bit bus, write-only (RW tied to GND -- PE0 is dead).
LiquidCrystal lcd(LCD_RS, LCD_EN,
                  LCD_D0, LCD_D1, LCD_D2, LCD_D3,
                  LCD_D4, LCD_D5, LCD_D6, LCD_D7);

constexpr uint8_t LCD_COLS = 20;
constexpr uint8_t LCD_ROWS = 4;

// Calibration factor from previous experiments (raw counts per gram).
constexpr float CALIBRATION_FACTOR = 107.2f;

HX711 scale;
bool  scaleOk = false;               // true only if an HX711 responded at boot

// ---- Encoder + button: sampled in a 1 kHz Timer2 ISR --------------------
// Encoder ENC_A=PC0, ENC_B=PC1, button BTN=PC2 (all active-low w/ pull-ups).
// Gray-code transition table: index = (prev<<2)|curr, value = -1/0/+1.
static const int8_t ENC_TABLE[16] = {
  0, -1,  1,  0,
  1,  0,  0, -1,
 -1,  0,  0,  1,
  0,  1, -1,  0,
};

volatile long encPosition  = 0;      // detent count (4 quarter-steps/detent)
volatile bool buttonEvent  = false;  // set on a debounced press, cleared by loop

ISR(TIMER2_COMPA_vect) {
  uint8_t pinc = PINC;

  // --- quadrature decode ---
  static uint8_t prev = 0;
  static int8_t  subStep = 0;
  // A/B swapped vs the silk labels to reverse counting direction.
  uint8_t a = (pinc >> PC1) & 1;
  uint8_t b = (pinc >> PC0) & 1;
  uint8_t curr = (a << 1) | b;
  subStep += ENC_TABLE[((prev << 2) | curr) & 0x0F];
  prev = curr;
  if (subStep >= 4)       { encPosition++; subStep = 0; }
  else if (subStep <= -4) { encPosition--; subStep = 0; }

  // --- button debounce (25 stable samples @ 1 kHz = 25 ms) ---
  static uint8_t  btnState = 1;
  static uint8_t  btnCount = 0;
  uint8_t btn = (pinc >> PC2) & 1;
  if (btn != btnState) {
    if (++btnCount >= 25) {
      btnState = btn;
      btnCount = 0;
      if (btnState == 0) buttonEvent = true;   // falling edge = press
    }
  } else {
    btnCount = 0;
  }
}

static void startInputTimer() {
  noInterrupts();
  TCCR2A = _BV(WGM21);             // CTC mode
  TCCR2B = _BV(CS22);              // prescaler /64 -> 8 MHz/64 = 125 kHz
  OCR2A  = 124;                    // 125 kHz / 125 = 1000 Hz
  TIMSK2 = _BV(OCIE2A);
  interrupts();
}

static long readEncoder() {          // atomic read of the volatile long
  noInterrupts();
  long v = encPosition;
  interrupts();
  return v;
}

void setup() {
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(BTN,   INPUT_PULLUP);

  lcd.begin(LCD_COLS, LCD_ROWS);
  lcd.clear();
  lcd.print(F("Spring scale"));

  scale.begin(LC_DT, LC_CLK);          // DOUT=PD2, SCK=PD3, gain 128 (ch A)
  lcd.setCursor(0, 1);
  scaleOk = scale.wait_ready_timeout(1000);
  if (scaleOk) {
    scale.set_scale(CALIBRATION_FACTOR);
    scale.tare(20);
    lcd.print(F("Ready (btn=tare)"));
  } else {
    lcd.print(F("No load cell    "));
  }

  startInputTimer();                   // encoder/button now run on Timer2
}

void loop() {
  if (buttonEvent) {
    buttonEvent = false;
    if (scaleOk) scale.tare(10);
    noInterrupts(); encPosition = 0; interrupts();
  }

  // Periodic display refresh.
  static uint32_t tLast = 0;
  if (millis() - tLast >= 150) {
    tLast = millis();

    if (scaleOk && scale.is_ready()) {
      static float filtered = 0.0f;
      filtered += 0.3f * (scale.get_units(1) - filtered);
      lcd.setCursor(0, 2);
      lcd.print(F("wt: "));
      lcd.print(filtered, 1);
      lcd.print(F(" g        "));
    }

    lcd.setCursor(0, 3);
    lcd.print(F("enc: "));
    lcd.print(readEncoder());
    lcd.print(F("        "));
  }
}
