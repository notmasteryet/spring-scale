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

// Calibration factor from previous experiments (raw counts per unit weight).
constexpr float CALIBRATION_FACTOR = 107.2f;

HX711 scale;

void setup() {
  lcd.begin(LCD_COLS, LCD_ROWS);
  lcd.clear();
  lcd.print(F("Spring scale"));

  scale.begin(LC_DT, LC_CLK);          // DOUT=PD2, SCK=PD3, gain 128 (ch A)
  lcd.setCursor(0, 1);
  if (!scale.wait_ready_timeout(1000)) {
    lcd.print(F("HX711 not found!"));
    return;
  }

  scale.set_scale(CALIBRATION_FACTOR); // calibrated units from get_units()
  lcd.print(F("Taring..."));
  scale.tare(20);                      // zero using 20 samples
  lcd.setCursor(0, 1);
  lcd.print(F("Ready           "));
}

void loop() {
  if (!scale.is_ready()) return;

  float weight = scale.get_units(5);   // averaged, calibrated weight
  long  raw    = scale.read();         // single raw reading for reference

  lcd.setCursor(0, 2);
  lcd.print(F("wt: "));
  lcd.print(weight, 1);
  lcd.print(F(" g        "));

  lcd.setCursor(0, 3);
  lcd.print(F("raw: "));
  lcd.print(raw);
  lcd.print(F("        "));

  delay(150);
}
