#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <LiquidCrystal.h>
#include "pins.h"

// 20x4 HD44780, 8-bit bus, write-only (RW tied to GND -- PE0 is dead).
LiquidCrystal lcd(LCD_RS, LCD_EN,
                  LCD_D0, LCD_D1, LCD_D2, LCD_D3,
                  LCD_D4, LCD_D5, LCD_D6, LCD_D7);

VL53L0X tof;
bool    tofOk = false;

void setup() {
  lcd.begin(20, 4);
  lcd.clear();
  lcd.print(F("VL53L0X range"));

  Wire.begin();
  tof.setTimeout(500);
  tofOk = tof.init();                 // I2C addr 0x29

  lcd.setCursor(0, 1);
  if (!tofOk) {
    lcd.print(F("init failed"));
    return;
  }
  tof.startContinuous();             // back-to-back ranging
  lcd.print(F("ranging..."));
}

void loop() {
  if (!tofOk) return;

  uint16_t mm = tof.readRangeContinuousMillimeters();

  lcd.setCursor(0, 2);
  if (tof.timeoutOccurred()) {
    lcd.print(F("timeout         "));
  } else {
    lcd.print(F("dist: "));
    lcd.print(mm);
    lcd.print(F(" mm        "));
  }

  delay(50);
}
