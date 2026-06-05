#pragma once
// Pin assignments for the spring-scale board (custom ATmega328PB, MiniCore).
//
// Values are MiniCore "pb-variant" Arduino pin numbers (see
// variants/pb-variant/pins_arduino.h). Comments give the AVR port pin and
// the physical DIP/TQFP pin number from the schematic (U1).
//
//   net      port  chip   net      port  chip
//   ----     ----  ----   ----     ----  ----
//   D_0      PB6     7     D_RW     PE0     3
//   D_1      PB7     8     D_EN     PE1     6
//   D_2      PD5     9     D_Reg    PD4     2
//   D_3      PD6    10     ENCA     PC0    23
//   D_4      PD7    11     ENCB     PC1    24
//   D_5      PB0    12     BTN      PC2    25
//   D_6      PB1    13     INT      PC3    26
//   D_7      PB2    14     LC_DT    PD2    32
//   MOSI     PB3    15     LC_CLK   PD3     1
//   MISO     PB4    16     SDA      PC4    27
//   SCK      PB5    17     SCL      PC5    28

// ---- HD44780 character LCD, 8-bit parallel bus ----
// NOTE: PE0 is unusable on this board -- it is hard-shorted to Vcc (stuck high,
// cannot be driven low; verified with a static pin test). The LCD's RW line is
// therefore tied directly to GND (write-only) instead of being driven by the
// MCU, and LCD_RW is intentionally omitted from the LiquidCrystal constructor.
// Do not assign anything to PE0 (pin 23).
constexpr uint8_t LCD_RS = 4;   // D_Reg  PD4 (register select)
constexpr uint8_t LCD_EN = 24;  // D_EN   PE1 (enable strobe)
// LCD_RW (PE0, pin 23) -- NOT USED; LCD RW pin wired to GND.

constexpr uint8_t LCD_D0 = 20;  // D_0    PB6 (XTAL1, free on internal osc)
constexpr uint8_t LCD_D1 = 21;  // D_1    PB7 (XTAL2, free on internal osc)
constexpr uint8_t LCD_D2 = 5;   // D_2    PD5
constexpr uint8_t LCD_D3 = 6;   // D_3    PD6
constexpr uint8_t LCD_D4 = 7;   // D_4    PD7
constexpr uint8_t LCD_D5 = 8;   // D_5    PB0
constexpr uint8_t LCD_D6 = 9;   // D_6    PB1
constexpr uint8_t LCD_D7 = 10;  // D_7    PB2

// ---- HX711 load-cell amplifier ----
constexpr uint8_t LC_DT  = 2;   // PD2 (DOUT)
constexpr uint8_t LC_CLK = 3;   // PD3 (PD_SCK)

// ---- Rotary encoder + push button ----
constexpr uint8_t ENC_A = 14;   // PC0 (A0)
constexpr uint8_t ENC_B = 15;   // PC1 (A1)
constexpr uint8_t BTN   = 16;   // PC2 (A2)

// ---- Misc ----
constexpr uint8_t PIN_INT = 17; // PC3 (A3) external interrupt input

// ---- Buses (default MiniCore peripheral pins; listed for reference) ----
// I2C : SDA PC4 (18, A4), SCL PC5 (19, A5)
// SPI : MOSI PB3 (11), MISO PB4 (12), SCK PB5 (13)
