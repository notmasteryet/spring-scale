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
const char *const UNIT_LABEL[U_COUNT] = { "g+mm ", "lb+in", "N+m  " };

// Conversion constants
constexpr float G_PER_LB  = 453.59237f;
constexpr float N_PER_G   = 0.00980665f;   // g * (9.80665 / 1000)
constexpr float MM_PER_M  = 1000.0f;
constexpr float MM_PER_IN = 25.4f;
constexpr int16_t DIST_OFFSET_MM = 10;    // subtract sensor mounting offset
// spring constant k: N/m -> display units
constexpr float KGMM_FROM_NM  = 0.1019716f;   // gram-force per mm
constexpr float KLBIN_FROM_NM = 0.00571015f;  // pound-force per inch

// ---- Spring constant estimation (Hooke's law: k = dF/dx) -----------------
// Stable (force, position) points are captured automatically when the reading
// settles after movement, stored in a rolling buffer; k is the least-squares
// slope of F vs x over the buffer.
constexpr uint8_t KBUF_SIZE = 5;
float   bufF[KBUF_SIZE];        // force, N
float   bufX[KBUF_SIZE];        // position, m
uint8_t bufCount = 0;           // valid entries (<= KBUF_SIZE)
uint8_t bufHead  = 0;           // next write index (ring)
float   kEst = 0.0f;            // estimated spring constant, N/m
bool    kValid = false;
bool    atRest = false;         // true while currently settled
uint8_t captureFlash = 0;       // refresh cycles left to blink after a capture
uint8_t lastWriteIdx = 0;       // buffer slot most recently written

// Auto-capture tuning.
constexpr float   W_STABLE_TOL = 20.0f;  // grams: weight within this = frozen
constexpr uint8_t STABLE_CYCLES = 6;     // ~6 * 150 ms = ~0.9 s frozen
constexpr float   MIN_CAPTURE_G = 50.0f; // ignore stable points below this load
constexpr float   MIN_K_SPREAD_M = 0.005f; // need >=5 mm position spread for k

// ---- Encoder + button: 1 kHz Timer2 ISR ---------------------------------
// ENC_A=PC0, ENC_B=PC1, BTN=PC2 (active-low w/ pull-ups). A/B swapped for
// desired direction.
static const int8_t ENC_TABLE[16] = {
  0, -1,  1,  0,
  1,  0,  0, -1,
 -1,  0,  0,  1,
  0,  1, -1,  0,
};

volatile long encPosition = U_LB_FTIN;  // start on lb+ft mode (default)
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
    case U_LB_FTIN:                 // inches only
      lcd.print(mm / MM_PER_IN, 1);
      lcd.print(F(" in        "));
      break;
    case U_N_M:                     // newtons + metres
      lcd.print(mm / MM_PER_M, 3);
      lcd.print(F(" m         "));
      break;
    default: break;
  }
}

// Hybrid: require enough position spread, then least-squares slope of F vs x
// over all buffered points (averages out a single bad reading).
static void recomputeK() {
  kValid = false;
  if (bufCount < 2) return;

  // Position spread gate (widest baseline).
  float xmin = bufX[0], xmax = bufX[0];
  for (uint8_t i = 1; i < bufCount; i++) {
    if (bufX[i] < xmin) xmin = bufX[i];
    if (bufX[i] > xmax) xmax = bufX[i];
  }
  if (xmax - xmin < MIN_K_SPREAD_M) return;     // not enough spread yet

  // Least-squares slope over all points.
  float sx = 0, sf = 0;
  for (uint8_t i = 0; i < bufCount; i++) { sx += bufX[i]; sf += bufF[i]; }
  float mx = sx / bufCount, mf = sf / bufCount;
  float num = 0, den = 0;
  for (uint8_t i = 0; i < bufCount; i++) {
    float dx = bufX[i] - mx;
    num += dx * (bufF[i] - mf);
    den += dx * dx;
  }
  if (den > 1e-9f) { kEst = fabs(num / den); kValid = true; }
}

// Add a settled (grams, mm) point to the rolling buffer and refit k.
static void recordPoint(float grams, uint16_t mm) {
  bufF[bufHead] = grams * N_PER_G;
  bufX[bufHead] = mm / MM_PER_M;
  lastWriteIdx = bufHead;
  bufHead = (bufHead + 1) % KBUF_SIZE;
  if (bufCount < KBUF_SIZE) bufCount++;
  captureFlash = 6;              // blink the just-written slot for ~6 refreshes
  recomputeK();
}

// Print k on line 3 in the current mode's units (or status if not ready).
static void printK(Units u) {
  lcd.setCursor(0, 3);
  if (kValid) {
    lcd.print(F("k: "));
    switch (u) {
      case U_G_MM:    lcd.print(kEst * KGMM_FROM_NM,  2); lcd.print(F(" g/mm")); break;
      case U_LB_FTIN: lcd.print(kEst * KLBIN_FROM_NM, 3); lcd.print(F(" lb/in")); break;
      case U_N_M:     lcd.print(kEst, 1);                 lcd.print(F(" N/m")); break;
      default: break;
    }
    lcd.print(F("   "));
  } else {
    lcd.print(F("k: ---          "));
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
  Units u = currentUnits();

  if (buttonEvent) {            // button tares
    buttonEvent = false;
    if (scaleOk) scale.tare(10);
  }

  static uint32_t tLast = 0;
  if (millis() - tLast < 150) return;
  tLast = millis();

  // Clear once when the mode changes so layouts don't overlap.
  static Units lastU = U_COUNT;
  if (u != lastU) { lcd.clear(); lastU = u; }

  // Smoothed weight in grams (single sample so the encoder ISR isn't starved).
  static float filteredG = 0.0f;
  if (scaleOk && scale.is_ready())
    filteredG += 0.3f * (scale.get_units(1) - filteredG);

  // Distance sample.
  uint16_t mm = 0;
  bool distValid = false;
  if (tofOk) {
    uint16_t raw = tof.readRangeContinuousMillimeters();
    distValid = !tof.timeoutOccurred() && raw < 2000;    // ~2 m usable range
    mm = (raw > DIST_OFFSET_MM) ? raw - DIST_OFFSET_MM : 0;   // apply offset
  }

  // ---- Auto-capture: weight freezes within W_STABLE_TOL, average distance ----
  static float    refG = 0;              // weight reference for the freeze test
  static uint8_t  stableCount = 0;
  static bool     armed = false;         // movement seen since last capture
  static float    gSum = 0;              // weight accumulated during freeze
  static uint16_t gN = 0;                // weight samples
  static long     distSum = 0;           // distance accumulated during freeze
  static uint16_t distN = 0;             // valid distance samples
  if (scaleOk && tofOk) {
    if (fabs(filteredG - refG) > W_STABLE_TOL) {     // weight moving: re-arm
      refG = filteredG;
      stableCount = 0;
      armed = true;
      atRest = false;
      gSum = 0; gN = 0; distSum = 0; distN = 0;
    } else if (armed) {                              // weight frozen: accumulate
      gSum += filteredG; gN++;
      if (distValid) { distSum += mm; distN++; }
      if (stableCount < STABLE_CYCLES) stableCount++;
      if (stableCount >= STABLE_CYCLES) {
        atRest = true;
        float avgG = gN ? gSum / gN : 0.0f;
        if (avgG >= MIN_CAPTURE_G && distN > 0)      // real load, valid distance
          recordPoint(avgG, (uint16_t)(distSum / distN));
        armed = false;                  // require movement before next capture
      }
    }
  }

  // ---- Display ----
  // Line 0: unit label (left) + captured-point indicator right-aligned.
  lcd.setCursor(0, 0);
  lcd.print(UNIT_LABEL[u]);
  if (bufCount == 0) {
    lcd.print(F(" vary the load "));
  } else {
    lcd.print(F("          "));     // clear cols 5..14, push markers right
    bool blinkOn = (captureFlash > 0) && (captureFlash & 1);
    for (uint8_t i = 0; i < KBUF_SIZE; i++) {
      if (i >= bufCount)                               lcd.write('-');
      else if (i == lastWriteIdx && blinkOn)           lcd.write((uint8_t)0xFF);
      else                                             lcd.write('*');
    }
    if (captureFlash > 0) captureFlash--;
  }

  if (scaleOk) printWeight(u, filteredG);
  else { lcd.setCursor(0, 1); lcd.print(F("W: no cell      ")); }

  if (tofOk) printDistance(u, mm, distValid);
  else { lcd.setCursor(0, 2); lcd.print(F("D: no sensor   ")); }

  printK(u);
}
