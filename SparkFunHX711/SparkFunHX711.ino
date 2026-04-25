/*
 Alamatheia Thrust Stand
 By: Colin Runnion
 Arbiter Industries
 Date: March 15, 2026
*/ 

// 3-24-26 added functionality for RPM sensor

#include "HX711.h"

#define DOUT  3
#define CLK  2
const uint8_t syncPin = A0;   // any available pin
const uint8_t rpmPin = 4;     // Hobbywing white RPM signal wire
const bool rpmUsePullup = true;
const float rpmPulsesPerRevolution = 1.0f; // Adjust if your sensor outputs >1 pulse per shaft rev
const unsigned long rpmSignalTimeoutMs = 250;
const unsigned long rpmMinPulseSpacingUs = 120;
const unsigned long rpmMaxPulseSpacingUs = 200000;
const float rpmFilterAlpha = 0.25f;

bool lastSync = false;
bool lastRpmState = false;
bool rpmUseInterrupt = false;
bool rpmFilterInitialized = false;
volatile unsigned long lastRpmEdgeUs = 0;
volatile unsigned long rpmLastPeriodUs = 0;
volatile unsigned long rpmSampleCounter = 0;
unsigned long rpmSeenSampleCounter = 0;
float rpmEstimate = 0.0f;
float rpmFiltered = 0.0f;

HX711 scale;

float calibration_factor = -400; //-9050 worked for my 440lb max scale setup
long zero_factor = 0;
long latest_raw_counts = 0;
float latest_grams = 0.0f;
bool latest_sample_valid = false;

void onRpmPulse() {
  unsigned long nowUs = micros();
  unsigned long dtUs = nowUs - lastRpmEdgeUs;

  if (lastRpmEdgeUs != 0 && dtUs >= rpmMinPulseSpacingUs && dtUs <= rpmMaxPulseSpacingUs) {
    rpmLastPeriodUs = dtUs;
    rpmSampleCounter++;
  }
  lastRpmEdgeUs = nowUs;
}

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
ISR(PCINT2_vect) {
  static uint8_t lastPortD = 0;
  uint8_t nowPortD = PIND;
  const uint8_t rpmMask = _BV(PD4); // Arduino D4 on ATmega328P
  bool rising = ((lastPortD & rpmMask) == 0) && ((nowPortD & rpmMask) != 0);
  if (rising) {
    onRpmPulse();
  }
  lastPortD = nowPortD;
}
#endif

void pollRpmPulseIfNeeded() {
  if (rpmUseInterrupt) {
    return;
  }

  bool rpmState = (digitalRead(rpmPin) == HIGH);
  if (rpmState && !lastRpmState) {
    onRpmPulse();
  }
  lastRpmState = rpmState;
}

void updateRpmEstimate() {
  // In polling mode, we still watch edges each loop, but for 100-1000Hz you
  // should stay in an interrupt mode for best accuracy.
  pollRpmPulseIfNeeded();

  unsigned long periodUsSnapshot;
  unsigned long sampleCounterSnapshot;
  unsigned long lastEdgeUsSnapshot;
  noInterrupts();
  periodUsSnapshot = rpmLastPeriodUs;
  sampleCounterSnapshot = rpmSampleCounter;
  lastEdgeUsSnapshot = lastRpmEdgeUs;
  interrupts();

  if (sampleCounterSnapshot != rpmSeenSampleCounter && periodUsSnapshot > 0 && rpmPulsesPerRevolution > 0.0f) {
    rpmSeenSampleCounter = sampleCounterSnapshot;
    float freqHz = 1000000.0f / (float)periodUsSnapshot;
    float rpmInstant = (freqHz * 60.0f) / rpmPulsesPerRevolution;
    if (!rpmFilterInitialized) {
      rpmFiltered = rpmInstant;
      rpmFilterInitialized = true;
    } else {
      rpmFiltered = (rpmFilterAlpha * rpmInstant) + ((1.0f - rpmFilterAlpha) * rpmFiltered);
    }
    rpmEstimate = rpmFiltered;
    return;
  }

  if ((lastEdgeUsSnapshot == 0) || ((micros() - lastEdgeUsSnapshot) > (rpmSignalTimeoutMs * 1000UL))) {
    rpmEstimate = 0.0f;
    rpmFiltered = 0.0f;
    rpmFilterInitialized = false;
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("HX711 serial data stream for Amaltheia Thrust Stand");
  pinMode(syncPin, INPUT);   // or INPUT_PULLUP depending on wiring
  if (rpmUsePullup) {
    pinMode(rpmPin, INPUT_PULLUP);
  } else {
    pinMode(rpmPin, INPUT);
  }
  scale.begin(DOUT, CLK);
  scale.set_scale();
  scale.tare(); //Reset the scale to 0

  zero_factor = scale.read_average(); //Get a baseline reading
  Serial.print("Zero factor: "); //This can be used to remove the need to tare the scale. Useful in permanent scale projects.
  Serial.println(zero_factor);
  scale.set_scale(calibration_factor); //Adjust to this calibration factor

  int rpmInterrupt = digitalPinToInterrupt(rpmPin);
  if (rpmInterrupt != NOT_AN_INTERRUPT) {
    attachInterrupt(rpmInterrupt, onRpmPulse, RISING);
    rpmUseInterrupt = true;
    Serial.println("RPM_MODE,INTERRUPT");
  } else {
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
    // D4 has pin-change interrupt support on classic AVR boards (Uno/Nano).
    if (rpmPin == 4) {
      PCICR |= _BV(PCIE2);
      PCMSK2 |= _BV(PCINT20);
      rpmUseInterrupt = true;
      Serial.println("RPM_MODE,PCINT");
    } else
#endif
    {
      lastRpmState = (digitalRead(rpmPin) == HIGH);
      rpmUseInterrupt = false;
      Serial.println("RPM_MODE,POLLING");
    }
  }

  Serial.print("ARD_READY,");
  Serial.print(zero_factor);
  Serial.print(",");
  Serial.println(calibration_factor, 3);
}

void loop() {
  updateRpmEstimate();

  // Non-blocking load-cell sampling: update cached value only when ready.
  if (scale.is_ready()) {
    latest_raw_counts = scale.read();
    if (calibration_factor != 0.0f) {
      latest_grams = ((float)(latest_raw_counts - zero_factor)) / calibration_factor;
    } else {
      latest_grams = 0.0f;
    }
    latest_sample_valid = true;
  }

  bool s = digitalRead(syncPin);
  if (s && !lastSync) {
    float grams = latest_grams;
    long raw_counts = latest_raw_counts;
    if (!latest_sample_valid) {
      grams = 0.0f;
      raw_counts = zero_factor;
    }
    Serial.print("ARD,");
    Serial.print(grams, 3);
    Serial.print(",");
    Serial.print(raw_counts);
    Serial.print(",");
    Serial.print(zero_factor);
    Serial.print(",");
    Serial.print(calibration_factor, 3);
    Serial.print(",");
    Serial.print((long)rpmEstimate);
    Serial.println();
  }
  lastSync = s;
  
  int temp = Serial.read();
  if (temp == 't' || temp == 'T') {
    scale.tare();
    zero_factor = scale.read_average();
    latest_raw_counts = zero_factor;
    latest_grams = 0.0f;
    latest_sample_valid = true;
    Serial.println("ARD_TARED");
  }
}
