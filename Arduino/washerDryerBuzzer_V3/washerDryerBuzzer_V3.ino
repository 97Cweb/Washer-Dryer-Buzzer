//need to set serial to 1200 for upload to work

const uint8_t buzz_count = 10; // 0 = infinity

uint8_t dryerBeepsRemaining = 0;
uint8_t washerBeepsRemaining = 0;

const bool DEBUG=false; // Dryer debug output
const bool DEBUG_WASHER=true; // Washer input edges and decisions
const int dryerSensorPin = A1;
const int washerNotHome1Pin = A2;
const int washerNotHome2Pin = A3;
const int resetPin = A4;
const int speakerPin = 5;

bool dryerOn=false;
bool washerOn = false;
bool dryerDone = false;
bool washerDone = false;


// One-bin DFT at 60 Hz, sampled at 240 Hz.
constexpr uint8_t dftLength = 4;
// constexpr uint8_t dftLength = 8;
// constexpr uint8_t dftLength = 16;
static_assert(dftLength == 4 || dftLength == 8 || dftLength == 16,
              "Choose 4, 8 or 16 samples");
constexpr uint8_t cyclesPerBlock = dftLength / 4;
constexpr uint8_t blocksPerReport = 48 / dftLength; // 200 ms
constexpr uint32_t dryerAmplitudeThreshold = 100; // ADC counts, UNCALIBRATED CHANGE ME /* TODO */
constexpr uint32_t dryerPowerThreshold = 4 * dryerAmplitudeThreshold * dryerAmplitudeThreshold;

// Used only by the timer ISR.
uint8_t sampleIndex = 0;
int32_t dftReal = 0, dftImag = 0;
uint32_t blockPowerSum = 0;
uint8_t blockCount = 0;

// ISR-to-loop mailbox: newest completed 200 ms measurement.
volatile uint32_t dryerPower = 0;
volatile bool dryerPowerReady = false;
bool dryerReadingReady = false;
bool latestDryerState = false;

void startDryerTimer() {
  // SAMD21 TC4; TC5 is reserved for Arduino tone().
  PM->APBCMASK.reg |= PM_APBCMASK_TC4;
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_CLKEN | GCLK_CLKCTRL_GEN_GCLK0 |
                      GCLK_CLKCTRL_ID(GCM_TC4_TC5);
  while (GCLK->STATUS.bit.SYNCBUSY) {}

  TC4->COUNT16.CTRLA.reg = TC_CTRLA_SWRST;
  while (TC4->COUNT16.STATUS.bit.SYNCBUSY || TC4->COUNT16.CTRLA.bit.SWRST) {}
  TC4->COUNT16.CTRLA.reg = TC_CTRLA_MODE_COUNT16 |
                         TC_CTRLA_WAVEGEN_MFRQ | TC_CTRLA_PRESCALER_DIV4;
  while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}
  TC4->COUNT16.CC[0].reg = 49999; // 48 MHz / 4 / 50000 = 240 Hz
  while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}
  TC4->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;
  TC4->COUNT16.INTENSET.reg = TC_INTENSET_MC0;
  NVIC_ClearPendingIRQ(TC4_IRQn);
  NVIC_SetPriority(TC4_IRQn, 2); // allow tone ISR to preempt ADC reading
  NVIC_EnableIRQ(TC4_IRQn);
  TC4->COUNT16.CTRLA.bit.ENABLE = 1;
  while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}
}

void TC4_Handler() {
  if (!TC4->COUNT16.INTFLAG.bit.MC0) return;
  TC4->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;
  const int32_t x = analogRead(dryerSensorPin);

  switch (sampleIndex & 3) {
    case 0: dftReal += x; break;
    case 1: dftImag -= x; break;
    case 2: dftReal -= x; break;
    case 3: dftImag += x; break;
  }
  if (++sampleIndex == dftLength) {
    // Normalize to the power scale of the 4-sample DFT.
    blockPowerSum += (dftReal * dftReal + dftImag * dftImag) /
                     (cyclesPerBlock * cyclesPerBlock);
    sampleIndex = 0;
    dftReal = dftImag = 0;
    if (++blockCount == blocksPerReport) {
      dryerPower = blockPowerSum / blocksPerReport;
      dryerPowerReady = true;
      blockPowerSum = 0;
      blockCount = 0;
    }
  }
}

// Genuine LOW pulses measured 640-646 ms; interference measured 0-2 ms.
constexpr unsigned long washerMinTripDuration = 300UL;

bool washerTripPending = false;
unsigned long washerTripStart = 0;
uint8_t washerTripSensor = 0; // 1 = A2 LOW, 2 = A3 LOW

// Log raw A2, raw A3 and the combined A2 && A3 signal.
const char* const washerSignalNames[] = {"A2", "A3", "BOTH"};
bool washerLogInitialized[3] = {};
bool washerLoggedState[3] = {};
bool washerFirstInterval[3] = {true, true, true};
unsigned long washerStateSince[3] = {};

void logWasherSignal(uint8_t index, bool state, unsigned long now) {
  if (!DEBUG_WASHER) return;

  const bool first = !washerLogInitialized[index];
  if (!first && state == washerLoggedState[index]) return;

  // CSV: WASHER,time_ms,signal,new_state,previous_state_ms,event
  // On a rising edge, previous_state_ms is the LOW (trip) duration.
  Serial.print("WASHER,");
  Serial.print(now);
  Serial.print(",");
  Serial.print(washerSignalNames[index]);
  Serial.print(",");
  Serial.print(state ? "HIGH" : "LOW");
  Serial.print(",");
  if (!first) Serial.print(now - washerStateSince[index]);
  Serial.print(",");
  if (first) {
    Serial.println("INIT");
  } else if (washerFirstInterval[index]) {
    Serial.println("FIRST_EDGE");
    washerFirstInterval[index] = false;
  } else {
    Serial.println(state ? "RISE" : "FALL");
  }

  washerLogInitialized[index] = true;
  washerLoggedState[index] = state;
  washerStateSince[index] = now;
}

void logWasherDecision(unsigned long now, const char* decision) {
  if (!DEBUG_WASHER) return;
  Serial.print("WASHER_DECISION,");
  Serial.print(now);
  Serial.print(",");
  Serial.println(decision);
}

void triggerWasher(unsigned long now) {
  washerTripPending = false; // Do not trigger again until both inputs return HIGH.
  washerDone = true;
  washerBeepsRemaining = buzz_count;
  logWasherDecision(now, "BUZZER_TRIGGERED");
  Serial.println("Washer done");
}

unsigned long lastBeepTime = 0;
const unsigned long beepDuration = 2000;
const unsigned long beepInterval = 4000;

bool beepWasherNext = true;

  
void setup(){
  Serial.begin(9600);

  pinMode(washerNotHome1Pin, INPUT);
  pinMode(washerNotHome2Pin, INPUT);
  pinMode(resetPin,INPUT_PULLUP);

  analogReadResolution(10);
  analogRead(dryerSensorPin); // initialize ADC before enabling interrupt
  startDryerTimer();

  Serial.println("Start");
  if (DEBUG_WASHER) {
    Serial.println("WASHER,time_ms,signal,new_state,previous_state_ms,event");
    Serial.println("WASHER_DECISION,time_ms,decision");
  }

}
void loop() {
  const bool washer1NotHome = digitalRead(washerNotHome1Pin);
  const bool washer2NotHome = digitalRead(washerNotHome2Pin);
  const bool newWasherOn = washer1NotHome && washer2NotHome;
  const unsigned long washerNow = millis();

  logWasherSignal(0, washer1NotHome, washerNow);
  logWasherSignal(1, washer2NotHome, washerNow);
  logWasherSignal(2, newWasherOn, washerNow);

  if (!digitalRead(resetPin)) {
    // Acknowledge/cancel a pending trip without re-triggering on a held LOW.
    washerTripPending = false;
    washerOn = newWasherOn;
    reset();
    return;
  }

  updateDryerSensor();
  updateDryer();
  updateWasher(washer1NotHome, washer2NotHome, washerNow);
  updateBeeper();
}


void updateBeeper(){
  unsigned long now = millis();

  if (!washerDone && !dryerDone) return;

  if (now - lastBeepTime < beepInterval) return;

  bool playWasher = washerDone &&
                    (!dryerDone || beepWasherNext);

  if (washerDone && dryerDone){
    beepWasherNext = !beepWasherNext;
  }

  if (playWasher){
    tone(speakerPin, 640, beepDuration);

    if (buzz_count != 0){
      if (--washerBeepsRemaining == 0){
        reset();
      }
    }
  }
  else{
    tone(speakerPin, 512, beepDuration);

    if (buzz_count != 0){
      if (--dryerBeepsRemaining == 0){
        reset();
      }
    }
  }

  lastBeepTime = now;
}

void updateDryerSensor() {
  // Copy the mailbox atomically; never print inside the ISR.
  noInterrupts();
  const bool ready = dryerPowerReady;
  const uint32_t power = dryerPower;
  dryerPowerReady = false;
  interrupts();
  if (!ready) return;

  latestDryerState = power > dryerPowerThreshold;
  dryerReadingReady = true;
  if (DEBUG) {
    Serial.print("60 Hz power: ");
    Serial.println(power);
  }
}

void updateDryer() {
  if (!dryerReadingReady) {
    return;
  }

  dryerReadingReady = false;

  bool newDryerOn = latestDryerState;

  if (DEBUG) {
    Serial.println("Dryer " + String(newDryerOn));
  }

  if (dryerOn && !newDryerOn) {
    dryerDone = true;
    dryerBeepsRemaining = buzz_count;
  }

  dryerOn = newDryerOn;
}

void updateWasher(bool washer1NotHome, bool washer2NotHome, unsigned long now) {
  const bool newWasherOn = washer1NotHome && washer2NotHome;
  const bool fallingEdge = washerOn && !newWasherOn;
  washerOn = newWasherOn;

  if (newWasherOn) {
    // Rearm when both sensors are HIGH. If a pending pulse ended between
    // loop calls, classify it using the observed LOW duration.
    if (washerTripPending) {
      if (now - washerTripStart >= washerMinTripDuration) {
        triggerWasher(now);
      } else {
        washerTripPending = false;
        logWasherDecision(now, "IGNORED_SHORT_PULSE");
      }
    }
    return;
  }

  // Only one sensor should be LOW at a time.
  if (!washer1NotHome && !washer2NotHome) {
    if (fallingEdge || washerTripPending) {
      logWasherDecision(now, "IGNORED_BOTH_LOW");
    }
    washerTripPending = false;
    return;
  }

  const uint8_t lowSensor = washer1NotHome ? 2 : 1;

  if (fallingEdge) {
    washerTripStart = now;
    washerTripSensor = lowSensor;
    washerTripPending = true;
  }

  if (!washerTripPending) return;

  // Reject a change of active sensor without a return to both HIGH.
  if (lowSensor != washerTripSensor) {
    washerTripPending = false;
    logWasherDecision(now, "IGNORED_SENSOR_CHANGE");
    return;
  }

  if (now - washerTripStart >= washerMinTripDuration) {
    triggerWasher(now);
  }
}

void reset() {
  dryerDone = false;
  washerDone = false;

  dryerBeepsRemaining = 0;
  washerBeepsRemaining = 0;


  noTone(speakerPin);
  Serial.println("reset");
  lastBeepTime = millis();
  beepWasherNext = true;
}
