//need to set serial to 1200 for upload to work

const uint8_t buzz_count = 10; // 0 = infinity

uint8_t dryerBeepsRemaining = 0;
uint8_t washerBeepsRemaining = 0;

const bool DEBUG=false; // Dryer debug: disable frequent output while logging washer
const bool DEBUG_WASHER=true; // Log washer input edges and event decisions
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

constexpr unsigned long washerCooldown = 30000UL;

bool washerFirstEventSeen = false;
bool washerCooldownStarted = false;
unsigned long lastWasherEventTime = 0;

// Record raw A2, raw A3, and the combined (A2 && A3) signal.
// Log before cooldown/alternating-event filtering, so rejected trips are visible.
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
  // On a falling edge, previous_state_ms is the HIGH (trip) duration.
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
    // First observed interval may have started before the board booted.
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
  // Sample both inputs once; log even if the reset button is held.
  const bool washer1NotHome = digitalRead(washerNotHome1Pin);
  const bool washer2NotHome = digitalRead(washerNotHome2Pin);
  const bool newWasherOn = washer1NotHome && washer2NotHome;
  const unsigned long washerNow = millis();

  logWasherSignal(0, washer1NotHome, washerNow);
  logWasherSignal(1, washer2NotHome, washerNow);
  logWasherSignal(2, newWasherOn, washerNow);

  if (!digitalRead(resetPin)) {
    reset();
    return;
  }

  updateDryerSensor();
  updateDryer();
  updateWasher(newWasherOn, washerNow);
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

void updateWasher(bool newWasherOn, unsigned long now){
  bool fallingEdge = washerOn && !newWasherOn;
  washerOn = newWasherOn;

  if (!fallingEdge) return;

  if (washerCooldownStarted &&
      now - lastWasherEventTime < washerCooldown) {
    logWasherDecision(now, "IGNORED_COOLDOWN");
    return;
  }

  lastWasherEventTime = now;
  washerCooldownStarted = true;

  if (!washerFirstEventSeen) {
    washerFirstEventSeen = true;

    logWasherDecision(now, "FIRST_EVENT_IGNORED");

    return;
  }

  washerFirstEventSeen = false;
  washerDone = true;
  washerBeepsRemaining = buzz_count;
  logWasherDecision(now, "BUZZER_TRIGGERED");
  Serial.println("Washer done");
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
