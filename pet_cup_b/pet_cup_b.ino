#include <WiFi.h>
#include <WebServer.h>
#include <cstring>

// Fill these in locally. Do not commit real credentials.
static const char WIFI_SSID[] = "8harts8@unifi";
static const char WIFI_PASSWORD[] = "REPLACE_WITH_ROUTER_PASSWORD";
static constexpr char AP_SSID[] = "PET-CUP-B";
static constexpr char AP_PASSWORD[] = "REPLACE_AP_PASSWORD";  // >= 8 chars

// ---- GPIO map (unchanged from the confirmed hardware) ----
static constexpr uint8_t RELAY_PINS[4] = {16, 17, 18, 19};  // active LOW
static constexpr uint8_t START_PIN = 21;                     // active LOW
static constexpr uint8_t HOME_PINS[4] = {32, 34, 36, 22};
static constexpr uint8_t EXT_PINS[4] = {33, 35, 39, 23};
static constexpr uint8_t UV_PIN = 27;

static constexpr uint32_t INPUT_DEBOUNCE_MS = 35;
static constexpr uint32_t MOVE_TIMEOUT_MS = 10000;   // per cylinder travel
static constexpr uint32_t STEP_TIMEOUT_MS = 15000;   // per automatic step (backstop)
// Power-on sampling: every input is read every 10 ms; INPUT_STABLE needs 30 identical consecutive reads (300 ms).
static constexpr uint32_t SAMPLE_PERIOD_MS = 10;
static constexpr uint16_t STABLE_SAMPLES = 30;
static constexpr uint32_t INIT_MIN_MS = 500;
static constexpr bool AUTO_VERIFY_ON_BOOT = true;    // automatic trial run after power-on homing
static constexpr uint32_t AUTO_VERIFY_DELAY_MS = 3000;  // pause after stable HOME before cylinders move
static constexpr uint32_t INIT_WINDOW_MS = 3000;     // inputs still unstable after this => INPUT_UNSTABLE fault
static constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 10000;
static constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 25000;
static constexpr uint32_t WIFI_STATUS_LOG_INTERVAL_MS = 5000;
static constexpr uint32_t UV_PWM_HZ = 1000;
static constexpr uint8_t UV_PWM_BITS = 8;
static constexpr uint16_t UV_PWM_MAX = 255;
static constexpr uint8_t K1 = 0;
static constexpr uint8_t K2 = 1;
static constexpr uint8_t K3 = 2;
static constexpr uint8_t K4 = 3;

WebServer server(80);
bool stationConnected = false;
bool wifiConnectedMessagePrinted = false;
bool wifiAttemptInProgress = false;
uint32_t wifiAttemptStartedAt = 0;
uint32_t lastWiFiAttempt = 0;
uint32_t lastWiFiStatusPrint = 0;
uint32_t statusSeq = 0;

struct DebouncedInput {
  uint8_t pin = 0;
  bool pullup = false;
  bool stableLevel = HIGH;
  bool rawLevel = HIGH;
  uint8_t activeLevel = LOW;
  uint32_t rawChangedAt = 0;
  // Diagnostics: consecutive-sample stability and observed behaviour since power-on.
  uint32_t lastSampleAt = 0;
  uint16_t run = 0;            // consecutive identical samples
  uint32_t flips = 0;          // raw level changes seen
  bool seenActive = false;     // a STABLE active level was observed
  bool seenInactive = false;   // a STABLE inactive level was observed
  void begin(uint8_t gpio, bool internalPullup, uint8_t activeState = LOW) {
    pin = gpio;
    pullup = internalPullup;
    activeLevel = activeState;
    pinMode(pin, internalPullup ? INPUT_PULLUP : INPUT);
    rawLevel = digitalRead(pin);
    stableLevel = rawLevel;
    rawChangedAt = millis();
    lastSampleAt = rawChangedAt;
    run = 0;
    flips = 0;
    clearVerification();
  }
  void scan(uint32_t now) {
    const bool raw = digitalRead(pin);
    if (raw != rawLevel) {
      rawLevel = raw;
      rawChangedAt = now;
      ++flips;
      run = 0;
    }
    if ((uint32_t)(now - rawChangedAt) >= INPUT_DEBOUNCE_MS) stableLevel = rawLevel;
    if ((uint32_t)(now - lastSampleAt) >= SAMPLE_PERIOD_MS) {
      lastSampleAt = now;
      if (run < 0xFFFF) ++run;
      if (run >= STABLE_SAMPLES) {
        if (rawLevel == activeLevel) seenActive = true;
        else seenInactive = true;
      }
    }
  }
  bool active() const { return stableLevel == activeLevel; }
  bool detected() const { return rawLevel == activeLevel; }          // INPUT_DETECTED
  bool stable() const { return run >= STABLE_SAMPLES; }              // INPUT_STABLE
  bool verified() const { return seenActive && seenInactive; }       // SENSOR_FUNCTION_VERIFIED
  void clearVerification() { seenActive = false; seenInactive = false; }
  bool settled(uint32_t now) const { return (uint32_t)(now - rawChangedAt) >= INPUT_DEBOUNCE_MS; }
};

DebouncedInput homeInput[4];
DebouncedInput extInput[4];
DebouncedInput startInput;

enum class Motion : uint8_t { UNKNOWN, AT_HOME, MOVING_EXT, AT_EXT, MOVING_HOME, FAULT };

struct Cylinder {
  const char* name;
  bool relayOn = false;
  bool outputDesired = false;
  Motion motion = Motion::UNKNOWN;
  uint32_t motionStartedAt = 0;
  bool posConfirmed = false;  // POSITION_CONFIRMED: stable clean HOME + both sensors function-verified
  bool testActive = false;    // controlled extend/return sensor test running (K4)
  char faultCode[32] = {0};
  char fault[96] = {0};
};

Cylinder cylinder[4] = {{"K1"}, {"K2"}, {"K3"}, {"K4"}};

enum class AutoState : uint8_t {
  POWER_ON_INIT, READY, STEP1_K1_K3_EXTEND, STEP2_K2_EXTEND, STEP3_ALL_HOME, ABORTING_TO_HOME, FAULT
};

AutoState autoState = AutoState::POWER_ON_INIT;
uint32_t initStartedAt = 0;
uint8_t pendingVerify = 0;  // 1 = K1-K3 verification cycle, 2 = K4 verification
bool cycleIsTest = false;
bool cycleFromWeb = false;
bool autoVerifyDone = false;     // K1-K3 trial run already attempted (never retried automatically)
bool k4VerifyDone = false;
uint32_t autoVerifyReadyAt = 0;  // when all K1-K3 became stable at HOME (countdown start)
bool pendingStartFromWeb = false;
// Client heartbeat: any /api or command request refreshes it; loss triggers the defined safe state.
static constexpr uint32_t CLIENT_HEARTBEAT_TIMEOUT_MS = 5000;
uint32_t lastClientSeenAt = 0;
bool clientAlive = false;
bool commLossHandled = true;
uint32_t cycleCount = 0;
uint32_t autoStepStartedAt = 0;
char autoFault[96] = {0};
bool startupInputsReady = false;
bool startArmed = false;
bool previousStartPressed = false;
bool pendingWebStart = false;
bool pendingAbort = false;

struct PendingManualCommand {
  bool pending = false;
  uint8_t cylinderIndex = 0;
  bool extend = false;
};
PendingManualCommand pendingManual;

bool uvOn = false;
bool uvReady = false;
uint8_t uvDuty = 0;

static constexpr uint8_t EVENT_COUNT = 10;
char eventLog[EVENT_COUNT][112] = {};
uint8_t eventWriteIndex = 0;
uint8_t eventEntries = 0;

// Production cycle history (RAM only; cleared on reboot).
static constexpr uint8_t CYCLE_LOG_COUNT = 8;
struct CycleRecord {
  uint32_t id = 0;
  uint32_t startedAtMs = 0;
  uint32_t durationMs = 0;
  char result[10] = {0};
  char reason[64] = {0};
};
CycleRecord cycleLog[CYCLE_LOG_COUNT];
uint8_t cycleLogWrite = 0;
uint8_t cycleLogEntries = 0;
uint32_t cycleAttempts = 0;
bool cycleActive = false;
uint32_t cycleStartedAt = 0;

const char* motionText(Motion state) {
  switch (state) {
    case Motion::AT_HOME: return "AT_HOME";
    case Motion::MOVING_EXT: return "MOVING_EXT";
    case Motion::AT_EXT: return "AT_EXT";
    case Motion::MOVING_HOME: return "MOVING_HOME";
    case Motion::FAULT: return "FAULT";
    default: return "UNKNOWN";
  }
}

const char* autoStateText(AutoState state) {
  switch (state) {
    case AutoState::POWER_ON_INIT: return "POWER_ON_INITIALIZATION";
    case AutoState::READY: return "READY";
    case AutoState::STEP1_K1_K3_EXTEND: return "STEP 1: K1 + K3 EXTEND";
    case AutoState::STEP2_K2_EXTEND: return "STEP 2: K2 EXTEND";
    case AutoState::STEP3_ALL_HOME: return "STEP 3: ALL HOME";
    case AutoState::ABORTING_TO_HOME: return "ABORTING: RETURN HOME";
    case AutoState::FAULT: return "FAULT - RESET REQUIRED";
    default: return "UNKNOWN";
  }
}

const char* wifiStatusText(int status) {
  switch (status) {
    case WL_IDLE_STATUS: return "IDLE";
    case WL_NO_SSID_AVAIL: return "SSID_NOT_FOUND";
    case WL_SCAN_COMPLETED: return "SCAN_COMPLETE";
    case WL_CONNECTED: return "CONNECTED";
    case WL_CONNECT_FAILED: return "CONNECT_FAILED";
    case WL_CONNECTION_LOST: return "CONNECTION_LOST";
    case WL_DISCONNECTED: return "DISCONNECTED";
    default: return "UNKNOWN";
  }
}

void recordEvent(const char* message) {
  const uint32_t seconds = millis() / 1000;
  snprintf(eventLog[eventWriteIndex], sizeof(eventLog[eventWriteIndex]), "%02lu:%02lu:%02lu  %s",
           (unsigned long)(seconds / 3600), (unsigned long)((seconds / 60) % 60),
           (unsigned long)(seconds % 60), message);
  eventWriteIndex = (eventWriteIndex + 1) % EVENT_COUNT;
  if (eventEntries < EVENT_COUNT) ++eventEntries;
}

void beginCycleRecord(uint32_t now) {
  cycleActive = true;
  cycleStartedAt = now;
  ++cycleAttempts;
}

void finishCycleRecord(const char* result, const char* reason, uint32_t now) {
  if (!cycleActive) return;
  cycleActive = false;
  CycleRecord& r = cycleLog[cycleLogWrite];
  r.id = cycleAttempts;
  r.startedAtMs = cycleStartedAt;
  r.durationMs = now - cycleStartedAt;
  strncpy(r.result, result, sizeof(r.result) - 1);
  r.result[sizeof(r.result) - 1] = '\0';
  strncpy(r.reason, reason, sizeof(r.reason) - 1);
  r.reason[sizeof(r.reason) - 1] = '\0';
  cycleLogWrite = (cycleLogWrite + 1) % CYCLE_LOG_COUNT;
  if (cycleLogEntries < CYCLE_LOG_COUNT) ++cycleLogEntries;
}

bool sensorConflict(uint8_t i) { return homeInput[i].active() && extInput[i].active(); }

bool allCylinderInputsStable() {
  for (uint8_t i = 0; i < 4; ++i)
    if (!homeInput[i].stable() || !extInput[i].stable()) return false;
  return true;
}

bool allAutoCylindersHome() {
  for (uint8_t i = K1; i <= K3; ++i)
    if (!homeInput[i].active() || extInput[i].active()) return false;
  return true;
}

bool allK1K3AtExt() { return extInput[K1].active() && extInput[K3].active(); }

bool anyAutoCylinderFault() {
  return cylinder[K1].motion == Motion::FAULT || cylinder[K2].motion == Motion::FAULT ||
         cylinder[K3].motion == Motion::FAULT;
}

bool anyCylinderFault() {
  for (uint8_t i = 0; i < 4; ++i)
    if (cylinder[i].motion == Motion::FAULT) return true;
  return false;
}

bool isAutoRunning() {
  return autoState == AutoState::STEP1_K1_K3_EXTEND || autoState == AutoState::STEP2_K2_EXTEND ||
         autoState == AutoState::STEP3_ALL_HOME || autoState == AutoState::ABORTING_TO_HOME;
}

void setMotion(uint8_t i, Motion motion, uint32_t now) {
  cylinder[i].motion = motion;
  cylinder[i].motionStartedAt = now;
}

void setRelayDesired(uint8_t i, bool on) {
  if (i < 4) cylinder[i].outputDesired = on;
}

void latchCylinderFault(uint8_t i, const char* code, const char* detail) {
  if (i >= 4) return;
  setRelayDesired(i, false);
  Cylinder& c = cylinder[i];
  c.motion = Motion::FAULT;
  c.posConfirmed = false;
  c.testActive = false;
  strncpy(c.faultCode, code, sizeof(c.faultCode) - 1);
  c.faultCode[sizeof(c.faultCode) - 1] = '\0';
  snprintf(c.fault, sizeof(c.fault), "%s: %s", code, detail);
}

void enterAutoFault(const char* reason, uint32_t now) {
  if (autoState == AutoState::FAULT) return;
  strncpy(autoFault, reason, sizeof(autoFault) - 1);
  autoFault[sizeof(autoFault) - 1] = '\0';
  char event[80];
  snprintf(event, sizeof(event), "AUTO FAULT: %s", reason);
  recordEvent(event);
  finishCycleRecord("FAULT", reason, now);
  for (uint8_t i = K1; i <= K3; ++i) {
    setRelayDesired(i, false);
    if (cylinder[i].motion != Motion::FAULT) {
      const bool atHome = homeInput[i].active() && !extInput[i].active();
      setMotion(i, atHome ? Motion::AT_HOME : Motion::MOVING_HOME, now);
    }
  }
  autoState = AutoState::FAULT;
}

void failCylinderEx(uint8_t i, const char* code, const char* detail, uint32_t now) {
  if (i >= 4) return;
  const bool wasFaulted = cylinder[i].motion == Motion::FAULT;
  latchCylinderFault(i, code, detail);
  if (!wasFaulted) {
    char event[112];
    snprintf(event, sizeof(event), "%s FAULT %s", cylinder[i].name, cylinder[i].fault);
    recordEvent(event);
  }
  if (i <= K3) enterAutoFault(cylinder[i].fault, now);
}

void failCylinder(uint8_t i, const char* code, uint32_t now) {
  failCylinderEx(i, code, cylinder[i].name, now);
}

// Real HIGH+HIGH combination (both sensors active): reports the exact GPIOs.
void failSensorConflict(uint8_t i, uint32_t now) {
  char detail[72];
  snprintf(detail, sizeof(detail), "%s HOME GPIO%u + EXT GPIO%u both ACTIVE(HIGH)", cylinder[i].name,
           (unsigned)homeInput[i].pin, (unsigned)extInput[i].pin);
  failCylinderEx(i, "SENSOR_COMBO_BOTH_ACTIVE", detail, now);
}

void failInputUnstable(uint8_t i, const DebouncedInput& in, const char* which, uint32_t now) {
  char detail[72];
  snprintf(detail, sizeof(detail), "%s %s GPIO%u unstable (%lu flips)", cylinder[i].name, which,
           (unsigned)in.pin, (unsigned long)in.flips);
  failCylinderEx(i, "INPUT_UNSTABLE", detail, now);
}

void beginExtend(uint8_t i, uint32_t now) {
  setRelayDesired(i, true);
  setMotion(i, extInput[i].active() ? Motion::AT_EXT : Motion::MOVING_EXT, now);
  cylinder[i].fault[0] = '\0';
  cylinder[i].faultCode[0] = '\0';
}

// Safe homing only ever DE-ENERGIZES the relay (the return direction); it never extends a cylinder.
void beginHome(uint8_t i, uint32_t now) {
  setRelayDesired(i, false);
  setMotion(i, homeInput[i].active() ? Motion::AT_HOME : Motion::MOVING_HOME, now);
  cylinder[i].fault[0] = '\0';
  cylinder[i].faultCode[0] = '\0';
}

void travelTimeoutFault(uint8_t i, bool extend, uint32_t now) {
  const DebouncedInput& target = extend ? extInput[i] : homeInput[i];
  const DebouncedInput& other = extend ? homeInput[i] : extInput[i];
  char detail[96];
  snprintf(detail, sizeof(detail), "%s %s GPIO%u no change in %lus%s", cylinder[i].name,
           extend ? "EXT" : "HOME", (unsigned)target.pin, (unsigned long)(MOVE_TIMEOUT_MS / 1000),
           other.active() ? (extend ? "; HOME still active (stuck?)" : "; EXT still active (stuck?)") : "");
  failCylinderEx(i, extend ? "EXTEND_TIMEOUT" : "HOME_TIMEOUT", detail, now);
}

void sensorLostFault(uint8_t i, bool ext, uint32_t now) {
  const DebouncedInput& in = ext ? extInput[i] : homeInput[i];
  char detail[72];
  snprintf(detail, sizeof(detail), "%s %s GPIO%u dropped while holding position", cylinder[i].name,
           ext ? "EXT" : "HOME", (unsigned)in.pin);
  failCylinderEx(i, ext ? "EXT_SENSOR_LOST" : "HOME_SENSOR_LOST", detail, now);
}

void scanCylinderTravel(uint8_t i, uint32_t now) {
  Cylinder& c = cylinder[i];
  if (sensorConflict(i)) {
    if (c.motion != Motion::FAULT) failSensorConflict(i, now);
    return;
  }
  if (c.motion == Motion::FAULT) return;
  if (c.motion == Motion::MOVING_EXT) {
    if (extInput[i].active()) {
      c.motion = Motion::AT_EXT;
      c.motionStartedAt = 0;
      setRelayDesired(i, true);
    } else if ((uint32_t)(now - c.motionStartedAt) >= MOVE_TIMEOUT_MS) {
      travelTimeoutFault(i, true, now);
    }
  } else if (c.motion == Motion::MOVING_HOME) {
    if (homeInput[i].active()) {
      c.motion = Motion::AT_HOME;
      c.motionStartedAt = 0;
      setRelayDesired(i, false);
      if (c.testActive) {
        c.testActive = false;
        recordEvent("Sensor test returned HOME");
      }
    } else if ((uint32_t)(now - c.motionStartedAt) >= MOVE_TIMEOUT_MS) {
      travelTimeoutFault(i, false, now);
    }
  } else if (c.motion == Motion::AT_EXT) {
    if (!extInput[i].active()) {
      sensorLostFault(i, true, now);
      return;
    }
    // Sensor test: hold at EXT until the signal has been read STABLE, then return (proves EXT works).
    if (c.testActive && extInput[i].stable()) { beginHome(i, now); return; }
    setRelayDesired(i, true);
  } else if (c.motion == Motion::AT_HOME) {
    if (!homeInput[i].active()) {
      sensorLostFault(i, false, now);
      return;
    }
    setRelayDesired(i, false);
  }
}

bool cylinderInputsStable(uint8_t i) { return homeInput[i].stable() && extInput[i].stable(); }
bool sensorsVerified(uint8_t i) { return homeInput[i].verified() && extInput[i].verified(); }
bool cleanHome(uint8_t i) {
  return homeInput[i].active() && !extInput[i].active() && cylinderInputsStable(i);
}
bool autoCylindersConfirmed() {
  for (uint8_t i = K1; i <= K3; ++i)
    if (!cylinder[i].posConfirmed || cylinder[i].motion == Motion::FAULT) return false;
  return true;
}
bool anyAutoHoming() {
  for (uint8_t i = K1; i <= K3; ++i)
    if (cylinder[i].motion == Motion::MOVING_HOME) return true;
  return false;
}

const char* comboText(uint8_t i) {
  const bool h = homeInput[i].active(), e = extInput[i].active();
  if (h && e) return "CONFLICT_HIGH_HIGH";
  if (h) return "HOME_HIGH_LOW";
  if (e) return "EXT_LOW_HIGH";
  return "UNKNOWN_LOW_LOW";
}

const char* posText(uint8_t i) {
  const Cylinder& c = cylinder[i];
  const bool h = homeInput[i].active(), e = extInput[i].active();
  if (c.motion == Motion::FAULT || (h && e)) return "SENSOR_FAULT";
  if (c.posConfirmed && (c.motion == Motion::AT_HOME || c.motion == Motion::AT_EXT)) return "POSITION_CONFIRMED";
  if (h) return "HOME_DETECTED";
  if (e) return "EXT_DETECTED";
  if (c.motion == Motion::MOVING_HOME || c.motion == Motion::MOVING_EXT || c.posConfirmed) return "BETWEEN_POSITION";
  return "UNKNOWN";
}

// POSITION_CONFIRMED needs a stable clean HOME reading AND proof (observed transitions) that both sensors work.
void evaluateConfirmation() {
  for (uint8_t i = 0; i < 4; ++i) {
    Cylinder& c = cylinder[i];
    if (c.motion == Motion::FAULT || c.posConfirmed) continue;
    if (c.motion == Motion::AT_HOME && sensorsVerified(i) && cleanHome(i)) {
      c.posConfirmed = true;
      char event[64];
      snprintf(event, sizeof(event), "%s position CONFIRMED at HOME", c.name);
      recordEvent(event);
    }
  }
}

void applyOutputs() {
  for (uint8_t i = 0; i < 4; ++i) {
    if (cylinder[i].outputDesired != cylinder[i].relayOn) {
      digitalWrite(RELAY_PINS[i], cylinder[i].outputDesired ? LOW : HIGH);
      cylinder[i].relayOn = cylinder[i].outputDesired;
    }
  }
  if (uvReady) ledcWrite(UV_PIN, uvOn ? uvDuty : 0);
}

bool canStartAutomatic(String& reason) {
  if (!startupInputsReady) { reason = "INPUTS_NOT_READY"; return false; }
  if (autoState == AutoState::POWER_ON_INIT) { reason = "POWER_ON_INIT_NOT_COMPLETE"; return false; }
  if (autoState != AutoState::READY) { reason = "AUTO_NOT_READY"; return false; }
  if (anyCylinderFault()) { reason = "FAULT_ACTIVE_RESET_REQUIRED"; return false; }
  for (uint8_t i = K1; i <= K3; ++i)
    if (sensorConflict(i)) { reason = "SENSOR_CONFLICT"; return false; }
  if (!autoCylindersConfirmed()) { reason = "POSITION_NOT_CONFIRMED"; return false; }
  if (!allAutoCylindersHome()) { reason = "ALL_K1_K2_K3_MUST_BE_HOME"; return false; }
  return true;
}

void startAutomaticCycle(uint32_t now, bool test, bool fromWeb) {
  beginExtend(K1, now);
  beginExtend(K3, now);
  setRelayDesired(K2, false);
  autoState = AutoState::STEP1_K1_K3_EXTEND;
  autoStepStartedAt = now;
  autoFault[0] = '\0';
  cycleIsTest = test;
  cycleFromWeb = fromWeb;
  beginCycleRecord(now);
  recordEvent(test ? "Sensor verification cycle started" : "Automatic cycle started");
}

void commandAllHome(uint32_t now, bool aborted) {
  for (uint8_t i = K1; i <= K3; ++i) beginHome(i, now);
  autoState = aborted ? AutoState::ABORTING_TO_HOME : AutoState::STEP3_ALL_HOME;
  autoStepStartedAt = now;
  if (aborted) recordEvent("Cycle aborted; returning HOME");
}

void processAutomaticSequence(uint32_t now) {
  if (autoState == AutoState::POWER_ON_INIT) {
    // READY only after every K1-K3 position is CONFIRMED (stable HOME + verified sensors).
    if (!anyCylinderFault() && autoCylindersConfirmed()) {
      autoState = AutoState::READY;
      recordEvent("K1-K3 positions CONFIRMED; controller READY");
    }
    return;
  }
  const bool stepTimedOut = (uint32_t)(now - autoStepStartedAt) >= STEP_TIMEOUT_MS;
  if (autoState == AutoState::STEP1_K1_K3_EXTEND) {
    if (cylinder[K2].motion != Motion::AT_HOME || !homeInput[K2].active() || extInput[K2].active()) {
      enterAutoFault("K2_HOME_INTERLOCK_LOST K2 left HOME before K1/K3 reached EXT", now);
      return;
    }
    if (cylinder[K1].motion == Motion::AT_EXT && cylinder[K3].motion == Motion::AT_EXT && allK1K3AtExt()) {
      beginExtend(K2, now);
      autoState = AutoState::STEP2_K2_EXTEND;
      autoStepStartedAt = now;
      recordEvent("K1/K3 EXT confirmed; K2 extending");
    } else if (stepTimedOut) {
      enterAutoFault("STEP1_TIMEOUT K1/K3 EXT not reached", now);
    }
    return;
  }
  if (autoState == AutoState::STEP2_K2_EXTEND) {
    if (cylinder[K1].motion != Motion::AT_EXT || cylinder[K3].motion != Motion::AT_EXT ||
        !extInput[K1].active() || !extInput[K3].active()) {
      enterAutoFault("K1_K3_EXT_INTERLOCK_LOST while K2 extending", now);
      return;
    }
    if (cylinder[K2].motion == Motion::AT_EXT && extInput[K2].active() && (!cycleIsTest || extInput[K2].stable())) {
      commandAllHome(now, false);
    } else if (stepTimedOut) {
      enterAutoFault("STEP2_TIMEOUT K2 EXT not reached", now);
    }
    return;
  }
  if (autoState == AutoState::STEP3_ALL_HOME || autoState == AutoState::ABORTING_TO_HOME) {
    if (anyAutoCylinderFault()) { enterAutoFault("RETURN_HOME_FAILED", now); return; }
    if (allAutoCylindersHome()) {
      const bool normal = autoState == AutoState::STEP3_ALL_HOME;
      if (normal && cycleIsTest) {
        finishCycleRecord("TEST_OK", "", now);
        recordEvent("Verification cycle complete; all HOME");
      } else if (normal) {
        ++cycleCount;
        finishCycleRecord("OK", "", now);
        recordEvent("Cycle complete; all HOME confirmed");
      } else {
        finishCycleRecord("ABORTED", "USER_OR_COMM_ABORT", now);
      }
      // After a test (or abort) positions must be re-confirmed before READY.
      autoState = (cycleIsTest || !autoCylindersConfirmed()) ? AutoState::POWER_ON_INIT : AutoState::READY;
      cycleIsTest = false;
      autoStepStartedAt = 0;
      autoFault[0] = '\0';
    } else if (stepTimedOut) {
      enterAutoFault("STEP3_HOME_TIMEOUT", now);
    }
  }
}

void handlePhysicalStart(uint32_t now) {
  (void)now;
  const bool pressed = startInput.active();
  if (!pressed) {
    startArmed = true;
  } else if (startArmed && !previousStartPressed) {
    if (pendingManual.pending && pendingManual.cylinderIndex != K4) {
      Serial.println("[AUTO] START ignored: manual command pending.");
    } else {
      pendingWebStart = true;
      pendingStartFromWeb = false;
    }
    startArmed = false;
  }
  previousStartPressed = pressed;
}

bool canVerifyAuto(String& reason) {
  if (!startupInputsReady) { reason = "INPUTS_NOT_READY"; return false; }
  if (autoState != AutoState::POWER_ON_INIT && autoState != AutoState::READY) { reason = "AUTO_BUSY_OR_FAULT"; return false; }
  if (anyCylinderFault()) { reason = "FAULT_ACTIVE_RESET_REQUIRED"; return false; }
  for (uint8_t i = K1; i <= K3; ++i) {
    if (!cleanHome(i) || cylinder[i].motion != Motion::AT_HOME) { reason = "K1_K2_K3_MUST_BE_STABLE_AT_HOME"; return false; }
  }
  return true;
}

bool canVerifyK4(String& reason) {
  if (!startupInputsReady) { reason = "INPUTS_NOT_READY"; return false; }
  if (cylinder[K4].motion != Motion::AT_HOME || !cleanHome(K4)) { reason = "K4_MUST_BE_STABLE_AT_HOME"; return false; }
  return true;
}

// Safe state: UV off, web-commanded motion returns HOME (de-energize), web-started cycles abort to HOME.
// A cycle started from the physical START button is NOT affected by network state.
void enforceCommSafeState(uint32_t now) {
  if (clientAlive) { commLossHandled = false; return; }
  if (commLossHandled) return;
  commLossHandled = true;
  recordEvent("Client heartbeat lost: entering safe state");
  uvOn = false;
  if (isAutoRunning() && cycleFromWeb && autoState != AutoState::ABORTING_TO_HOME) pendingAbort = true;
  const bool autoBusy = isAutoRunning();
  for (uint8_t i = 0; i < 4; ++i) {
    const bool manualAuto = i <= K3;
    if (manualAuto && autoBusy) continue;  // owned by the sequence
    if (cylinder[i].motion == Motion::AT_EXT || cylinder[i].motion == Motion::MOVING_EXT) beginHome(i, now);
  }
}

// Power-on trial run: proves HOME and EXT of every cylinder can change. One attempt only; a failure
// latches a fault and waits for the operator (no retry loop). Fault reset re-arms it.
void autoVerifyOnBoot(uint32_t now) {
  if (!AUTO_VERIFY_ON_BOOT || anyCylinderFault() || pendingVerify || pendingWebStart) return;
  String reason;
  if (!autoVerifyDone) {
    if (autoState == AutoState::POWER_ON_INIT && canVerifyAuto(reason)) {
      if (autoVerifyReadyAt == 0) {
        autoVerifyReadyAt = now ? now : 1;
        recordEvent("HOME stable; automatic trial run in 3 s");
      } else if ((uint32_t)(now - autoVerifyReadyAt) >= AUTO_VERIFY_DELAY_MS) {
        autoVerifyDone = true;
        autoVerifyReadyAt = 0;
        startAutomaticCycle(now, true, false);
      }
    } else {
      autoVerifyReadyAt = 0;
    }
  } else if (!k4VerifyDone && !isAutoRunning() && canVerifyK4(reason)) {
    k4VerifyDone = true;
    cylinder[K4].testActive = true;
    beginExtend(K4, now);
    recordEvent("K4 automatic trial run started");
  }
}

void processRequests(uint32_t now) {
  // Abort has priority over every other request.
  if (pendingAbort) {
    pendingAbort = false;
    if (isAutoRunning() && autoState != AutoState::ABORTING_TO_HOME) commandAllHome(now, true);
  }
  if (pendingWebStart) {
    pendingWebStart = false;
    String reason;
    if (canStartAutomatic(reason)) {
      startAutomaticCycle(now, false, pendingStartFromWeb);
    } else {
      Serial.printf("[AUTO] Start rejected: %s\n", reason.c_str());
    }
  }
  if (pendingVerify) {
    const uint8_t kind = pendingVerify;
    pendingVerify = 0;
    String reason;
    if (kind == 1 && canVerifyAuto(reason)) {
      startAutomaticCycle(now, true, true);
    } else if (kind == 2 && canVerifyK4(reason)) {
      cylinder[K4].testActive = true;
      beginExtend(K4, now);
      recordEvent("K4 sensor test started");
    } else {
      Serial.printf("[DIAG] Verification rejected: %s\n", reason.c_str());
    }
  }
  if (!pendingManual.pending) return;
  const uint8_t i = pendingManual.cylinderIndex;
  const bool extendCommand = pendingManual.extend;
  pendingManual.pending = false;
  const bool isK4 = i == K4;
  const bool allowed = i < 4 && (isK4 || autoState == AutoState::READY) &&
                       (isK4 || !anyAutoCylinderFault()) &&
                       cylinder[i].motion != Motion::FAULT && !sensorConflict(i);
  if (!allowed) {
    Serial.println("[HMI] Manual command blocked by interlock.");
    return;
  }
  if (extendCommand && cylinder[i].motion == Motion::AT_HOME) beginExtend(i, now);
  else if (extendCommand && cylinder[i].motion == Motion::AT_EXT) setRelayDesired(i, true);
  else if (!extendCommand && cylinder[i].motion == Motion::AT_EXT) beginHome(i, now);
  else if (!extendCommand && cylinder[i].motion == Motion::AT_HOME) setRelayDesired(i, false);
}

String jsonQuote(const char* value) {
  String out = "\"";
  if (value) {
    for (const char* p = value; *p; ++p) {
      if (*p == '"' || *p == '\\') out += '\\';
      if ((uint8_t)*p >= 0x20) out += *p;
    }
  }
  out += '"';
  return out;
}

String boolText(bool v) { return v ? "true" : "false"; }

String inputJson(const DebouncedInput& in) {
  String out = "{";
  out += "\"gpio\":" + String(in.pin) + ",";
  out += "\"raw\":" + String(in.rawLevel ? 1 : 0) + ",";
  out += "\"activeLevel\":" + String(in.activeLevel ? 1 : 0) + ",";
  out += "\"pull\":\"" + String(in.pullup ? "PULLUP" : "NONE") + "\",";
  out += "\"active\":" + boolText(in.active()) + ",";
  out += "\"detected\":" + boolText(in.detected()) + ",";
  out += "\"stable\":" + boolText(in.stable()) + ",";
  out += "\"samples\":" + String(in.run) + ",";
  out += "\"flips\":" + String(in.flips) + ",";
  out += "\"seenActive\":" + boolText(in.seenActive) + ",";
  out += "\"seenInactive\":" + boolText(in.seenInactive) + ",";
  out += "\"verified\":" + boolText(in.verified());
  out += "}";
  return out;
}

String makeStatusJson() {
  const bool autoManualAllowed = startupInputsReady && autoState == AutoState::READY && !anyAutoCylinderFault();
  const bool autoReady = autoManualAllowed && !anyCylinderFault() && autoCylindersConfirmed() && allAutoCylindersHome();
  String initPhase = "CONFIRMED";
  if (!startupInputsReady) initPhase = "SAMPLING";
  else if (anyCylinderFault() || autoState == AutoState::FAULT) initPhase = "FAULT";
  else if ((isAutoRunning() && cycleIsTest) || cylinder[K4].testActive) initPhase = "TRIAL_RUN";
  else if (autoState == AutoState::POWER_ON_INIT) initPhase = anyAutoHoming() ? "HOMING" : "AWAITING_VERIFICATION";
  uint16_t minRun = 0xFFFF;
  for (uint8_t i = 0; i < 4; ++i) { minRun = min(minRun, homeInput[i].run); minRun = min(minRun, extInput[i].run); }
  const bool verifyAuto = [&]() { String r; return canVerifyAuto(r); }();
  const bool verifyK4 = [&]() { String r; return canVerifyK4(r); }();
  const int staStatus = (int)WiFi.status();
  const bool staUp = staStatus == (int)WL_CONNECTED;
  const String staIp = staUp ? WiFi.localIP().toString() : String("");
  const String apIp = WiFi.softAPIP().toString();
  const uint32_t now = millis();
  String out = "{";
  out += "\"controller\":\"ESP32-B\",";
  out += "\"seq\":" + String(++statusSeq) + ",";
  out += "\"autoState\":" + jsonQuote(autoStateText(autoState)) + ",";
  out += "\"autoStep\":" + String(autoState == AutoState::STEP1_K1_K3_EXTEND ? 1 :
                                  autoState == AutoState::STEP2_K2_EXTEND ? 2 :
                                  autoState == AutoState::STEP3_ALL_HOME ? 3 : 0) + ",";
  out += "\"stepElapsedMs\":" + String(isAutoRunning() ? now - autoStepStartedAt : 0) + ",";
  out += "\"stepTimeoutMs\":" + String(STEP_TIMEOUT_MS) + ",";
  out += "\"inputsReady\":" + boolText(startupInputsReady) + ",";
  out += "\"initPhase\":" + jsonQuote(initPhase.c_str()) + ",";
  out += "\"initProgress\":" + String(startupInputsReady ? 100 : (int)min<uint32_t>(100, (uint32_t)minRun * 100 / STABLE_SAMPLES)) + ",";
  out += "\"trialCountdownMs\":" + String(autoVerifyReadyAt ? (int32_t)AUTO_VERIFY_DELAY_MS - (int32_t)(now - autoVerifyReadyAt) : -1) + ",";
  out += "\"stableSamples\":" + String(STABLE_SAMPLES) + ",";
  out += "\"samplePeriodMs\":" + String(SAMPLE_PERIOD_MS) + ",";
  out += "\"canVerifyAuto\":" + boolText(verifyAuto) + ",";
  out += "\"canVerifyK4\":" + boolText(verifyK4) + ",";
  out += "\"clientAlive\":" + boolText(clientAlive) + ",";
  out += "\"autoReady\":" + boolText(autoReady) + ",";
  out += "\"autoManualAllowed\":" + boolText(autoManualAllowed) + ",";
  out += "\"autoRunning\":" + boolText(isAutoRunning()) + ",";
  out += "\"autoFaultActive\":" + boolText(anyAutoCylinderFault() || autoState == AutoState::FAULT) + ",";
  out += "\"cycleCount\":" + String(cycleCount) + ",";
  out += "\"cycleAttempts\":" + String(cycleAttempts) + ",";
  out += "\"uptimeMs\":" + String(now) + ",";
  out += "\"autoFault\":" + jsonQuote(autoFault) + ",";
  out += "\"globalFault\":" + boolText(anyCylinderFault() || autoState == AutoState::FAULT) + ",";
  out += "\"startPressed\":" + boolText(startInput.active()) + ",";
  out += "\"start\":" + inputJson(startInput) + ",";
  out += "\"uvOn\":" + boolText(uvOn) + ",";
  out += "\"uvDuty\":" + String(uvDuty) + ",";
  out += "\"uvPwmHz\":" + String(UV_PWM_HZ) + ",";
  out += "\"uvReady\":" + boolText(uvReady) + ",";
  out += "\"wifiConnected\":" + boolText(staUp) + ",";
  out += "\"wifiAttempting\":" + boolText(wifiAttemptInProgress) + ",";
  out += "\"staIP\":" + jsonQuote(staIp.c_str()) + ",";
  out += "\"apIP\":" + jsonQuote(apIp.c_str()) + ",";
  out += "\"wifiStatus\":" + String(staStatus) + ",";
  out += "\"wifiStatusText\":" + jsonQuote(wifiStatusText(staStatus)) + ",";
  out += "\"wifiRssi\":" + String(staUp ? WiFi.RSSI() : 0) + ",";
  out += "\"wifiChannel\":" + String(WiFi.channel()) + ",";
  out += "\"apClients\":" + String(WiFi.softAPgetStationNum()) + ",";
  out += "\"estop\":\"HARDWARE_INTERLOCK\",";
  out += "\"cylinders\":[";
  for (uint8_t i = 0; i < 4; ++i) {
    if (i) out += ',';
    out += "{";
    out += "\"name\":" + jsonQuote(cylinder[i].name) + ",";
    out += "\"home\":" + boolText(homeInput[i].active()) + ",";
    out += "\"ext\":" + boolText(extInput[i].active()) + ",";
    out += "\"homeIn\":" + inputJson(homeInput[i]) + ",";
    out += "\"extIn\":" + inputJson(extInput[i]) + ",";
    out += "\"conflict\":" + boolText(sensorConflict(i)) + ",";
    out += "\"relayGpio\":" + String(RELAY_PINS[i]) + ",";
    out += "\"relay\":" + boolText(cylinder[i].relayOn) + ",";
    out += "\"motion\":" + jsonQuote(motionText(cylinder[i].motion)) + ",";
    out += "\"combo\":" + jsonQuote(comboText(i)) + ",";
    out += "\"pos\":" + jsonQuote(posText(i)) + ",";
    out += "\"posConfirmed\":" + boolText(cylinder[i].posConfirmed) + ",";
    out += "\"verified\":" + boolText(sensorsVerified(i)) + ",";
    out += "\"stable\":" + boolText(cylinderInputsStable(i)) + ",";
    out += "\"testActive\":" + boolText(cylinder[i].testActive) + ",";
    out += "\"faultCode\":" + jsonQuote(cylinder[i].faultCode) + ",";
    out += "\"fault\":" + jsonQuote(cylinder[i].fault);
    out += "}";
  }
  out += "],\"cycles\":[";
  for (uint8_t i = 0; i < cycleLogEntries; ++i) {
    if (i) out += ',';
    const CycleRecord& r = cycleLog[(cycleLogWrite + CYCLE_LOG_COUNT - 1 - i) % CYCLE_LOG_COUNT];
    out += "{\"id\":" + String(r.id) + ",\"startMs\":" + String(r.startedAtMs) +
           ",\"durMs\":" + String(r.durationMs) + ",\"result\":" + jsonQuote(r.result) +
           ",\"reason\":" + jsonQuote(r.reason) + "}";
  }
  out += "],\"events\":[";
  for (uint8_t i = 0; i < eventEntries; ++i) {
    if (i) out += ',';
    out += jsonQuote(eventLog[(eventWriteIndex + EVENT_COUNT - 1 - i) % EVENT_COUNT]);
  }
  out += "]}";
  return out;
}

const char PAGE[] PROGMEM = R"HTML(<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes">
<title>PET CUP HMI</title>
<style>
:root{--bg:#0f1720;--s1:#17222e;--s2:#1e2c3a;--ink:#e8eef4;--mut:#8497a9;--line:#2a3a4a;
--ok:#22c58b;--warn:#f0b429;--bad:#f0546a;--info:#4aa3ff}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;background:var(--bg);color:var(--ink);font:14px -apple-system,system-ui,"Segoe UI",sans-serif;
-webkit-text-size-adjust:100%;overscroll-behavior-y:none}
body{padding:env(safe-area-inset-top) env(safe-area-inset-right) calc(64px + env(safe-area-inset-bottom)) env(safe-area-inset-left)}
button{font:inherit}
header{position:sticky;top:0;z-index:5;background:var(--bg);padding:8px 10px;border-bottom:1px solid var(--line)}
header h1{font-size:13px;margin:0 0 6px;letter-spacing:.06em;color:var(--mut)}
.chips{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}
.chip{background:var(--s1);border:1px solid var(--line);border-left:4px solid var(--mut);border-radius:8px;padding:6px 8px;min-width:0}
.chip small{display:block;font-size:10px;color:var(--mut);letter-spacing:.08em}
.chip b{display:block;font-size:13px;margin-top:2px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.chip.ok{border-left-color:var(--ok)}.chip.warn{border-left-color:var(--warn)}.chip.bad{border-left-color:var(--bad)}.chip.info{border-left-color:var(--info)}
.chip.ok b{color:var(--ok)}.chip.warn b{color:var(--warn)}.chip.bad b{color:var(--bad)}.chip.info b{color:var(--info)}
#banner{display:none;margin:8px 10px 0;padding:10px;border-radius:8px;background:#3a1a22;border:1px solid var(--bad);color:#ffc9d1;font-weight:600}
#banner.show{display:block}
main{padding:8px 10px}
.view{display:none}.view.on{display:block}
.card{background:var(--s1);border:1px solid var(--line);border-radius:10px;padding:10px;margin-bottom:8px}
.card h2{font-size:12px;margin:0 0 8px;color:var(--mut);letter-spacing:.08em}
.flow{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}
.step{background:var(--s2);border:1px solid var(--line);border-radius:8px;padding:8px;text-align:center}
.step b{display:block;font-size:18px}.step span{display:block;font-size:10px;color:var(--mut);margin-top:2px}
.step.active{border-color:var(--info);background:#16304a}
.step.active b{color:var(--info)}
.step.done{border-color:var(--ok)}.step.done b{color:var(--ok)}
.step.bad{border-color:var(--bad);background:#3a1a22}.step.bad b{color:var(--bad)}
.bar{height:4px;background:var(--s2);border-radius:2px;margin-top:8px;overflow:hidden}
.bar i{display:block;height:100%;width:0;background:var(--info);transition:width .4s}
.row{display:flex;gap:8px;flex-wrap:wrap}
.btn{flex:1;min-width:96px;min-height:48px;border:0;border-radius:10px;background:var(--info);color:#04121f;font-weight:800;
touch-action:manipulation;transition:transform .12s,filter .12s}
.btn:active{transform:scale(.96);filter:brightness(1.2)}
.btn:disabled{opacity:.3}
.btn.go{background:var(--ok)}.btn.stop{background:var(--bad);color:#fff}.btn.sec{background:var(--s2);color:var(--ink);border:1px solid var(--line)}
.btn.busy{opacity:.6}
.kv{display:grid;grid-template-columns:1fr 1fr;gap:6px}
.kv div{background:var(--s2);border-radius:8px;padding:6px 8px}
.kv small{display:block;color:var(--mut);font-size:10px}.kv b{font-size:13px;word-break:break-all}
.cyl{border:1px solid var(--line);border-radius:10px;padding:8px;margin-bottom:8px;background:var(--s2)}
.cyl.bad{border-color:var(--bad)}
.cyl h3{margin:0 0 6px;font-size:13px;display:flex;justify-content:space-between}
.sens{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-bottom:6px}
.sen{border-radius:8px;padding:6px;background:var(--s1);border:1px solid var(--line);font-size:11px}
.sen b{display:block;font-size:13px;margin-top:2px}
.sen.on{border-color:var(--ok)}.sen.on b{color:var(--ok)}.sen.cf{border-color:var(--bad)}.sen.cf b{color:var(--bad)}
.sen em{font-style:normal;color:var(--mut);font-size:10px;display:block;margin-top:2px}
.ok{color:var(--ok)}.bad{color:var(--bad)}.warn{color:var(--warn)}.info{color:var(--info)}
.pc{border:1px solid var(--line);border-left:5px solid var(--mut);border-radius:10px;padding:8px;margin-bottom:8px;background:var(--s2)}
.pc.ok{border-left-color:var(--ok)}.pc.warn{border-left-color:var(--warn)}.pc.bad{border-left-color:var(--bad)}.pc.info{border-left-color:var(--info)}
.pc h3{margin:0 0 6px;font-size:13px;display:flex;justify-content:space-between}
.pills{display:grid;grid-template-columns:repeat(4,1fr);gap:4px;margin-top:6px}
.pill{border-radius:6px;padding:4px 2px;text-align:center;font-size:10px;background:var(--s1);border:1px solid var(--line);color:var(--mut)}
.pill.ok{border-color:var(--ok);color:var(--ok)}.pill.warn{border-color:var(--warn);color:var(--warn)}.pill.bad{border-color:var(--bad);color:var(--bad)}
.sen.warn{border-color:var(--warn)}.sen.bad{border-color:var(--bad)}.sen.info{border-color:var(--info)}
table{width:100%;border-collapse:collapse;font-size:12px}
td,th{padding:6px 4px;border-bottom:1px solid var(--line);text-align:left;word-break:break-word}
th{color:var(--mut);font-size:10px}
input[type=range]{width:100%;accent-color:var(--info)}
nav{position:fixed;left:0;right:0;bottom:0;display:grid;grid-template-columns:repeat(5,1fr);background:var(--s1);
border-top:1px solid var(--line);padding-bottom:env(safe-area-inset-bottom);z-index:6}
nav button{height:56px;border:0;background:none;color:var(--mut);font-weight:700;font-size:11px}
nav button.on{color:var(--info);box-shadow:0 -2px 0 var(--info) inset}
#toast{position:fixed;left:10px;right:10px;bottom:calc(70px + env(safe-area-inset-bottom));padding:12px;border-radius:10px;
background:#223344;border:1px solid var(--line);opacity:0;transform:translateY(10px);transition:.2s;pointer-events:none;z-index:9;text-align:center}
#toast.show{opacity:1;transform:none}#toast.err{border-color:var(--bad);color:#ffc9d1}#toast.good{border-color:var(--ok)}
@media(min-width:760px){main{max-width:820px;margin:auto}}
</style></head><body>
<header><h1>PET CUP · SCREEN PRINTING</h1>
<div class="chips">
<div class="chip" id="cDev"><small>设备</small><b id="vDev">—</b></div>
<div class="chip" id="cCom"><small>通信</small><b id="vCom">—</b></div>
<div class="chip" id="cPro"><small>生产</small><b id="vPro">—</b></div>
</div></header>
<div id="banner"></div>
<main>
<section id="dash" class="view on">
<div class="card"><h2>自动流程</h2>
<div class="flow">
<div class="step" id="s1"><b>01</b><span>K1+K3 伸出</span></div>
<div class="step" id="s2"><b>02</b><span>K2 伸出</span></div>
<div class="step" id="s3"><b>03</b><span>全部回 HOME</span></div></div>
<div class="bar"><i id="stepBar"></i></div>
<p id="autoFault" class="bad" style="margin:8px 0 0"></p>
<div class="row" style="margin-top:10px">
<button class="btn go" id="bStart" onclick="act(this,'/auto/start','已受理启动')">启动一轮</button>
<button class="btn stop" id="bAbort" onclick="abortAuto(this)">中止回 HOME</button>
<button class="btn sec" id="bReset" onclick="act(this,'/fault/reset','故障已复位')">故障复位</button></div></div>
<div class="card"><h2>生产统计</h2><div class="kv">
<div><small>完成循环</small><b id="kCycles">0</b></div>
<div><small>运行时间</small><b id="kUp">—</b></div>
<div><small>启动按钮</small><b id="kStart">—</b></div>
<div><small>最近通信</small><b id="kLast">—</b></div></div></div>
</section>

<section id="cyl" class="view"><div id="cylList"></div></section>

<section id="pod" class="view">
<div class="card"><h2>POWER-ON DIAGNOSTICS · 上电诊断</h2>
<div class="chips" style="grid-template-columns:1fr 1fr"><div class="chip" id="cInit"><small>初始化阶段</small><b id="vInit">—</b></div>
<div class="chip" id="cConf"><small>K1–K3 位置确认</small><b id="vConf">—</b></div></div>
<div class="bar"><i id="initBar"></i></div>
<p id="initTxt" style="color:var(--mut);font-size:12px;margin:8px 0 0"></p>
<p id="podFault" class="bad" style="margin:8px 0 0;font-weight:600"></p></div>
<div id="podList"></div>
<div class="card"><h2>传感器功能验证（受控动作）</h2>
<p style="color:var(--mut);font-size:12px;margin:0 0 8px">仅凭上电采样不能证明传感器正常。验证将让气缸按原有顺序伸出并自动回 HOME，以观察 HOME/EXT 是否都能变化。执行前请确认气缸行程范围内无人、无物。</p>
<div class="row"><button class="btn" id="bVerAuto" onclick="verify(this,'auto','K1/K2/K3 将按生产顺序动作一轮（不计产量）。确认行程区域安全？')">验证 K1–K3</button>
<button class="btn sec" id="bVerK4" onclick="verify(this,'k4','K4 将伸出并自动回 HOME。确认行程区域安全？')">验证 K4</button>
<button class="btn sec" id="bReset2" onclick="act(this,'/fault/reset','故障已复位，开始安全归位')">故障复位</button></div></div>
</section>

<section id="uv" class="view"><div class="card"><h2>UV PWM</h2>
<div class="kv"><div><small>状态</small><b id="uvState">—</b></div><div><small>占空比</small><b id="uvVal">0%</b></div></div>
<input id="uvDuty" type="range" min="0" max="255" value="0" style="margin-top:10px" oninput="uvShow(this.value)" onchange="uvSet(this.value)">
<p style="color:var(--mut);font-size:12px">开机默认关闭；占空比为 0 时无法开启。</p>
<div class="row"><button class="btn go" onclick="act(this,'/uv?on=1','UV 已开启')">UV ON</button>
<button class="btn sec" onclick="act(this,'/uv?on=0','UV 已关闭')">UV OFF</button></div></div>
<div class="card"><h2>降温板 / 风扇</h2><p style="color:var(--mut);margin:0">固件未配置引脚或传感器（未接入），不提供控制。</p></div></section>

<section id="diag" class="view">
<div class="card"><h2>通信</h2><table><tbody>
<tr><td>设备 API</td><td id="dApi">—</td></tr>
<tr><td>最后成功通信</td><td id="dLast">—</td></tr>
<tr><td>心跳序号</td><td id="dSeq">—</td></tr>
<tr><td>路由器 Wi-Fi</td><td id="dWifi">—</td></tr>
<tr><td>热点 AP</td><td id="dAp">—</td></tr></tbody></table></div>
<div class="card"><h2>输入原始电平（GPIO）</h2><table><thead><tr><th>通道</th><th>HOME</th><th>EXT</th></tr></thead><tbody id="dIn"></tbody></table>
<p style="color:var(--mut);font-size:11px">格式：GPIO 原始电平(0/1) 有效电平 上拉。HOME 与 EXT 同时有效即冲突。</p></div>
<div class="card"><h2>生产记录</h2><table><thead><tr><th>#</th><th>结果</th><th>耗时</th><th>原因</th></tr></thead><tbody id="dCyc"></tbody></table></div>
<div class="card"><h2>事件</h2><table><tbody id="dEv"></tbody></table></div>
</section>
</main>
<nav><button class="on" onclick="tab('dash',this)">概览</button><button onclick="tab('cyl',this)">气缸</button><button onclick="tab('pod',this)">上电诊断</button>
<button onclick="tab('uv',this)">UV</button><button onclick="tab('diag',this)">诊断</button></nav>
<div id="toast"></div>
<script>
const $=id=>document.getElementById(id);
let D=null,lastOk=0,lastSeq=-1,online=false,inflight=false,toastT;
function tab(id,b){document.querySelectorAll('.view').forEach(v=>v.classList.remove('on'));
document.querySelectorAll('nav button').forEach(x=>x.classList.remove('on'));$(id).classList.add('on');b.classList.add('on');scrollTo(0,0)}
function toast(t,k){const e=$('toast');e.textContent=t;e.className='show '+(k||'');clearTimeout(toastT);toastT=setTimeout(()=>e.className='',2200)}
function fmtT(ms){const s=Math.floor(ms/1000);return [Math.floor(s/3600),Math.floor(s%3600/60),s%60].map(n=>String(n).padStart(2,'0')).join(':')}
function clock(t){return t?new Date(t).toLocaleTimeString():'从未'}
function chip(id,vid,cls,txt){$(id).className='chip '+cls;$(vid).textContent=txt}
async function req(url,method){
const c=new AbortController(),t=setTimeout(()=>c.abort(),2500);
try{const r=await fetch(url,{method:method||'GET',cache:'no-store',signal:c.signal});
let j={};try{j=await r.json()}catch(e){}
if(!r.ok)throw Error(j.error||('HTTP '+r.status));return j}finally{clearTimeout(t)}}
async function act(btn,url,okMsg){
if(!online){toast('设备离线，命令未发送','err');return}
if(btn)btn.classList.add('busy');if(navigator.vibrate)navigator.vibrate(15);
try{await req(url,'POST');toast(okMsg||'命令已发送','good')}
catch(e){toast('被拒绝/失败：'+e.message,'err')}
finally{if(btn)btn.classList.remove('busy');poll()}}
function verify(b,c,msg){if(confirm(msg))act(b,'/diag/verify?c='+c,'验证已受理')}
const PHASE={SAMPLING:['info','采样中'],HOMING:['info','安全归位中'],TRIAL_RUN:['info','试运行验证中'],AWAITING_VERIFICATION:['warn','待功能验证'],CONFIRMED:['ok','已确认'],FAULT:['bad','故障']};
function pill(t,cls){return '<div class="pill '+cls+'">'+t+'</div>'}
function podCard(c,k){
const h=c.homeIn,e=c.extIn,fl=!!c.fault||c.conflict;
let cls=fl?'bad':(!D.inputsReady||c.motion.startsWith('MOVING'))?'info':(c.posConfirmed?'ok':'warn');
const sen=(l,i)=>'<div class="sen '+(c.conflict?'bad':(!i.stable?'warn':(i.active?'ok':'')))+(i.active&&!c.conflict?' on':'')+'">'+l+' GPIO'+i.gpio+'<b>原始 '+(i.raw?'HIGH':'LOW')+' · '+(i.active?'ACTIVE':'INACTIVE')+'</b><em>'+(i.stable?'稳定':'不稳定')+' '+i.samples+'/'+D.stableSamples+' · 翻转'+i.flips+' · 验证 '+(i.verified?'通过':(i.seenActive?'缺 INACTIVE':(i.seenInactive?'缺 ACTIVE':'未验证')))+'</em></div>';
const det=h.detected||e.detected;
return '<div class="pc '+cls+'"><h3><span>'+c.name+' · '+c.combo+'</span><span class="'+cls+'">'+c.pos+'</span></h3>'
+'<div class="sens">'+sen('HOME',h)+sen('EXT',e)+'</div>'
+(c.fault?'<p class="bad" style="margin:0 0 4px;font-size:12px">'+c.faultCode+' — '+c.fault+'</p>':'')
+'<div class="pills">'+pill('INPUT_DETECTED',det?'ok':'')+pill('INPUT_STABLE',c.stable?'ok':'warn')+pill('SENSOR_VERIFIED',c.verified?'ok':'warn')+pill('POS_CONFIRMED',c.posConfirmed?'ok':(fl?'bad':'warn'))+'</div></div>'}
function abortAuto(b){if(confirm('中止循环并让 K1/K2/K3 回 HOME？'))act(b,'/auto/abort','已中止，回 HOME')}
function uvShow(v){$('uvVal').textContent=Math.round(v/255*100)+'%'}
function uvSet(v){act(null,'/uv?duty='+v,'PWM '+Math.round(v/255*100)+'%')}
function inTxt(i){return 'GPIO'+i.gpio+' ='+i.raw+' 有效='+i.activeLevel+' '+i.pull}
function senBox(label,i,cf){return '<div class="sen '+(cf?'cf':(i.active?'on':''))+'">'+label+'<b>'+(i.active?'● 有效':'○ 无效')+'</b><em>'+inTxt(i)+'</em></div>'}
function cylCard(c,k){
const mv=c.motion.startsWith('MOVING'),en=online&&(k===3||D.autoManualAllowed)&&!c.fault&&!mv&&!c.conflict;
return '<div class="cyl'+(c.fault?' bad':'')+'"><h3><span>'+c.name+'</span><span class="'+(c.fault?'bad':'ok')+'">'+(c.fault?'故障':c.motion)+'</span></h3>'
+'<div class="sens">'+senBox('HOME',c.homeIn,c.conflict)+senBox('EXT',c.extIn,c.conflict)+'</div>'
+(c.fault?'<p class="bad" style="margin:0 0 6px">'+c.fault+'</p>':'')
+'<div style="color:var(--mut);font-size:11px;margin-bottom:6px">继电器 GPIO'+c.relayGpio+'：<b>'+(c.relay?'ON':'OFF')+'</b>'+(k===3?' · 独立手动':'')+'</div>'
+'<div class="row"><button class="btn" '+(en&&!c.ext?'':'disabled')+' onclick="act(this,\'/cmd?c='+k+'&a=ext\',\''+c.name+' 伸出\')">伸出</button>'
+'<button class="btn sec" '+(en&&!c.home?'':'disabled')+' onclick="act(this,\'/cmd?c='+k+'&a=home\',\''+c.name+' 回 HOME\')">回 HOME</button></div></div>'}
function render(){
const d=D,age=Date.now()-lastOk;
$('kLast').textContent=clock(lastOk);
$('dLast').textContent=clock(lastOk)+(online?'':'（已中断 '+Math.round(age/1000)+' 秒）');
$('dApi').innerHTML=online?'<span class="ok">在线</span>':'<span class="bad">离线</span>';
const ban=$('banner');
if(!online){chip('cCom','vCom','bad','离线');ban.className='show';
ban.textContent='与设备通信中断（最后成功 '+clock(lastOk)+'）。显示数据已过期，控制已禁用；ESP32 本地安全控制不受影响，正在自动重连…';
['bStart','bAbort','bReset','bVerAuto','bVerK4','bReset2'].forEach(i=>$(i).disabled=true);
chip('cDev','vDev','warn',d?'数据过期':'未知');chip('cPro','vPro','warn',d?'数据过期':'未知');return}
ban.className='';
chip('cCom','vCom','ok','在线 #'+d.seq);
const cf=d.cylinders.filter(c=>c.conflict);
if(cf.length){ban.className='show';ban.textContent='传感器冲突：'+cf.map(c=>c.name+' HOME GPIO'+c.homeIn.gpio+'(='+c.homeIn.raw+') + EXT GPIO'+c.extIn.gpio+'(='+c.extIn.raw+') 同时有效').join('；')+'。排除接线/传感器问题前禁止自动生产。'}
else if(d.globalFault){ban.className='show';ban.textContent='故障：'+(d.autoFault||d.cylinders.filter(c=>c.fault).map(c=>c.name+' '+c.fault).join('；'))}
chip('cDev','vDev',d.globalFault?'bad':(d.inputsReady?(d.autoReady||d.autoRunning?'ok':'warn'):'info'),d.globalFault?'故障':(d.inputsReady?(d.autoReady||d.autoRunning?'正常':'未确认'):'初始化'));
chip('cPro','vPro',d.globalFault?'bad':(d.autoRunning||d.autoReady?'ok':'warn'),d.globalFault?'已停机':(d.autoRunning?'运行 '+d.autoStep+'/3':(d.autoReady?'就绪':(d.initPhase==='AWAITING_VERIFICATION'?'待验证':'待机'))));
['s1','s2','s3'].forEach((id,i)=>{const n=i+1;let c='step';
if(d.autoRunning||d.autoFaultActive){if(d.autoStep===n)c+=d.autoFaultActive?' bad':' active';else if(d.autoStep>n)c+=' done'}
$(id).className=c});
$('stepBar').style.width=d.autoRunning?Math.min(100,d.stepElapsedMs/d.stepTimeoutMs*100)+'%':'0';
$('autoFault').textContent=d.autoFault?('停机原因：'+d.autoFault):'';
$('bStart').disabled=!(d.autoReady&&!d.autoFaultActive);
$('bAbort').disabled=!d.autoRunning||d.autoState.indexOf('ABORT')>=0;
$('bReset').disabled=!d.globalFault;
$('kCycles').textContent=d.cycleCount;$('kUp').textContent=fmtT(d.uptimeMs);$('kStart').textContent=d.startPressed?'按下':'释放';
$('cylList').innerHTML=d.cylinders.map(cylCard).join('');
const ph=PHASE[d.initPhase]||['warn',d.initPhase];
chip('cInit','vInit',ph[0],ph[1]);
const conf=d.cylinders.slice(0,3).every(c=>c.posConfirmed);
chip('cConf','vConf',conf?'ok':(d.globalFault?'bad':'warn'),conf?'全部确认':(d.globalFault?'无法确认':'未确认'));
$('initBar').style.width=d.initProgress+'%';
$('initTxt').textContent=d.initPhase==='SAMPLING'?('连续采样中：每路输入需连续 '+d.stableSamples+' 次一致（每 '+d.samplePeriodMs+' ms）。此阶段不动作。')
:d.initPhase==='TRIAL_RUN'?'试运行：气缸正按顺序伸出并回 HOME，以验证 HOME/EXT 传感器。可在概览页“中止回 HOME”。':(d.initPhase==='AWAITING_VERIFICATION'&&d.trialCountdownMs>=0)?'归位完成，'+Math.ceil(d.trialCountdownMs/1000)+' 秒后自动试运行（气缸将动作，请确认行程区域安全）。'
:d.initPhase==='AWAITING_VERIFICATION'?'已归位但传感器功能尚未验证（需看到 HOME/EXT 均发生变化）。未验证前不会进入 READY。'
:d.initPhase==='HOMING'?'正在安全归位（仅释放继电器，不会伸出气缸），超时将报故障。':'';
$('podFault').textContent=d.autoFault?('故障：'+d.autoFault):(d.cylinders.some(c=>c.fault)?'故障：'+d.cylinders.filter(c=>c.fault).map(c=>c.fault).join('；'):'');
$('podList').innerHTML=d.cylinders.map(podCard).join('');
$('bVerAuto').disabled=!d.canVerifyAuto;$('bVerK4').disabled=!d.canVerifyK4;$('bReset2').disabled=!d.globalFault;
$('uvState').textContent=d.uvOn?'ON':'OFF';
if(document.activeElement!==$('uvDuty'))$('uvDuty').value=d.uvDuty;uvShow($('uvDuty').value);
$('dSeq').textContent=d.seq;
$('dWifi').textContent=d.wifiConnected?d.staIP+' / '+d.wifiRssi+' dBm':(d.wifiAttempting?'连接中 · ':'')+d.wifiStatusText;
$('dAp').textContent=d.apIP+'（客户端 '+d.apClients+'）';
$('dIn').innerHTML=d.cylinders.map(c=>'<tr><td>'+c.name+'</td><td class="'+(c.conflict?'bad':'')+'">'+inTxt(c.homeIn)+'</td><td class="'+(c.conflict?'bad':'')+'">'+inTxt(c.extIn)+'</td></tr>').join('')
+'<tr><td>START</td><td colspan="2">'+inTxt(d.start)+'</td></tr>';
$('dCyc').innerHTML=d.cycles.length?d.cycles.map(r=>'<tr><td>'+r.id+'</td><td class="'+(r.result==='OK'||r.result==='TEST_OK'?'ok':'bad')+'">'+r.result+'</td><td>'+(r.durMs/1000).toFixed(1)+'s</td><td>'+r.reason+'</td></tr>').join(''):'<tr><td colspan="4">暂无记录</td></tr>';
$('dEv').innerHTML=d.events.length?d.events.map(e=>'<tr><td>'+e+'</td></tr>').join(''):'<tr><td>暂无事件</td></tr>'}
async function poll(){
if(inflight)return;inflight=true;
try{const d=await req('/api');
if(d.seq===lastSeq)throw Error('stale');
D=d;lastSeq=d.seq;lastOk=Date.now();online=true}
catch(e){if(Date.now()-lastOk>3500)online=false}
finally{inflight=false;render()}}
setInterval(()=>{if(online&&Date.now()-lastOk>3500){online=false;render()}},1000);
setInterval(poll,1000);poll();
document.addEventListener('visibilitychange',()=>{if(!document.hidden)poll()});
</script></body></html>)HTML";

void sendJson(int code, const String& body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}

void handleRoot() { server.send_P(200, "text/html; charset=utf-8", PAGE); }
void markClient() {
  lastClientSeenAt = millis();
  clientAlive = true;
}
void handleApi() { markClient(); sendJson(200, makeStatusJson()); }

void handleVerify() {
  markClient();
  const String c = server.arg("c");
  if (pendingVerify || pendingWebStart || pendingManual.pending) {
    sendJson(409, "{\"ok\":false,\"error\":\"command_queue_busy\"}");
    return;
  }
  String reason;
  const bool ok = c == "auto" ? canVerifyAuto(reason) : c == "k4" ? canVerifyK4(reason) : (reason = "invalid_target", false);
  if (!ok) {
    sendJson(409, String("{\"ok\":false,\"error\":") + jsonQuote(reason.c_str()) + "}");
    return;
  }
  pendingVerify = c == "auto" ? 1 : 2;
  sendJson(202, "{\"ok\":true,\"queued\":true}");
}

void handleManualCommand() {
  markClient();
  if (!server.hasArg("c") || !server.hasArg("a")) {
    sendJson(400, "{\"ok\":false,\"error\":\"missing_parameters\"}");
    return;
  }
  const int index = server.arg("c").toInt();
  const String action = server.arg("a");
  if (index < 0 || index > 3 || (action != "ext" && action != "home")) {
    sendJson(400, "{\"ok\":false,\"error\":\"invalid_command\"}");
    return;
  }
  if (pendingManual.pending || pendingVerify || cylinder[index].testActive || (index != K4 && pendingWebStart)) {
    sendJson(409, "{\"ok\":false,\"error\":\"command_queue_busy\"}");
    return;
  }
  if (index != K4 && autoState != AutoState::READY) {
    sendJson(409, "{\"ok\":false,\"error\":\"automatic_cylinders_locked\"}");
    return;
  }
  if (index != K4 && anyAutoCylinderFault()) {
    sendJson(409, "{\"ok\":false,\"error\":\"auto_cylinder_fault_active\"}");
    return;
  }
  if (!startupInputsReady || cylinder[index].motion == Motion::FAULT || sensorConflict((uint8_t)index)) {
    sendJson(409, "{\"ok\":false,\"error\":\"not_ready_or_fault\"}");
    return;
  }
  if (action == "ext" && cylinder[index].motion != Motion::AT_HOME && cylinder[index].motion != Motion::AT_EXT) {
    sendJson(409, "{\"ok\":false,\"error\":\"extend_requires_endpoint\"}");
    return;
  }
  if (action == "home" && cylinder[index].motion != Motion::AT_EXT && cylinder[index].motion != Motion::AT_HOME) {
    sendJson(409, "{\"ok\":false,\"error\":\"home_requires_endpoint\"}");
    return;
  }
  pendingManual.pending = true;
  pendingManual.cylinderIndex = (uint8_t)index;
  pendingManual.extend = action == "ext";
  sendJson(202, "{\"ok\":true,\"queued\":true}");
}

void handleAutoStart() {
  markClient();
  if (pendingWebStart || (pendingManual.pending && pendingManual.cylinderIndex != K4)) {
    sendJson(409, "{\"ok\":false,\"error\":\"command_queue_busy\"}");
    return;
  }
  String reason;
  if (!canStartAutomatic(reason)) {
    sendJson(409, String("{\"ok\":false,\"error\":") + jsonQuote(reason.c_str()) + "}");
    return;
  }
  pendingWebStart = true;
  pendingStartFromWeb = true;
  sendJson(202, "{\"ok\":true,\"queued\":true}");
}

void handleAutoAbort() {
  markClient();
  if (!isAutoRunning()) {
    sendJson(409, "{\"ok\":false,\"error\":\"no_auto_cycle_running\"}");
    return;
  }
  pendingAbort = true;
  sendJson(202, "{\"ok\":true,\"queued\":true}");
}

void handleUv() {
  markClient();
  if (!uvReady) {
    sendJson(503, "{\"ok\":false,\"error\":\"uv_pwm_not_ready\"}");
    return;
  }
  bool changed = false;
  if (server.hasArg("duty")) {
    const String value = server.arg("duty");
    if (value.length() == 0) {
      sendJson(400, "{\"ok\":false,\"error\":\"invalid_duty\"}");
      return;
    }
    for (size_t i = 0; i < value.length(); ++i) {
      if (value[i] < '0' || value[i] > '9') {
        sendJson(400, "{\"ok\":false,\"error\":\"duty_must_be_0_to_255\"}");
        return;
      }
    }
    const long duty = value.toInt();
    if (duty < 0 || duty > UV_PWM_MAX) {
      sendJson(400, "{\"ok\":false,\"error\":\"duty_must_be_0_to_255\"}");
      return;
    }
    uvDuty = (uint8_t)duty;
    if (uvDuty == 0) uvOn = false;
    changed = true;
  }
  if (server.hasArg("on")) {
    const String value = server.arg("on");
    if (value != "0" && value != "1") {
      sendJson(400, "{\"ok\":false,\"error\":\"on_must_be_0_or_1\"}");
      return;
    }
    if (value == "1" && uvDuty == 0) {
      sendJson(409, "{\"ok\":false,\"error\":\"set_nonzero_duty_first\"}");
      return;
    }
    uvOn = value == "1";
    changed = true;
  }
  if (!changed) {
    sendJson(400, "{\"ok\":false,\"error\":\"missing_on_or_duty\"}");
    return;
  }
  sendJson(200, "{\"ok\":true}");
}

// Reset only succeeds when the physical condition has actually cleared.
void handleFaultReset() {
  markClient();
  if (!startupInputsReady) {
    sendJson(409, "{\"ok\":false,\"error\":\"inputs_not_ready\"}");
    return;
  }
  for (uint8_t i = 0; i < 4; ++i) {
    if (sensorConflict(i)) {
      sendJson(409, "{\"ok\":false,\"error\":\"sensor_conflict_still_present\"}");
      return;
    }
  }
  if (!allCylinderInputsStable()) {
    sendJson(409, "{\"ok\":false,\"error\":\"inputs_still_unstable\"}");
    return;
  }
  // The fault is cleared only by the operator, and the cylinder must then re-prove its position:
  // verification state is wiped, motion becomes UNKNOWN and a safe (de-energize only) homing starts.
  const uint32_t now = millis();
  for (uint8_t i = 0; i < 4; ++i) {
    const bool faulted = cylinder[i].motion == Motion::FAULT;
    if (!faulted && !(i <= K3 && autoState == AutoState::FAULT)) continue;
    cylinder[i].posConfirmed = false;
    cylinder[i].testActive = false;
    if (faulted) {
      homeInput[i].clearVerification();
      extInput[i].clearVerification();
    }
    beginHome(i, now);
  }
  autoFault[0] = '\0';
  if (autoState == AutoState::FAULT) autoState = AutoState::POWER_ON_INIT;
  autoVerifyDone = false;
  k4VerifyDone = false;
  autoVerifyReadyAt = 0;
  recordEvent("Fault reset by operator; safe re-homing started");
  sendJson(200, "{\"ok\":true}");
}

void configureWebServer() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api", HTTP_GET, handleApi);
  server.on("/cmd", HTTP_POST, handleManualCommand);
  server.on("/auto/start", HTTP_POST, handleAutoStart);
  server.on("/auto/abort", HTTP_POST, handleAutoAbort);
  server.on("/uv", HTTP_POST, handleUv);
  server.on("/fault/reset", HTTP_POST, handleFaultReset);
  server.on("/diag/verify", HTTP_POST, handleVerify);
  server.onNotFound([]() { sendJson(404, "{\"ok\":false,\"error\":\"not_found\"}"); });
  server.begin();
}

bool wifiCredentialsConfigured() {
  return WIFI_SSID[0] != '\0' && WIFI_PASSWORD[0] != '\0' &&
         strcmp(WIFI_PASSWORD, "PASSWORD") != 0 &&
         strcmp(WIFI_PASSWORD, "REPLACE_WITH_ROUTER_PASSWORD") != 0;
}

void startNetwork() {
  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(false);  // reconnect is handled explicitly in scanWiFi()
  WiFi.mode(WIFI_AP_STA);
  WiFi.setHostname("PET-CUP-B");
  const IPAddress apIP(192, 168, 4, 1);
  const IPAddress apMask(255, 255, 255, 0);
  const bool apConfigOk = WiFi.softAPConfig(apIP, apIP, apMask);
  const bool apOk = apConfigOk && WiFi.softAP(AP_SSID, AP_PASSWORD, 1, false, 4);
  Serial.printf("Fallback AP: %s; AP config: %s\n", apOk ? "OK" : "FAILED", apConfigOk ? "OK" : "FAILED");
  Serial.print("AP URL: http://");
  Serial.println(WiFi.softAPIP());
  Serial.print("ESP32 STA MAC: ");
  Serial.println(WiFi.macAddress());
  stationConnected = false;
  wifiConnectedMessagePrinted = false;
  wifiAttemptInProgress = false;
  lastWiFiAttempt = millis();
  lastWiFiStatusPrint = lastWiFiAttempt;
  if (!wifiCredentialsConfigured()) {
    Serial.println("Set router SSID/password in the sketch before connecting.");
    return;
  }
  Serial.println("Starting router connection; classic ESP32 requires 2.4 GHz.");
  Serial.printf("Router SSID: %s\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  wifiAttemptStartedAt = millis();
  lastWiFiAttempt = wifiAttemptStartedAt;
  lastWiFiStatusPrint = wifiAttemptStartedAt;
  wifiAttemptInProgress = true;
}

void scanWiFi(uint32_t now) {
  const wl_status_t status = WiFi.status();
  const bool wasStationConnected = stationConnected;
  stationConnected = status == WL_CONNECTED;
  if (wasStationConnected && !stationConnected) {
    recordEvent("Router Wi-Fi disconnected");
    lastWiFiAttempt = now;  // retry after the normal interval
  }
  if (stationConnected) {
    wifiAttemptInProgress = false;
    if (!wifiConnectedMessagePrinted) {
      wifiConnectedMessagePrinted = true;
      Serial.println("[WiFi] Router connected.");
      Serial.print("Router IP: http://");
      Serial.println(WiFi.localIP());
      Serial.printf("RSSI: %d dBm; channel: %d\n", WiFi.RSSI(), WiFi.channel());
      recordEvent("Router Wi-Fi connected");
    }
    return;
  }
  wifiConnectedMessagePrinted = false;
  if (!wifiCredentialsConfigured()) return;
  if (wifiAttemptInProgress) {
    if ((uint32_t)(now - wifiAttemptStartedAt) < WIFI_CONNECT_TIMEOUT_MS) {
      if ((uint32_t)(now - lastWiFiStatusPrint) >= WIFI_STATUS_LOG_INTERVAL_MS) {
        lastWiFiStatusPrint = now;
        Serial.printf("[WiFi] Waiting: %s (%d), channel=%d\n", wifiStatusText((int)status), (int)status, (int)WiFi.channel());
      }
      return;
    }
    Serial.printf("[WiFi] Timeout: %s (%d)\n", wifiStatusText((int)status), (int)status);
    recordEvent("Router Wi-Fi connection timeout");
    WiFi.disconnect(false, false);
    wifiAttemptInProgress = false;
    lastWiFiAttempt = now;
    return;
  }
  if ((uint32_t)(now - lastWiFiAttempt) >= WIFI_RETRY_INTERVAL_MS) {
    Serial.println("[WiFi] Retrying router connection...");
    recordEvent("Retrying router Wi-Fi");
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    wifiAttemptStartedAt = now;
    lastWiFiAttempt = now;
    lastWiFiStatusPrint = now;
    wifiAttemptInProgress = true;
  }
}

void printInputDiagnostics(const char* tag) {
  Serial.printf("[INPUT] %s\n", tag);
  for (uint8_t i = 0; i < 4; ++i) {
    Serial.printf("  %s HOME GPIO%u raw=%d active=%d | EXT GPIO%u raw=%d active=%d | pull H=%s E=%s%s\n",
                  cylinder[i].name, homeInput[i].pin, homeInput[i].rawLevel, homeInput[i].active(),
                  extInput[i].pin, extInput[i].rawLevel, extInput[i].active(),
                  homeInput[i].pullup ? "UP" : "NONE", extInput[i].pullup ? "UP" : "NONE",
                  sensorConflict(i) ? "  <== CONFLICT" : "");
  }
}

// End of POWER_ON_INITIALIZATION sampling. Positions stay UNKNOWN until proven; no HOME is assumed.
void finishInitSampling(uint32_t now) {
  startupInputsReady = true;
  previousStartPressed = startInput.active();
  startArmed = !previousStartPressed;
  printInputDiagnostics("power-on sample");
  for (uint8_t i = 0; i < 4; ++i) {
    if (sensorConflict(i) && homeInput[i].stable() && extInput[i].stable()) failSensorConflict(i, now);
    else if (!homeInput[i].stable()) failInputUnstable(i, homeInput[i], "HOME", now);
    else if (!extInput[i].stable()) failInputUnstable(i, extInput[i], "EXT", now);
    else if (sensorConflict(i)) failSensorConflict(i, now);
    else beginHome(i, now);  // safe auto-homing: de-energize only, supervised by MOVE_TIMEOUT_MS
  }
  recordEvent(anyCylinderFault() ? "Power-on diagnostics: FAULT" : "Power-on diagnostics passed; safe homing started");
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < 4; ++i) {
    digitalWrite(RELAY_PINS[i], HIGH);
    pinMode(RELAY_PINS[i], OUTPUT);
    digitalWrite(RELAY_PINS[i], HIGH);
    cylinder[i].relayOn = false;
    cylinder[i].outputDesired = false;
  }
  // GPIO34/35/36/39 are input-only with no internal pull resistors.
  const bool internalPullup[4] = {true, false, false, true};
  for (uint8_t i = 0; i < 4; ++i) {
    homeInput[i].begin(HOME_PINS[i], internalPullup[i], HIGH);
    extInput[i].begin(EXT_PINS[i], internalPullup[i], HIGH);
  }
  startInput.begin(START_PIN, true, LOW);
  pinMode(UV_PIN, OUTPUT);
  digitalWrite(UV_PIN, LOW);
  uvOn = false;
  uvDuty = 0;
  uvReady = ledcAttach(UV_PIN, UV_PWM_HZ, UV_PWM_BITS);
  if (uvReady) {
    ledcWrite(UV_PIN, 0);
    Serial.printf("UV PWM ready: %lu Hz, %u-bit\n", (unsigned long)UV_PWM_HZ, UV_PWM_BITS);
  } else {
    Serial.println("ERROR: UV PWM attach failed; UV remains disabled.");
  }
  startNetwork();
  configureWebServer();
  recordEvent("Controller started");
  initStartedAt = millis();
  Serial.println("ESP32-B started; automatic sequence awaits HOME confirmation.");
  Serial.println("Fallback page: http://192.168.4.1");
}

void loop() {
  const uint32_t now = millis();
  for (uint8_t i = 0; i < 4; ++i) {
    homeInput[i].scan(now);
    extInput[i].scan(now);
  }
  startInput.scan(now);
  server.handleClient();
  scanWiFi(now);

  // Heartbeat supervision and defined network-loss safe state (independent of HTTP handling).
  if (clientAlive && (uint32_t)(now - lastClientSeenAt) >= CLIENT_HEARTBEAT_TIMEOUT_MS) clientAlive = false;
  enforceCommSafeState(now);

  if (!startupInputsReady) {
    const uint32_t elapsed = (uint32_t)(now - initStartedAt);
    if ((allCylinderInputsStable() && elapsed >= INIT_MIN_MS) || elapsed >= INIT_WINDOW_MS) finishInitSampling(now);
  }
  // Safety logic below is independent of Wi-Fi/HTTP state.
  if (startupInputsReady) {
    for (uint8_t i = 0; i < 4; ++i) scanCylinderTravel(i, now);
    evaluateConfirmation();
    handlePhysicalStart(now);
    processRequests(now);
    processAutomaticSequence(now);
    autoVerifyOnBoot(now);
  }
  applyOutputs();
}
