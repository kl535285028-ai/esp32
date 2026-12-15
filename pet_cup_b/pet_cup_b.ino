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
  bool posConfirmed = false;  // stable HOME indication, not proof that the sensors work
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

void failSensorConflict(uint8_t i, uint32_t now) {
  char detail[72];
  snprintf(detail, sizeof(detail), "%s HOME GPIO%u + EXT GPIO%u both ACTIVE(LOW)", cylinder[i].name,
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
  if (h && e) return "CONFLICT_LOW_LOW";
  if (h) return "HOME_LOW_HIGH";
  if (e) return "EXT_HIGH_LOW";
  return "UNKNOWN_HIGH_HIGH";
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

// A clean HOME reading establishes the indicated position, not sensor health.
void evaluateConfirmation() {
  for (uint8_t i = 0; i < 4; ++i) {
    Cylinder& c = cylinder[i];
    if (c.motion == Motion::FAULT || c.posConfirmed) continue;
    if (c.motion == Motion::AT_HOME && cleanHome(i)) {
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
    // READY requires stable HOME indications; no automatic trial movement.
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
  else if (autoState == AutoState::POWER_ON_INIT) initPhase = anyAutoHoming() ? "HOMING" : "AWAITING_HOME";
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

// Ordinary string literals keep Arduino sketch preprocessing from treating JavaScript as C++.
const char PAGE[] PROGMEM =
"<!doctype html>\n"
"<html lang=\"zh-CN\">\n"
"<head>\n"
"<meta charset=\"utf-8\">\n"
"<meta name=\"viewport\" content=\"width=device-width,initial-scale=1,viewport-fit=cover\">\n"
"<meta name=\"apple-mobile-web-app-capable\" content=\"yes\">\n"
"<title>PET CUP 控制台</title>\n"
"<style>\n"
":root{color-scheme:dark;--bg:#0b1118;--panel:#151e28;--line:#293440;--text:#eef3f4;--muted:#a3b0bb;--accent:#77d7be;--red:#ff8b89;--amber:#f2c578}\n"
"*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}\n"
"html,body{margin:0;min-height:100%;background:var(--bg);color:var(--text);font:15px/1.5 -apple-system,BlinkMacSystemFont,\"Segoe UI\",sans-serif;-webkit-text-size-adjust:100%}\n"
"body{padding:0 env(safe-area-inset-right) calc(90px + env(safe-area-inset-bottom)) env(safe-area-inset-left)}\n"
"button,input{font:inherit}button{cursor:pointer;touch-action:manipulation}button:disabled{opacity:.42;cursor:not-allowed}\n"
"button:focus-visible,summary:focus-visible,input:focus-visible{outline:2px solid var(--accent);outline-offset:3px}\n"
".wrap{width:min(100%,760px);margin:auto;padding-left:20px;padding-right:20px}\n"
"header{border-bottom:1px solid var(--line);background:#101820}\n"
".top{min-height:72px;display:flex;align-items:center;justify-content:space-between;gap:12px}\n"
".brand{font-size:15px;font-weight:750;letter-spacing:.13em}.brand small{display:block;color:var(--muted);font-size:10px;font-weight:600;letter-spacing:.12em}\n"
".connection{font-size:12px;color:var(--muted);white-space:nowrap}.dot{display:inline-block;width:7px;height:7px;border-radius:50%;background:currentColor;margin-right:6px;vertical-align:1px}\n"
".connection.online{color:var(--accent)}.connection.offline{color:var(--red)}\n"
"main{padding-top:25px}.view{display:none}.view.on{display:block}\n"
".eyebrow{margin:0 0 6px;color:var(--accent);font-size:10px;font-weight:750;letter-spacing:.18em;text-transform:uppercase}\n"
"h1{font-size:27px;line-height:1.2;letter-spacing:.01em;margin:0 0 8px}h2{font-size:16px;margin:0}h3{font-size:15px;margin:0}\n"
".sub,.muted{color:var(--muted)}.sub{margin:0 0 22px;font-size:13px}\n"
".card{background:var(--panel);border:1px solid var(--line);border-radius:16px;padding:20px;margin:0 0 14px}\n"
".card-head{display:flex;align-items:flex-start;justify-content:space-between;gap:12px;margin-bottom:16px}\n"
".tag{border:1px solid var(--line);border-radius:999px;padding:4px 10px;color:var(--muted);font-size:12px;white-space:nowrap}\n"
".tag.good{color:var(--accent);border-color:#376459}.tag.bad{color:var(--red);border-color:#744447}.tag.warn{color:var(--amber);border-color:#705b3e}\n"
".hero{padding:24px}.hero h2{font-size:25px;margin:4px 0}.hero p{margin:0;color:var(--muted);font-size:13px}\n"
".statusline{display:flex;justify-content:space-between;align-items:flex-start;gap:16px}\n"
".rule{height:1px;background:var(--line);margin:20px 0}\n"
".actions{display:flex;gap:10px;flex-wrap:wrap}\n"
".btn{border:1px solid var(--line);border-radius:10px;min-height:48px;padding:10px 16px;color:var(--text);background:#202c37;font-weight:700;flex:1}\n"
".btn.primary{background:var(--accent);color:#09221c;border-color:var(--accent)}\n"
".btn.danger{color:#ffd2d0;background:#49282b;border-color:#82474b}\n"
".btn:active:not(:disabled){filter:brightness(.88)}.btn.busy{opacity:.55}\n"
".metrics{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}\n"
".metric{min-width:0}.metric small{display:block;font-size:12px;color:var(--muted)}.metric strong{display:block;font-size:16px;margin-top:3px;overflow-wrap:anywhere}\n"
".flow{display:flex;gap:8px;align-items:center;color:var(--muted);font-size:12px;flex-wrap:wrap}\n"
".flow span.active{color:var(--accent);font-weight:700}.flow i{font-style:normal;color:#667580}\n"
".notice{display:none;margin:18px auto 0;padding:14px 16px;border:1px solid #82474b;background:#322125;border-radius:12px;color:#ffd2d0;font-size:13px}\n"
".notice.show{display:block}.notice strong{display:block;font-size:14px;margin-bottom:3px}.notice p{margin:0}\n"
".grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}.grid .card{margin:0}\n"
".cyl-title{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:16px}\n"
".signals{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:16px}\n"
".signal{background:#101820;border-radius:10px;padding:10px}.signal small{display:block;color:var(--muted);font-size:11px}.signal b{font-size:13px}.signal b.active{color:var(--accent)}\n"
".fault-text{color:var(--red);font-size:13px;margin:0 0 14px;overflow-wrap:anywhere}\n"
".small{font-size:12px;color:var(--muted);margin:8px 0 0}.detail-row{display:flex;justify-content:space-between;gap:16px;padding:11px 0;border-bottom:1px solid var(--line);font-size:13px}\n"
".detail-row:last-child{border-bottom:0}.detail-row span:first-child{color:var(--muted)}.detail-row span:last-child{text-align:right;overflow-wrap:anywhere}\n"
"details{border-top:1px solid var(--line);margin-top:16px;padding-top:14px}summary{cursor:pointer;color:var(--accent);font-weight:650;font-size:13px}\n"
".raw{font-size:12px;line-height:1.6;color:var(--muted);overflow-wrap:anywhere}\n"
"table{width:100%;border-collapse:collapse;font-size:12px}th,td{text-align:left;padding:9px 5px;border-bottom:1px solid var(--line);vertical-align:top;overflow-wrap:anywhere}th{color:var(--muted);font-weight:500}\n"
"input[type=range]{width:100%;accent-color:var(--accent);margin:20px 0}\n"
".uv-value{font-size:34px;font-weight:700}.uv-value small{font-size:14px;color:var(--muted);font-weight:400}\n"
"nav{position:fixed;bottom:0;left:0;right:0;z-index:5;background:#101820;border-top:1px solid var(--line);padding-bottom:env(safe-area-inset-bottom)}\n"
".nav-inner{width:min(100%,760px);margin:auto;display:grid;grid-template-columns:repeat(4,1fr)}\n"
"nav button{height:64px;border:0;background:transparent;color:var(--muted);font-size:13px;font-weight:650}\n"
"nav button.on{color:var(--accent);box-shadow:inset 0 2px var(--accent)}\n"
"#toast{position:fixed;bottom:calc(78px + env(safe-area-inset-bottom));left:20px;right:20px;z-index:10;max-width:720px;margin:auto;padding:12px 16px;border:1px solid var(--line);border-radius:10px;background:#24323d;opacity:0;pointer-events:none;transition:opacity .2s}\n"
"#toast.show{opacity:1}#toast.err{border-color:var(--red);color:#ffd2d0}\n"
"@media(max-width:480px){.wrap{padding-left:16px;padding-right:16px}.grid{grid-template-columns:1fr}.hero{padding:20px}.metrics{gap:6px}.metric strong{font-size:14px}.btn{min-width:100px}}\n"
"</style>\n"
"</head>\n"
"<body>\n"
"<header><div class=\"top wrap\"><div class=\"brand\">PET CUP<small>SCREEN PRINTING · 控制台</small></div><div id=\"connection\" class=\"connection offline\"><span class=\"dot\"></span>连接中</div></div></header>\n"
"<div class=\"wrap\"><div id=\"notice\" class=\"notice\" role=\"alert\"><strong id=\"noticeTitle\"></strong><p id=\"noticeText\"></p></div></div>\n"
"<main class=\"wrap\">\n"
"<section id=\"overview\" class=\"view on\">\n"
"<p class=\"eyebrow\">OVERVIEW</p><h1>设备概览</h1><p class=\"sub\">查看状态，启动或中止一次生产。</p>\n"
"<div class=\"card hero\">\n"
"<div class=\"statusline\"><div><p class=\"eyebrow\">设备状态</p><h2 id=\"machineState\">等待连接</h2><p id=\"machineHint\">正在读取设备状态</p></div><span id=\"stateTag\" class=\"tag\">未知</span></div>\n"
"<div class=\"rule\"></div><div class=\"flow\" id=\"flow\"><span>① K1 + K3 伸出</span><i>→</i><span>② K2 伸出</span><i>→</i><span>③ 返回原位</span></div>\n"
"<div class=\"rule\"></div>\n"
"<div class=\"actions\"><button id=\"start\" class=\"btn primary\" data-control disabled onclick=\"act(this,'/auto/start','启动命令已受理')\">启动一轮</button><button id=\"abort\" class=\"btn danger\" data-control disabled onclick=\"abortAuto(this)\">中止回原位</button><button id=\"reset\" class=\"btn\" data-control disabled onclick=\"act(this,'/fault/reset','复位命令已受理')\">故障复位</button></div>\n"
"<p class=\"small\">中止会释放继电器并尝试回原位，不代替硬件急停。</p>\n"
"</div>\n"
"<div class=\"card\"><div class=\"card-head\"><h2>运行信息</h2><span class=\"tag\">本次上电</span></div><div class=\"metrics\">\n"
"<div class=\"metric\"><small>完成数量</small><strong id=\"cycles\">—</strong></div><div class=\"metric\"><small>运行时长</small><strong id=\"uptime\">—</strong></div><div class=\"metric\"><small>启动按钮</small><strong id=\"startInput\">—</strong></div>\n"
"</div></div>\n"
"</section>\n"
"<section id=\"cylinders\" class=\"view\">\n"
"<p class=\"eyebrow\">CYLINDERS</p><h1>气缸控制</h1><p class=\"sub\">查看两端信号；动作前请确认行程区域安全。</p>\n"
"<div id=\"cylinderList\" class=\"grid\"></div>\n"
"</section>\n"
"<section id=\"uv\" class=\"view\">\n"
"<p class=\"eyebrow\">UV CONTROL</p><h1>UV 控制</h1><p class=\"sub\">调整输出强度；设备上电时默认关闭。</p>\n"
"<div class=\"card\"><div class=\"card-head\"><h2>紫外输出</h2><span id=\"uvState\" class=\"tag\">未知</span></div>\n"
"<div class=\"uv-value\"><span id=\"uvValue\">0</span><small> %</small></div>\n"
"<label for=\"uvDuty\" class=\"small\">输出强度</label><input id=\"uvDuty\" data-control type=\"range\" min=\"0\" max=\"255\" value=\"0\" disabled oninput=\"uvShow(this.value)\" onchange=\"uvSet(this.value)\">\n"
"<div class=\"actions\"><button id=\"uvOn\" class=\"btn primary\" data-control disabled onclick=\"act(this,'/uv?on=1','开启命令已受理')\">开启 UV</button><button id=\"uvOff\" class=\"btn\" data-control disabled onclick=\"act(this,'/uv?on=0','关闭命令已受理')\">关闭 UV</button></div>\n"
"<p class=\"small\">强度为 0 时无法开启；通信中断时 UV 将关闭。</p></div>\n"
"</section>\n"
"<section id=\"diagnostics\" class=\"view\">\n"
"<p class=\"eyebrow\">DIAGNOSTICS</p><h1>设备诊断</h1><p class=\"sub\">先查看当前状态，需要时展开详细信息。</p>\n"
"<div class=\"card\"><div class=\"card-head\"><h2>上电检查</h2><span id=\"initState\" class=\"tag\">未知</span></div>\n"
"<p id=\"initHint\" class=\"sub\">等待设备连接</p><div id=\"diagSummary\"></div>\n"
"<p class=\"small\">原位信号正常不代表传感器功能已验证。上电不会自动试运行。</p>\n"
"<details><summary>传感器功能验证</summary><p class=\"small\">验证会让气缸运动，执行前请确认行程区域无人、无物。</p>\n"
"<div class=\"actions\" style=\"margin-top:12px\"><button id=\"verifyAuto\" class=\"btn\" data-control disabled onclick=\"verify(this,'auto')\">验证 K1–K3</button><button id=\"verifyK4\" class=\"btn\" data-control disabled onclick=\"verify(this,'k4')\">验证 K4</button></div></details></div>\n"
"<div class=\"card\"><div class=\"card-head\"><h2>连接状态</h2></div>\n"
"<div class=\"detail-row\"><span>设备通信</span><span id=\"diagConnection\">等待连接</span></div><div class=\"detail-row\"><span>最近通信</span><span id=\"diagLast\">—</span></div><div class=\"detail-row\"><span>路由器</span><span id=\"wifi\">—</span></div><div class=\"detail-row\"><span>设备热点</span><span id=\"ap\">—</span></div></div>\n"
"<div class=\"card\"><h2>高级信息</h2><details><summary>输入电平与故障详情</summary><p class=\"small\">原始电平 0 = LOW，1 = HIGH；有效电平为 0。状态可能因去抖与瞬时原始值不同。</p>\n"
"<div style=\"overflow-x:auto\"><table><thead><tr><th>通道</th><th>原位 HOME</th><th>伸出 EXT</th></tr></thead><tbody id=\"inputs\"></tbody></table></div><div id=\"faultDetails\" class=\"raw\"></div></details>\n"
"<details><summary>生产记录</summary><div style=\"overflow-x:auto\"><table><thead><tr><th>序号</th><th>结果</th><th>耗时</th><th>原因</th></tr></thead><tbody id=\"cycleLog\"></tbody></table></div></details>\n"
"<details><summary>事件记录</summary><div id=\"events\" class=\"raw\"></div></details></div>\n"
"</section>\n"
"</main>\n"
"<nav aria-label=\"页面导航\"><div class=\"nav-inner\"><button class=\"on\" aria-current=\"page\" onclick=\"tab('overview',this)\">概览</button><button onclick=\"tab('cylinders',this)\">气缸</button><button onclick=\"tab('uv',this)\">UV</button><button onclick=\"tab('diagnostics',this)\">诊断</button></div></nav>\n"
"<div id=\"toast\" role=\"status\" aria-live=\"polite\"></div>\n"
"<script>\n"
"const $=id=>document.getElementById(id);\n"
"let D=null,lastOk=0,lastSeq=-1,online=false,inflight=false,toastTimer;\n"
"const escapeText=v=>String(v==null?'':v).replace(/[&<>\"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','\"':'&quot;',\"'\":'&#39;'}[c]));\n"
"const motionText={UNKNOWN:'位置未知',AT_HOME:'已到原位',MOVING_EXT:'正在伸出',AT_EXT:'已伸出',MOVING_HOME:'正在回原位',FAULT:'故障'};\n"
"const phases={SAMPLING:'采样中',HOMING:'等待回原位',AWAITING_HOME:'等待原位信号',TRIAL_RUN:'正在验证',CONFIRMED:'检查完成',FAULT:'检查故障'};\n"
"const faultNames={SENSOR_COMBO_BOTH_ACTIVE:'原位和伸出信号同时有效',INPUT_UNSTABLE:'传感器信号不稳定',HOME_TIMEOUT:'回原位超时',EXTEND_TIMEOUT:'伸出超时',HOME_SENSOR_LOST:'原位信号丢失',EXT_SENSOR_LOST:'伸出信号丢失'};\n"
"const errors={INPUTS_NOT_READY:'输入尚未准备好',POWER_ON_INIT_NOT_COMPLETE:'上电检查尚未完成',AUTO_NOT_READY:'设备尚未就绪',FAULT_ACTIVE_RESET_REQUIRED:'请先排除故障并复位',SENSOR_CONFLICT:'传感器信号冲突',POSITION_NOT_CONFIRMED:'位置未确认',ALL_K1_K2_K3_MUST_BE_HOME:'K1–K3 必须在原位',AUTO_BUSY_OR_FAULT:'设备正在运行或存在故障',K1_K2_K3_MUST_BE_STABLE_AT_HOME:'K1–K3 必须稳定在原位',K4_MUST_BE_STABLE_AT_HOME:'K4 必须稳定在原位',command_queue_busy:'已有命令等待执行',automatic_cylinders_locked:'自动气缸当前不可手动控制',auto_cylinder_fault_active:'气缸存在故障',not_ready_or_fault:'设备未就绪或存在故障',extend_requires_endpoint:'气缸必须位于端点',home_requires_endpoint:'气缸必须位于端点',no_auto_cycle_running:'当前没有运行中的循环',uv_pwm_not_ready:'UV 输出不可用',set_nonzero_duty_first:'请先设置非零强度',inputs_not_ready:'输入尚未准备好',sensor_conflict_still_present:'传感器信号仍然冲突',inputs_still_unstable:'传感器信号仍不稳定'};\n"
"function tab(id,b){document.querySelectorAll('.view').forEach(v=>v.classList.remove('on'));document.querySelectorAll('nav button').forEach(v=>{v.classList.remove('on');v.removeAttribute('aria-current')});$(id).classList.add('on');b.classList.add('on');b.setAttribute('aria-current','page');window.scrollTo(0,0)}\n"
"function toast(text,error){const e=$('toast');e.textContent=text;e.className='show'+(error?' err':'');clearTimeout(toastTimer);toastTimer=setTimeout(()=>e.className='',3000)}\n"
"function fmtTime(ms){const s=Math.floor(ms/1000);return [Math.floor(s/3600),Math.floor(s%3600/60),s%60].map(n=>String(n).padStart(2,'0')).join(':')}\n"
"function clock(t){return t?new Date(t).toLocaleTimeString():'从未'}\n"
"function setTag(id,text,style){const e=$(id);e.textContent=text;e.className='tag'+(style?' '+style:'')}\n"
"function faultSummary(c){return c.conflict&&!c.fault?'原位和伸出信号同时有效':(faultNames[c.faultCode]||'请查看故障详情')}\n"
"async function req(url,method){const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),2500);try{const r=await fetch(url,{method:method||'GET',cache:'no-store',signal:controller.signal});let data;try{data=await r.json()}catch(e){throw Error('设备响应无法读取')}if(!r.ok)throw Error(data.error||('HTTP '+r.status));return data}finally{clearTimeout(timer)}}\n"
"async function act(button,url,message){if(!online){toast('设备离线，命令未发送',true);return}if(button){button.disabled=true;button.classList.add('busy')}try{await req(url,'POST');toast(message||'命令已受理')}catch(e){toast('命令未执行：'+(errors[e.message]||e.message),true)}finally{if(button)button.classList.remove('busy');poll()}}\n"
"function abortAuto(b){if(confirm('中止当前循环并尝试回原位？气缸可能运动。'))act(b,'/auto/abort','中止命令已受理')}\n"
"function verify(b,c){const text=c==='auto'?'K1、K2、K3 将按生产顺序运动一轮。':'K4 将伸出并返回原位。';if(confirm(text+'请确认行程区域无人、无物。'))act(b,'/diag/verify?c='+c,'验证命令已受理')}\n"
"function uvShow(v){$('uvValue').textContent=Math.round(Number(v)/255*100)}\n"
"function uvSet(v){act(null,'/uv?duty='+v,'强度设置已受理')}\n"
"function inputText(i){return 'GPIO'+i.gpio+' · 原始 '+i.raw+' / 有效 '+i.activeLevel+' · '+(i.stable?'稳定':'不稳定')+' · 翻转 '+i.flips+' · '+(i.verified?'已观察双态':'未观察双态')+' · '+(i.pull==='PULLUP'?'内部上拉':'无内部上拉')}\n"
"function signal(name,input){return '<div class=\"signal\"><small>'+name+'</small><b class=\"'+(input.active?'active':'')+'\">'+(input.active?'信号有效':'信号无效')+'</b></div>'}\n"
"function cylCard(c,k){const endpoint=c.motion==='AT_HOME'||c.motion==='AT_EXT';const allowed=online&&D.inputsReady&&(k===3||D.autoManualAllowed)&&!c.fault&&!c.conflict&&!c.testActive&&endpoint;\n"
"return '<div class=\"card\"><div class=\"cyl-title\"><h3>'+escapeText(c.name)+'</h3><span class=\"tag '+(c.fault||c.conflict?'bad':!c.stable?'warn':endpoint?'good':'warn')+'\">'+escapeText(c.fault||c.conflict?'故障':!c.stable?'信号不稳定':(motionText[c.motion]||'位置未知'))+'</span></div>'\n"
"+'<div class=\"signals\">'+signal('原位 HOME',c.homeIn)+signal('伸出 EXT',c.extIn)+'</div>'\n"
"+(c.fault||c.conflict?'<p class=\"fault-text\">'+escapeText(faultSummary(c))+'；请到诊断查看详情。</p>':'')\n"
"+'<div class=\"actions\"><button class=\"btn\" data-control '+(allowed&&!c.ext?'':'disabled')+' onclick=\"act(this,\\'/cmd?c='+k+'&a=ext\\',\\'伸出命令已受理\\')\">伸出</button>'\n"
"+'<button class=\"btn\" data-control '+(allowed&&!c.home?'':'disabled')+' onclick=\"act(this,\\'/cmd?c='+k+'&a=home\\',\\'回原位命令已受理\\')\">回原位</button></div></div>'}\n"
"function render(){\n"
"const d=D;\n"
"$('connection').className='connection '+(online?'online':'offline');$('connection').innerHTML='<span class=\"dot\"></span>'+(online?'设备在线':'设备离线');\n"
"$('diagConnection').textContent=online?'在线':'离线';$('diagLast').textContent=clock(lastOk)+(online?'':'（数据可能已过期）');\n"
"if(!online){document.querySelectorAll('[data-control]').forEach(e=>e.disabled=true);$('notice').className='notice show';$('noticeTitle').textContent='连接中断';$('noticeText').textContent='显示的设备状态可能已过期，网页控制已停用。请到设备现场确认状态。';$('machineState').textContent=d?'状态未知':'等待连接';$('machineHint').textContent='无法确认设备当前状态';setTag('stateTag','离线','bad');setTag('initState','未知','warn');return}\n"
"const faulty=d.globalFault||d.cylinders.some(c=>c.conflict),bad=d.cylinders.filter(c=>c.fault||c.conflict);\n"
"$('notice').className='notice'+(faulty?' show':'');\n"
"if(faulty){$('noticeTitle').textContent=d.autoRunning?'设备故障 · 流程仍在运行':'设备故障';$('noticeText').textContent=bad.length?bad.map(c=>c.name+'：'+faultSummary(c)).join('；')+'。请检查后复位。':'请在诊断中查看故障详情。'}\n"
"let state='等待检查',hint='正在检查输入信号',tag='检查中',style='warn';\n"
"if(faulty){state='设备故障';hint=d.autoRunning?'流程仍在运行，请立即确认设备状态':'请检查诊断信息并排除故障';tag=d.autoRunning?'运行中':'故障';style='bad'}\n"
"else if(d.autoRunning){state=d.autoState.startsWith('ABORTING')?'正在回原位':'运行中';hint='请远离气缸运动区域';tag='运行中';style='good'}\n"
"else if(d.autoReady){state='准备就绪';hint='等待手动启动生产';tag='就绪';style='good'}\n"
"else if(d.initPhase==='HOMING'){state='等待回原位';hint='继电器已释放，气缸可能运动'}\n"
"$('machineState').textContent=state;$('machineHint').textContent=hint;setTag('stateTag',tag,style);\n"
"const steps=$('flow').querySelectorAll('span');steps.forEach((s,i)=>s.className=d.autoRunning&&d.autoStep===i+1?'active':'');\n"
"$('start').disabled=!d.autoReady||d.autoFaultActive;$('abort').disabled=!d.autoRunning||d.autoState.startsWith('ABORTING');$('reset').disabled=!d.globalFault;\n"
"$('cycles').textContent=d.cycleCount;$('uptime').textContent=fmtTime(d.uptimeMs);$('startInput').textContent=d.startPressed?'按下':'释放';\n"
"$('cylinderList').innerHTML=d.cylinders.map(cylCard).join('');\n"
"setTag('uvState',!d.uvReady?'不可用':d.uvOn?'已开启':'已关闭',!d.uvReady?'warn':d.uvOn?'good':'');\n"
"$('uvDuty').disabled=!d.uvReady;$('uvOn').disabled=!d.uvReady||!d.uvDuty;$('uvOff').disabled=!d.uvReady;\n"
"if(document.activeElement!==$('uvDuty')){$('uvDuty').value=d.uvDuty;uvShow(d.uvDuty)}\n"
"setTag('initState',d.autoRunning&&d.initPhase==='CONFIRMED'?'运行中':(phases[d.initPhase]||'未知'),faulty?'bad':d.initPhase==='CONFIRMED'?'good':'warn');\n"
"$('initHint').textContent=d.initPhase==='HOMING'?'继电器已释放，等待原位信号；气缸可能运动。':d.initPhase==='SAMPLING'?'正在采样传感器信号。':d.initPhase==='TRIAL_RUN'?'手动验证正在运行，气缸可能运动。':d.initPhase==='CONFIRMED'?(d.autoRunning?'流程运行中，气缸可能运动。':d.autoReady?'原位信号已确认；等待手动启动。':'检查已完成；当前未达到启动条件。'):d.initPhase==='FAULT'?'检查未完成，请先排除故障。':'等待原位信号。';\n"
"$('diagSummary').innerHTML=d.cylinders.map(c=>'<div class=\"detail-row\"><span>'+escapeText(c.name)+'</span><span>'+escapeText(c.fault||c.conflict?faultSummary(c):!c.stable?'信号不稳定':(motionText[c.motion]||'位置未知'))+'</span></div>').join('');\n"
"$('verifyAuto').disabled=!d.canVerifyAuto;$('verifyK4').disabled=!d.canVerifyK4;\n"
"$('wifi').textContent=d.wifiConnected?d.staIP+' · '+d.wifiRssi+' dBm':(d.wifiAttempting?'连接中':'未连接')+' · '+d.wifiStatusText;\n"
"$('ap').textContent=d.apIP+' · '+d.apClients+' 台设备';\n"
"$('inputs').innerHTML=d.cylinders.map(c=>'<tr><td>'+escapeText(c.name)+'</td><td>'+escapeText(inputText(c.homeIn))+'</td><td>'+escapeText(inputText(c.extIn))+'</td></tr>').join('')+'<tr><td>启动</td><td colspan=\"2\">'+escapeText(inputText(d.start))+'</td></tr>';\n"
"$('faultDetails').innerHTML=(d.autoFault?'<p>自动流程：'+escapeText(d.autoFault)+'</p>':'')+d.cylinders.filter(c=>c.fault).map(c=>'<p>'+escapeText(c.name)+'：'+escapeText(c.fault)+'</p>').join('')||'<p>无故障记录</p>';\n"
"$('cycleLog').innerHTML=d.cycles.length?d.cycles.map(r=>'<tr><td>'+escapeText(r.id)+'</td><td>'+escapeText(r.result)+'</td><td>'+escapeText((r.durMs/1000).toFixed(1))+' 秒</td><td>'+escapeText(r.reason||'—')+'</td></tr>').join(''):'<tr><td colspan=\"4\">暂无记录</td></tr>';\n"
"$('events').innerHTML=d.events.length?d.events.map(e=>'<p>'+escapeText(e)+'</p>').join(''):'<p>暂无事件</p>';\n"
"}\n"
"async function poll(){if(inflight)return;inflight=true;try{const d=await req('/api');if(d.seq===lastSeq)throw Error('stale');D=d;lastSeq=d.seq;lastOk=Date.now();online=true}catch(e){if(Date.now()-lastOk>3500)online=false}finally{inflight=false;render()}}\n"
"setInterval(()=>{if(online&&Date.now()-lastOk>3500){online=false;render()}},1000);setInterval(poll,1000);poll();document.addEventListener('visibilitychange',()=>{if(!document.hidden)poll()});\n"
"</script>\n"
"</body></html>"
;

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
  // The fault is cleared only by the operator; release the relay and recheck HOME.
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
    homeInput[i].begin(HOME_PINS[i], internalPullup[i], LOW);
    extInput[i].begin(EXT_PINS[i], internalPullup[i], LOW);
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
  }
  applyOutputs();
}
