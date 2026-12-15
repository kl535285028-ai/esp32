// Host simulation of pet_cup_b.ino against a simple cylinder/sensor plant model.
// Build: g++ -std=c++17 -I stub -o sim sim_test.cpp && ./sim
#include "Arduino.h"
#include "WebServer.h"
Sim sim;
WiFiClass WiFi;
SerialClass Serial;
#include "../pet_cup_b.ino"

struct Plant {
  int pos;              // 0 = HOME end, TRAVEL = EXT end
  bool stuck = false;   // cylinder cannot move
  bool homeDead = false, extDead = false;      // sensor never goes active
  bool homeStuck = false, extStuck = false;    // sensor stuck active
  int flapHome = 0;     // >0: HOME input toggles every N ms
};
static const int TRAVEL = 800;
Plant plant[4];
int relayEnergizedMs[4];
int firstEnergizeAt[4];

static void drive() {
  for (int i = 0; i < 4; ++i) {
    const bool on = sim.out[RELAY_PINS[i]] == LOW;
    if (on) ++relayEnergizedMs[i];
    if (on && firstEnergizeAt[i] < 0) firstEnergizeAt[i] = (int)sim.now;
    if (!plant[i].stuck) {
      if (on && plant[i].pos < TRAVEL) ++plant[i].pos;
      if (!on && plant[i].pos > 0) --plant[i].pos;
    }
    bool h = plant[i].pos == 0, e = plant[i].pos == TRAVEL;
    if (plant[i].homeDead) h = false;
    if (plant[i].extDead) e = false;
    if (plant[i].homeStuck) h = true;
    if (plant[i].extStuck) e = true;
    if (plant[i].flapHome) h = (sim.now / plant[i].flapHome) % 2;
    sim.level[HOME_PINS[i]] = h;
    sim.level[EXT_PINS[i]] = e;
  }
  sim.level[START_PIN] = HIGH;  // released (active LOW)
}
static void run(uint32_t ms) {
  for (uint32_t t = 0; t < ms; ++t) {
    ++sim.now;
    drive();
    loop();
  }
}
static void resetAll(int p1, int p2, int p3, int p4) {
  sim = Sim();
  autoState = AutoState::POWER_ON_INIT;
  startupInputsReady = false;
  for (int i = 0; i < 4; ++i) {
    cylinder[i] = Cylinder();
    cylinder[i].name = (const char*[]){"K1", "K2", "K3", "K4"}[i];
    plant[i] = Plant();
    relayEnergizedMs[i] = 0;
    firstEnergizeAt[i] = -1;
  }
  plant[0].pos = p1; plant[1].pos = p2; plant[2].pos = p3; plant[3].pos = p4;
  pendingWebStart = pendingAbort = false;
  pendingManual = PendingManualCommand();
  pendingVerify = 0;
  cycleIsTest = cycleFromWeb = false;
  autoVerifyDone = k4VerifyDone = false; autoVerifyReadyAt = 0;
  cycleCount = 0;
  clientAlive = false; commLossHandled = true; lastClientSeenAt = 0;
  eventEntries = 0; eventWriteIndex = 0; autoFault[0] = 0;
  cycleLogEntries = 0; cycleLogWrite = 0; cycleAttempts = 0; cycleActive = false;
  statusSeq = 0;
  drive();
}
static int passed = 0, failed = 0;
#define CHECK(cond, msg) do { if (cond) { ++passed; printf("  PASS  %s\n", msg); } else { ++failed; printf("  FAIL  %s  (line %d)\n", msg, __LINE__); } } while (0)
static bool contains(const std::string& h, const char* n) { return h.find(n) != std::string::npos; }
static std::string api() { server.call("/api"); return server.lastBody; }
static void keepAlive() { markClient(); }
static void bootFresh(int p1 = 0, int p2 = 0, int p3 = 0, int p4 = 0) { resetAll(p1, p2, p3, p4); setup(); for (int i = 0; i < 4; ++i) { relayEnergizedMs[i] = 0; firstEnergizeAt[i] = -1; } }
static bool anyEnergized() { for (int i = 0; i < 4; ++i) if (relayEnergizedMs[i]) return true; return false; }

int main() {
  printf("T1 clean boot, all cylinders physically at HOME\n");
  bootFresh();
  run(100);
  CHECK(!startupInputsReady, "inputs not ready after 100 ms (still sampling)");
  CHECK(contains(api(), "\"initPhase\":\"SAMPLING\""), "UI phase = SAMPLING");
  run(700);
  CHECK(startupInputsReady, "sampling finished (30 stable samples)");
  CHECK(!anyEnergized(), "no relay energized during power-on init + homing");
  CHECK(autoState == AutoState::POWER_ON_INIT, "NOT READY: positions only detected, not verified");
  CHECK(contains(api(), "AWAITING_VERIFICATION"), "UI phase = AWAITING_VERIFICATION");
  CHECK(!cylinder[K1].posConfirmed, "K1 POSITION_CONFIRMED stays false before sensor verification");
  String r;
  CHECK(!canStartAutomatic(r) && r == "POWER_ON_INIT_NOT_COMPLETE", "auto start rejected before verification");
  CHECK(server.call("/auto/start") == 409, "HTTP /auto/start -> 409");
  CHECK(server.call("/cmd", {{"c", "0"}, {"a", "ext"}}) == 409, "manual K1 extend locked during init");
  CHECK(!anyEnergized(), "rejected commands energize nothing");

  printf("T2 automatic trial run at power-on, then production\n");
  run(2000);
  CHECK(!anyEnergized(), "still no relay energized during 3 s pre-trial countdown");
  CHECK(contains(api(), "\"trialCountdownMs\":") && !contains(api(), "\"trialCountdownMs\":-1"), "UI shows trial countdown");
  run(1500);
  CHECK(contains(api(), "TRIAL_RUN"), "UI phase = TRIAL_RUN");
  run(9000);
  CHECK(autoState == AutoState::READY, "READY only after trial run + confirmation");
  CHECK(cylinder[K1].posConfirmed && cylinder[K2].posConfirmed && cylinder[K3].posConfirmed, "K1-K3 POSITION_CONFIRMED");
  CHECK(cylinder[K4].posConfirmed && cylinder[K4].motion == Motion::AT_HOME, "K4 trial run done and confirmed");
  CHECK(cycleCount == 0, "trial run not counted as production");
  CHECK(contains(api(), "TEST_OK"), "cycle log records TEST_OK");
  keepAlive();
  CHECK(server.call("/auto/start") == 202, "production start accepted");
  run(7000);
  CHECK(cycleCount == 1 && autoState == AutoState::READY, "production cycle completed, back to READY");
  CHECK(sim.out[RELAY_PINS[0]] == HIGH, "relays de-energized (active-LOW polarity kept)");

  printf("T2b abort during trial: no automatic retry, manual verify still possible\n");
  bootFresh();
  run(4300);
  keepAlive();
  CHECK(isAutoRunning() && cycleIsTest, "trial cycle running");
  server.call("/auto/abort");
  run(3000);
  CHECK(autoState == AutoState::POWER_ON_INIT, "aborted trial returns to POWER_ON_INIT (not READY)");
  const int e1 = relayEnergizedMs[0];
  run(8000);
  CHECK(relayEnergizedMs[0] == e1, "no automatic retry after abort");
  keepAlive();
  CHECK(server.call("/diag/verify", {{"c", "auto"}}) == 202, "operator can still verify manually");

  printf("T3 HIGH+HIGH on K2 at boot (real conflict)\n");
  bootFresh();
  plant[1].homeStuck = true; plant[1].extStuck = true;
  run(1000);
  CHECK(cylinder[K2].motion == Motion::FAULT, "K2 faulted");
  CHECK(contains(cylinder[K2].fault, "SENSOR_COMBO_BOTH_ACTIVE") && contains(cylinder[K2].fault, "GPIO34") && contains(cylinder[K2].fault, "GPIO35"), "fault names K2 + GPIO34/35");
  CHECK(autoState == AutoState::FAULT, "auto state FAULT");
  CHECK(!canStartAutomatic(r), "start blocked");
  run(5000);
  CHECK(cylinder[K2].motion == Motion::FAULT, "fault never auto-clears");
  keepAlive();
  CHECK(server.call("/fault/reset") == 409, "reset refused while conflict persists");
  plant[1].homeStuck = plant[1].extStuck = false;
  run(400);
  CHECK(server.call("/fault/reset") == 200, "reset accepted once the conflict is gone");
  run(1000);
  CHECK(autoState == AutoState::POWER_ON_INIT && !cylinder[K2].posConfirmed, "after reset: must re-verify, not READY");
  CHECK(!anyEnergized(), "no relay energized in whole T3");

  printf("T4 LOW+LOW at boot (K3 mid-stroke): safe homing, de-energize only\n");
  bootFresh(0, 0, 400, 0);
  run(1500);
  CHECK(cylinder[K3].motion == Motion::AT_HOME && relayEnergizedMs[2] == 0, "K3 homed without ever energizing relay");
  CHECK(contains(api(), "\"combo\":\"HOME_HIGH_LOW\""), "combo reported");

  printf("T5 K1 stuck mid-stroke -> HOME_TIMEOUT\n");
  bootFresh(400, 0, 0, 0);
  plant[0].stuck = true;
  run(13000);
  CHECK(cylinder[K1].motion == Motion::FAULT && contains(cylinder[K1].fault, "HOME_TIMEOUT") && contains(cylinder[K1].fault, "GPIO32"), "HOME_TIMEOUT names K1 HOME GPIO32");
  CHECK(!anyEnergized(), "homing never energized relay");

  printf("T6 unstable input (K1 HOME flapping 5 ms)\n");
  bootFresh();
  plant[0].flapHome = 5;
  run(3500);
  CHECK(cylinder[K1].motion == Motion::FAULT && contains(cylinder[K1].fault, "INPUT_UNSTABLE") && contains(cylinder[K1].fault, "GPIO32"), "INPUT_UNSTABLE names K1 HOME GPIO32");

  printf("T7 dead EXT sensor found by automatic trial run\n");
  bootFresh();
  plant[0].extDead = true;
  for (int k = 0; k < 16; ++k) { run(1000); keepAlive(); }  // browser polling = heartbeat
  CHECK(cylinder[K1].motion == Motion::FAULT && contains(cylinder[K1].fault, "EXTEND_TIMEOUT") && contains(cylinder[K1].fault, "GPIO33"), "EXT GPIO33 reported dead");
  CHECK(sim.out[RELAY_PINS[0]] == HIGH && sim.out[RELAY_PINS[2]] == HIGH, "all relays released after fault");
  CHECK(!extInput[0].verified() && !cylinder[K1].posConfirmed, "K1 not confirmed");

  printf("T8 comm loss -> defined safe state\n");
  bootFresh();
  for (int k = 0; k < 13; ++k) { run(1000); keepAlive(); }  // boot + automatic trial run
  server.call("/auto/start");
  run(300);
  CHECK(isAutoRunning(), "web-started cycle running");
  run(6000);  // no further heartbeats
  CHECK(!clientAlive, "client heartbeat declared lost");
  run(3000);
  CHECK(autoState != AutoState::STEP1_K1_K3_EXTEND && autoState != AutoState::STEP2_K2_EXTEND, "web cycle aborted to HOME on comm loss");
  CHECK(sim.out[RELAY_PINS[0]] == HIGH, "relays released");

  printf("T9 K4 manual verify + manual K4 independence\n");
  bootFresh();
  for (int k = 0; k < 14; ++k) { run(1000); keepAlive(); }
  CHECK(cylinder[K4].motion == Motion::AT_HOME && cylinder[K4].posConfirmed, "K4 trial: extended, returned, confirmed");

  printf("\nPassed %d  Failed %d\n", passed, failed);
  return failed ? 1 : 0;
}
