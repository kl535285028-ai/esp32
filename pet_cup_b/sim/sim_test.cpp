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
    sim.level[HOME_PINS[i]] = h ? HIGH : LOW;
    sim.level[EXT_PINS[i]] = e ? HIGH : LOW;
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
  printf("T1 active-HIGH sensors, clean boot and operator start\n");
  bootFresh();
  run(100);
  CHECK(!startupInputsReady, "inputs not ready after 100 ms");
  CHECK(contains(api(), "\"initPhase\":\"SAMPLING\""), "UI phase = SAMPLING");
  run(12000);
  CHECK(startupInputsReady && autoState == AutoState::READY, "stable HOME signals enter READY");
  CHECK(!anyEnergized(), "boot never energizes any relay or starts a trial");
  CHECK(cylinder[K1].posConfirmed && !sensorsVerified(K1), "HOME indicated without claiming sensor verification");
  CHECK(homeInput[K1].active() && !extInput[K1].active(), "HIGH is active and LOW is inactive");
  CHECK(contains(api(), "\"combo\":\"HOME_HIGH_LOW\""), "HOME combo matches electrical levels");
  String r;
  CHECK(canStartAutomatic(r), "operator may start after clean HOME");
  keepAlive();
  CHECK(server.call("/auto/start") == 202, "production start accepted");
  run(4000);
  CHECK(cycleCount == 1 && autoState == AutoState::READY, "production cycle completed, back to READY");
  CHECK(sim.out[RELAY_PINS[0]] == HIGH, "relay released after cycle");

  printf("T1a K2 waits for both high-active EXT inputs\n");
  bootFresh();
  run(1000);
  plant[K3].stuck = true;
  CHECK(server.call("/auto/start") == 202, "operator starts sequence");
  run(1200);
  CHECK(sim.out[16] == LOW && sim.out[18] == LOW && sim.out[17] == HIGH &&
        extInput[K1].active() && !extInput[K3].active(),
        "K1/K3 energized and K2 off while K3 EXT is inactive");
  plant[K3].stuck = false;
  run(1000);
  CHECK(sim.out[16] == LOW && sim.out[18] == LOW && sim.out[17] == LOW,
        "K2 energizes only after K1 and K3 EXT activate");
  run(850);
  CHECK(sim.out[16] == HIGH && sim.out[17] == HIGH && sim.out[18] == HIGH,
        "K1/K2/K3 relays release after K2 EXT activates");
  run(1000);
  CHECK(cycleCount == 1 && autoState == AutoState::READY, "cycle waits for HOME and returns READY");

  printf("T1b inputs settle after power-on\n");
  bootFresh();
  plant[0].flapHome = 5;
  run(400);
  plant[0].flapHome = 0;
  run(600);
  CHECK(autoState == AutoState::READY && !anyEnergized(), "startup waits for stable HIGH without latching transient levels");

  printf("T1c physical K2/K3 GPIO assignments\n");
  bootFresh();
  sim.level[36] = LOW;  sim.level[39] = HIGH;
  sim.level[34] = HIGH; sim.level[35] = LOW;
  for (int t = 0; t < 800; ++t) { ++sim.now; loop(); }
  CHECK(!homeInput[K2].active() && extInput[K2].active() &&
        homeInput[K3].active() && !extInput[K3].active(),
        "GPIO36/39 select K2 EXT and GPIO34/35 select K3 HOME");
  bootFresh();
  sim.level[36] = HIGH; sim.level[39] = LOW;
  sim.level[34] = LOW;  sim.level[35] = HIGH;
  for (int t = 0; t < 800; ++t) { ++sim.now; loop(); }
  CHECK(homeInput[K2].active() && !extInput[K2].active() &&
        !homeInput[K3].active() && extInput[K3].active(),
        "GPIO36/39 select K2 HOME and GPIO34/35 select K3 EXT");

  printf("T2 HIGH+HIGH on K2 at boot is a latched conflict\n");
  bootFresh();
  plant[1].homeStuck = true; plant[1].extStuck = true;
  run(1000);
  CHECK(cylinder[K2].motion == Motion::FAULT, "K2 faulted");
  CHECK(contains(cylinder[K2].fault, "ACTIVE(HIGH)") && contains(cylinder[K2].fault, "GPIO36") && contains(cylinder[K2].fault, "GPIO39"), "fault reports HIGH and both pins");
  CHECK(!canStartAutomatic(r), "start blocked");
  keepAlive();
  CHECK(server.call("/fault/reset") == 409, "reset refused while conflict persists");
  plant[1].homeStuck = plant[1].extStuck = false;
  run(400);
  CHECK(cylinder[K2].motion == Motion::FAULT, "fault stays latched after inputs recover");
  CHECK(server.call("/fault/reset") == 200, "reset accepted once the conflict is gone");
  run(1000);
  CHECK(autoState == AutoState::READY, "stable HOME enters READY after reset");
  CHECK(!anyEnergized(), "reset never starts a trial");

  printf("T3 LOW+LOW at boot: release and wait for HOME\n");
  bootFresh(0, 0, 400, 0);
  run(1500);
  CHECK(cylinder[K3].motion == Motion::AT_HOME && relayEnergizedMs[2] == 0, "K3 homed without ever energizing relay");

  printf("T4 inactive HOME signal\n");
  bootFresh(400, 0, 0, 0);
  plant[0].stuck = true;
  run(13000);
  CHECK(cylinder[K1].motion == Motion::FAULT && contains(cylinder[K1].fault, "HOME_TIMEOUT") && contains(cylinder[K1].fault, "GPIO32"), "HOME_TIMEOUT names K1 HOME GPIO32");
  CHECK(!anyEnergized(), "homing never energized relay");

  printf("T5 unstable input (K1 HOME flapping 5 ms)\n");
  bootFresh();
  plant[0].flapHome = 5;
  run(3500);
  CHECK(cylinder[K1].motion == Motion::FAULT && contains(cylinder[K1].fault, "INPUT_UNSTABLE") && contains(cylinder[K1].fault, "GPIO32"), "INPUT_UNSTABLE names K1 HOME GPIO32");

  printf("T6 dead EXT sensor fails an operator-started cycle\n");
  bootFresh();
  plant[0].extDead = true;
  run(1000);
  CHECK(autoState == AutoState::READY && !anyEnergized(), "boot does not claim to detect a dead EXT sensor");
  CHECK(server.call("/auto/start") == 202, "operator starts cycle");
  for (int k = 0; k < 12; ++k) { run(1000); keepAlive(); }
  CHECK(cylinder[K1].motion == Motion::FAULT && contains(cylinder[K1].fault, "EXTEND_TIMEOUT") && contains(cylinder[K1].fault, "GPIO33"), "EXT GPIO33 timeout reported");
  CHECK(sim.out[RELAY_PINS[0]] == HIGH && sim.out[RELAY_PINS[2]] == HIGH, "all relays released after fault");

  printf("T7 comm loss -> defined safe state\n");
  bootFresh();
  run(1000);
  plant[0].stuck = true;
  server.call("/auto/start");
  run(300);
  CHECK(isAutoRunning(), "web-started cycle running");
  run(6000);
  CHECK(!clientAlive, "client heartbeat declared lost");
  CHECK(autoState != AutoState::STEP1_K1_K3_EXTEND && autoState != AutoState::STEP2_K2_EXTEND, "web cycle aborted on comm loss");
  CHECK(sim.out[RELAY_PINS[0]] == HIGH, "relays released");

  printf("T8 explicit manual sensor verification\n");
  bootFresh();
  run(1000);
  CHECK(server.call("/diag/verify", {{"c", "k4"}}) == 202, "operator can request K4 verification");
  run(3000);
  CHECK(cylinder[K4].motion == Motion::AT_HOME && sensorsVerified(K4), "K4 moved and returned with both sensors observed");

  printf("\nPassed %d  Failed %d\n", passed, failed);
  return failed ? 1 : 0;
}
