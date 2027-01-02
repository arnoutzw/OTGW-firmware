#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../../src/OTGW-firmware/pidThermostatCore.h"

static bool approx(float a, float b, float eps = 0.05f) {
  return fabsf(a - b) <= eps;
}

// Climbing is on by default. The tests of the ordinary control law go without.
static PidConfig curveOnly() {
  PidConfig cfg;
  cfg.bClimb = false;
  return cfg;
}

static void test_disabled_by_default() {
  PidConfig cfg;
  PidController pid;
  assert(!cfg.bEnabled);
  assert(cfg.bClimb);
  PidStepResult r = pid.step(cfg, 1000);
  assert(r.action == PidAction::None);
  assert(pid.runState == PidRunState::Disabled);
}

static void test_failsafe_without_room_temp() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  PidController pid;
  PidStepResult r = pid.step(cfg, 1000);
  assert(pid.runState == PidRunState::Failsafe);
  assert(r.action == PidAction::None); // never held PIC control yet
}

static void test_weather_curve_and_pid_heating() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fTargetTemp = 20.0f;
  cfg.fCurveSlope = 0.7f;
  cfg.fCurveOffset = 20.0f;
  cfg.fKp = 10.0f;
  cfg.fKi = 0.002f;
  cfg.fMinFlowTemp = 22.0f;
  cfg.fMaxFlowTemp = 45.0f;
  cfg.fDeadband = 0.15f;

  PidController pid;
  pid.onRoomTemp(19.0f, 10000);    // error = +1.0 C (> deadband)
  pid.onOutsideTemp(5.0f, 10000);  // deltaOut = 15.0 C -> baseFlow = 20 + 0.7*15 = 30.5 C

  PidStepResult r = pid.step(cfg, 10000);
  assert(pid.runState == PidRunState::Heating);
  assert(r.action == PidAction::Heat);
  assert(r.chEnable == true);
  // baseFlow=30.5, P=10.0, I=0.002*1.0*10=0.02 -> 40.52 -> rounded 40.5
  assert(approx(pid.fBaseFlow, 30.5f));
  assert(approx(pid.fPTerm, 10.0f));
  assert(approx(r.flowSetpoint, 40.5f));
}

static void test_min_on_off_and_idle_safe_cs() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fTargetTemp = 20.0f;
  cfg.fDeadband = 0.15f;
  cfg.iMinOnSec = 600;
  cfg.iMinOffSec = 300;

  PidController pid;
  pid.onRoomTemp(19.5f, 10000);
  pid.onOutsideTemp(10.0f, 10000);

  // Start heating at t=10s
  PidStepResult r1 = pid.step(cfg, 10000);
  assert(r1.action == PidAction::Heat);
  assert(pid.bHeating == true);

  // Room overshoots to 20.3 C at t=100s (only 90s on < 600s minOnSec) -> MUST stay heating
  pid.onRoomTemp(20.3f, 100000);
  PidStepResult r2 = pid.step(cfg, 100000);
  assert(pid.bHeating == true);
  assert(pid.runState == PidRunState::Heating);
  (void)r2;

  // At t=620s (610s on >= 600s minOnSec), error=-0.3 < -0.15 -> turns IDLE with CH=0, CS=8.00
  pid.onRoomTemp(20.3f, 620000);
  PidStepResult r3 = pid.step(cfg, 620000);
  assert(pid.bHeating == false);
  assert(pid.runState == PidRunState::Idle);
  assert(r3.action == PidAction::Idle);
  assert(r3.chEnable == false);
  assert(approx(r3.flowSetpoint, 8.0f)); // >= 8.0 C preserves PIC 60s expiry failsafe!

  // Room drops to 19.5 C at t=700s (only 80s off < 300s minOffSec) -> MUST stay idle
  pid.onRoomTemp(19.5f, 700000);
  PidStepResult r4 = pid.step(cfg, 700000);
  assert(pid.bHeating == false);
  (void)r4;

  // At t=930s (310s off >= 300s minOffSec) -> resumes heating
  pid.onRoomTemp(19.5f, 930000);
  PidStepResult r5 = pid.step(cfg, 930000);
  assert(pid.bHeating == true);
  assert(r5.action == PidAction::Heat);
}

static void test_heartbeat_refresh_and_stale_sensor_failsafe() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fTargetTemp = 20.0f;
  cfg.iSensorTimeoutSec = 300;

  PidController pid;
  pid.onRoomTemp(19.0f, 10000);
  pid.onOutsideTemp(8.0f, 10000);

  PidStepResult r1 = pid.step(cfg, 10000);
  assert(r1.action == PidAction::Heat);

  // 10s later: steady values, < 25s refresh -> no redundant serial send
  pid.onRoomTemp(19.0f, 20000);
  PidStepResult r2 = pid.step(cfg, 20000);
  assert(r2.action == PidAction::None);

  // 25s after last send (t=35s) -> heartbeat refresh fires (< 60s PIC timeout)
  pid.onRoomTemp(19.0f, 35000);
  PidStepResult r3 = pid.step(cfg, 35000);
  assert(r3.action == PidAction::Heat);

  // Now stop feeding room temp -> 301s after last Tr (t=336s) -> Failsafe + Release (CH=1, CS=0)
  PidStepResult r4 = pid.step(cfg, 336000);
  assert(pid.runState == PidRunState::Failsafe);
  assert(r4.action == PidAction::Release);
  assert(r4.chEnable == true);
  assert(approx(r4.flowSetpoint, 0.0f));

  // Subsequent tick while still in failsafe does not spam Release
  PidStepResult r5 = pid.step(cfg, 337000);
  assert(r5.action == PidAction::None);
}

static void test_dhw_freezes_integral() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fTargetTemp = 20.0f;
  cfg.fKi = 0.01f;

  PidController pid;
  pid.onRoomTemp(19.0f, 10000);
  pid.onOutsideTemp(10.0f, 10000);
  pid.step(cfg, 10000);
  const float iBefore = pid.fITerm;
  assert(iBefore > 0.0f);

  // DHW active (slave bit 2 = 0x04) -> integral must NOT grow during shower
  pid.onSlaveStatus(0x04);
  pid.onRoomTemp(19.0f, 20000);
  pid.step(cfg, 20000);
  assert(approx(pid.fITerm, iBefore, 0.0001f));

  // DHW off -> integral resumes
  pid.onSlaveStatus(0x02);
  pid.onRoomTemp(19.0f, 30000);
  pid.step(cfg, 30000);
  assert(pid.fITerm > iBefore);
}

static void test_isense_setpoint_input_and_ha_independence() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.bFollowIsense = true;
  cfg.bSyncToIsense = false;
  cfg.fTargetTemp = 19.0f;

  PidController pid;
  // First TrSet after boot just baselines lastObservedIsenseTrSet (does not clobber persisted target)
  assert(!pid.onIsenseTrSet(cfg, 18.0f, 1000));
  assert(approx(cfg.fTargetTemp, 19.0f));

  // Unchanged TrSet from iSense does NOT clobber HA target
  pid.onExternalTargetSet(cfg, 20.5f, 5000);
  assert(approx(cfg.fTargetTemp, 20.5f));
  assert(!pid.onIsenseTrSet(cfg, 18.0f, 45000));
  assert(approx(cfg.fTargetTemp, 20.5f));

  // Physical dial turn on iSense (18.0 -> 21.0) immediately updates PID target!
  assert(pid.onIsenseTrSet(cfg, 21.0f, 87000));
  assert(approx(cfg.fTargetTemp, 21.0f));

  // With bSyncToIsense enabled, HA sets 19.5 -> 42s fallback blip to 18.0 is suppressed!
  cfg.bSyncToIsense = true;
  pid.onExternalTargetSet(cfg, 19.5f, 100000);
  assert(!pid.onIsenseTrSet(cfg, 18.0f, 142000)); // 42s fallback ignored
  assert(approx(cfg.fTargetTemp, 19.5f));
  assert(!pid.onIsenseTrSet(cfg, 19.5f, 184000)); // confirmation ignored
  assert(approx(cfg.fTargetTemp, 19.5f));

  // After 95s window expires, a real dial turn on iSense (19.5 -> 20.0) is adopted again!
  assert(pid.onIsenseTrSet(cfg, 20.0f, 200000));
  assert(approx(cfg.fTargetTemp, 20.0f));
}

static void test_disable_and_mode_off() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.bModeHeat = true;
  cfg.fTargetTemp = 20.0f;

  PidController pid;
  pid.onRoomTemp(19.0f, 10000);
  pid.step(cfg, 10000);
  assert(pid.runState == PidRunState::Heating);

  // Switch HVAC mode to OFF -> actively holds CH=0, CS=8.00
  cfg.bModeHeat = false;
  PidStepResult rOff = pid.step(cfg, 15000, true);
  assert(pid.runState == PidRunState::Off);
  assert(rOff.action == PidAction::Idle);
  assert(rOff.chEnable == false);
  assert(approx(rOff.flowSetpoint, 8.0f));

  // Disable PID -> immediately releases PIC control back to iSense (CH=1, CS=0)
  cfg.bEnabled = false;
  PidStepResult rDis = pid.step(cfg, 16000, true);
  assert(pid.runState == PidRunState::Disabled);
  assert(rDis.action == PidAction::Release);
  assert(rDis.chEnable == true);
  assert(approx(rDis.flowSetpoint, 0.0f));
}

static void test_millis_rollover() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fTargetTemp = 20.0f;
  cfg.iSensorTimeoutSec = 300;

  PidController pid;
  const uint32_t nearMax = 0xFFFFFF00UL;
  pid.onRoomTemp(19.0f, nearMax);
  pid.onOutsideTemp(8.0f, nearMax);
  PidStepResult r1 = pid.step(cfg, nearMax);
  assert(r1.action == PidAction::Heat);

  // Wrap past 0xFFFFFFFF to +30s
  const uint32_t wrapped = static_cast<uint32_t>(nearMax + 30000U);
  pid.onRoomTemp(19.0f, wrapped);
  PidStepResult r2 = pid.step(cfg, wrapped);
  assert(pid.runState == PidRunState::Heating);
  assert(r2.action == PidAction::Heat);
}

// Feeds a constant room temperature every 10 s from fromMs up to and including toMs.
static PidStepResult run(PidController &pid, PidConfig &cfg, float room, uint32_t fromMs, uint32_t toMs) {
  PidStepResult r;
  for (uint32_t t = fromMs; t <= toMs; t += 10000) {
    pid.onRoomTemp(room, t);
    pid.onOutsideTemp(10.0f, t);
    r = pid.step(cfg, t);
  }
  return r;
}

static void test_short_target_dip_does_not_stop() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fTargetTemp = 20.0f;
  PidController pid;
  pid.onSlaveStatus(0x02);
  run(pid, cfg, 19.5f, 10000, 1000000);   // long past iMinOnSec
  assert(pid.bHeating);

  // Target 2 C lower for just under 5 minutes, then back: CH stays on throughout.
  pid.onExternalTargetSet(cfg, 18.0f, 1005000);
  run(pid, cfg, 19.5f, 1010000, 1300000);
  assert(pid.bHeating);
  pid.onExternalTargetSet(cfg, 20.0f, 1305000);
  run(pid, cfg, 19.5f, 1310000, 1400000);
  assert(pid.bHeating);
  assert(!pid.bAboveBand);

  // A lasting lower target does stop it, after the confirmation.
  pid.onExternalTargetSet(cfg, 18.0f, 1405000);
  run(pid, cfg, 19.5f, 1410000, 1700000);
  assert(pid.bHeating);
  PidStepResult r = run(pid, cfg, 19.5f, 1710000, 1710000);
  assert(!pid.bHeating);
  assert(r.action == PidAction::Idle);
}

static void test_flow_setpoint_moves_gradually() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fTargetTemp = 20.0f;
  cfg.fKi = 0.0f;
  PidController pid;
  run(pid, cfg, 19.5f, 10000, 100000);
  const float before = pid.fOutputFlow;   // 27 + 5 = 32
  assert(approx(before, 32.0f));
  cfg.fTargetTemp = 19.5f;                // wants 26.65
  run(pid, cfg, 19.5f, 110000, 110000);
  assert(before - pid.fOutputFlow <= 0.25f);
  run(pid, cfg, 19.5f, 120000, 160000);   // one minute in total
  assert(approx(before - pid.fOutputFlow, 1.0f, 0.11f));
  run(pid, cfg, 19.5f, 170000, 600000);
  assert(approx(pid.fOutputFlow, 26.65f, 0.11f));
}

static void test_takeover_keeps_running_boiler_on() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fTargetTemp = 20.0f;
  PidController pid;
  pid.onSlaveStatus(0x02);                // boiler heats for the iSense
  PidStepResult r = run(pid, cfg, 20.05f, 10000, 10000); // inside the deadband
  assert(r.action == PidAction::Heat);

  PidController cold;
  cold.onSlaveStatus(0x00);
  r = run(cold, cfg, 20.05f, 10000, 10000);
  assert(r.action == PidAction::Idle);

  PidController warm;                     // too warm: no reason to go on
  warm.onSlaveStatus(0x02);
  r = run(warm, cfg, 20.5f, 10000, 10000);
  assert(r.action == PidAction::Idle);
}

static void test_integral_holds_while_boiler_does_not_follow() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fTargetTemp = 20.0f;
  PidController pid;
  pid.onSlaveStatus(0x00);
  run(pid, cfg, 19.0f, 10000, 3600000);
  assert(pid.bHeating);
  assert(pid.fITerm == 0.0f);
  pid.onSlaveStatus(0x02);
  run(pid, cfg, 19.0f, 3610000, 3700000);
  assert(pid.fITerm > 0.1f);
}

// Water that stays behind the setpoint: a heat pump at its maximum, which quiet
// hours lower. The integral waits, but still goes down above target.
static void test_integral_holds_while_water_lags() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fTargetTemp = 19.0f;
  PidController pid;
  uint32_t t = 1000;
  auto run = [&](float room, float water, uint8_t status, int steps) {
    for (int k = 0; k < steps; k++, t += 10000) {
      pid.onRoomTemp(room, t);
      pid.onOutsideTemp(6.0f, t);
      if (water > 0) pid.onBoilerTemp(water, t);
      pid.onSlaveStatus(status);
      pid.step(cfg, t);
    }
  };
  run(18.8f, 25.0f, 0x02, 2);
  const float start = pid.fITerm;
  run(18.8f, 25.0f, 0x02, 360);            // asks about 31, gets 25
  assert(pid.bHeating && pid.bLags);
  assert(approx(pid.fITerm, start, 0.001f));
  run(18.8f, pid.fSlewedFlow - 0.5f, 0x02, 90);  // caught up: counts again
  assert(!pid.bLags && pid.fITerm > start + 0.3f);
  const float built = pid.fITerm;
  run(19.1f, 20.0f, 0x02, 90);             // behind, but above target: goes down
  assert(pid.bLags && pid.fITerm < built - 0.1f);
  run(18.8f, 20.0f, 0x04, 1);              // hot water: says nothing about heating
  assert(!pid.bLags);
  // Without a recent water temperature it is as before.
  const float held = pid.fITerm;
  run(18.8f, 0.0f, 0x02, 120);
  assert(!pid.bLags && pid.fITerm > held + 0.2f);
  printf("test_integral_holds_while_water_lags passed\n");
}

// After a stop the overshoot takes the integral down again, but never below
// zero, and not when the room is far above target (setback, sun).
static void test_integral_drains_while_idle() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fTargetTemp = 19.0f;
  cfg.fKi = 0.002f;
  PidController pid;
  uint32_t t = 1000;
  auto run = [&](float room, int steps) {
    for (int k = 0; k < steps; k++, t += 10000) {
      pid.onRoomTemp(room, t);
      pid.onOutsideTemp(8.0f, t);
      pid.step(cfg, t);
    }
  };
  // Heating, with the boiler following: builds up.
  pid.onSlaveStatus(0x02);
  run(18.8f, 360);
  assert(pid.bHeating);
  assert(approx(pid.fITerm, 1.44f));
  // Above the band: stops after five minutes, then drains at the same pace.
  run(19.2f, 62);
  assert(!pid.bHeating);
  pid.onSlaveStatus(0x00);
  const float stopped = pid.fITerm;
  run(19.2f, 90);
  assert(approx(pid.fITerm, stopped - 0.36f, 0.02f));
  // Hot water in between: paused.
  const float before = pid.fITerm;
  pid.onSlaveStatus(0x04);
  run(19.2f, 90);
  assert(pid.fITerm == before);
  pid.onSlaveStatus(0x00);
  // A target one degree lower: paused.
  cfg.fTargetTemp = 18.0f;
  run(19.2f, 90);
  assert(pid.fITerm == before);
  cfg.fTargetTemp = 19.0f;
  // Long overshoot: ends at zero, not below.
  run(19.3f, 2000);
  assert(pid.fITerm == 0.0f);
  // A negative integral from a run is left alone while idle.
  pid.fITerm = -2.0f;
  run(19.3f, 90);
  assert(pid.fITerm == -2.0f);
  printf("test_integral_drains_while_idle passed\n");
}

// A winter in a simple house: weather, sun and a heat pump that starts five
// minutes after the request, stays off for an hour after a stop and makes at
// least minHeat kW.
struct Winter { float slope, offset, at5, rms; };
static Winter winter(float offset, float slope, bool learn, float minHeat, float cold, int days) {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fKi = 0.0005f;
  cfg.fCurveOffset = offset;
  cfg.fCurveSlope = slope;
  cfg.bLearnCurve = learn;
  PidController pid;
  uint32_t t = 4000000000UL;  // rolls over on the way
  double room = 19.0, water = 25.0, sq = 0;
  float seen[60];
  for (float &s : seen) s = 19.0f;
  bool pump = false;
  long asked = -1, stopped = -100000, n = 0;
  uint32_t rnd = 7;
  float cloud = 0.5f, front = 0.0f;
  for (long k = 0; k < days * 8640L; k++, t += 10000) {
    if (k % 8640 == 0) {
      rnd = rnd * 1103515245u + 12345u; cloud = ((rnd >> 16) & 1023) / 1023.0f;
      rnd = rnd * 1103515245u + 12345u; front = 0.7f * front + (((rnd >> 16) & 1023) / 1023.0f - 0.5f) * 6.0f;
    }
    const float h = (k % 8640) / 360.0f;
    const float out = 6.0f - cold + front + 3.0f * sinf((h - 9.0f) / 24.0f * 6.2832f);
    const float gain = 0.25f + ((h > 8 && h < 16) ? 1.2f * cloud * sinf((h - 8.0f) / 8.0f * 3.1416f) : 0.0f);
    pid.onRoomTemp(roundf(seen[k % 60] * 100.0f) / 100.0f, t);
    seen[k % 60] = (float)room;
    pid.onOutsideTemp(out, t);
    pid.onBoilerTemp((float)water, t);
    pid.onSlaveStatus(pump ? 0x02 : 0x00);
    const float before = PidController::curveOffset(cfg) + PidController::curveSlope(cfg) * fmaxf(0.0f, 19.0f - out) + pid.fITerm;
    pid.step(cfg, t);
    if (pid.bLearning) assert(fabsf(pid.fBaseFlow + pid.fITerm - before) < 0.005f);  // learning moves nothing by itself
    assert(PidController::curveSlope(cfg) >= 0.199f || !learn);
    if (!pid.bHeating) asked = -1; else if (asked < 0) asked = k;
    const bool on = asked >= 0 && k - asked >= 30 && k - stopped >= 360;
    if (pump && !on) stopped = k;
    pump = on;
    const double least = room + minHeat / 0.15;
    water += pump ? ((pid.fOutputFlow > least ? pid.fOutputFlow : least) - water) / 60.0 : (room - water) / 180.0;
    const double q = 0.15 * (water - room) * (pump ? 1.0 : 0.5);
    room += ((q > 0 ? q : 0) + gain - 0.0825 * (room - out)) / 360.0 / 19.2;
    if (k > days * 4320L) { sq += (room - 19.0) * (room - 19.0); n++; }
  }
  Winter w;
  w.slope = PidController::curveSlope(cfg);
  w.offset = PidController::curveOffset(cfg);
  w.at5 = w.offset + w.slope * 14.0f;
  w.rms = (float)sqrt(sq / n);
  if (!learn) assert(cfg.fLearnedSlope == 0.0f && cfg.fLearnedOffset == 0.0f);
  assert(cfg.fCurveOffset == offset && cfg.fCurveSlope == slope);
  return w;
}

// Whatever curve it starts with, it ends near the same one, also with a heat
// pump that is often at its minimum, and the room is not worse off.
static void test_learning_converges() {
  const float cases[][2] = {{1.5f, 0.0f}, {0.0f, 0.0f}, {1.5f, 6.0f}};
  for (const auto &c : cases) {
    const Winter a = winter(20.0f, 0.7f, true, c[0], c[1], 120), b = winter(17.0f, 0.4f, true, c[0], c[1], 120),
                 d = winter(24.0f, 1.0f, true, c[0], c[1], 120), off = winter(20.0f, 0.7f, false, c[0], c[1], 120);
    printf("  minimum %.1f kW, %.0f colder: flow at 5 C outside %.1f %.1f %.1f, rms %.3f %.3f %.3f (off %.3f)\n",
           c[0], c[1], a.at5, b.at5, d.at5, a.rms, b.rms, d.rms, off.rms);
    assert(fabsf(a.at5 - b.at5) < 2.0f && fabsf(a.at5 - d.at5) < 2.0f);
    assert(a.rms < off.rms + 0.02f && b.rms < off.rms + 0.02f && d.rms < off.rms + 0.02f);
  }
  printf("test_learning_converges passed\n");
}

// When the integral says nothing about the curve, nothing is learned.
static void test_learning_waits() {
  uint32_t t = 0;
  auto run = [&](PidConfig &cfg, PidController &pid, float room, float out, bool hasOut, float water, uint8_t status, int steps) {
    for (int k = 0; k < steps; k++, t += 10000) {
      pid.onRoomTemp(room, t);
      if (hasOut) pid.onOutsideTemp(out, t);
      if (water > 0) pid.onBoilerTemp(water, t);
      pid.onSlaveStatus(status);
      pid.step(cfg, t);
    }
  };
  // room, outside known, water, status, integral, steps, learns
  struct Case { float room; bool out; float water; uint8_t status; float i; int steps; bool learns; } cases[] = {
    {18.90f, true, 33.5f, 0x02, 3.0f, 600, true},    // settled run
    {18.90f, true, 33.5f, 0x02, 3.0f, 300, false},   // not long enough
    {18.50f, true, 33.5f, 0x02, 3.0f, 600, false},   // room still far away
    {18.90f, false, 33.5f, 0x02, 3.0f, 600, false},  // outside temperature unknown
    {18.90f, true, 0.0f, 0x02, 3.0f, 600, false},    // water temperature unknown
    {18.90f, true, 33.5f, 0x06, 3.0f, 600, false},   // hot water
    {18.90f, true, 33.5f, 0x00, 3.0f, 600, false},   // boiler does not follow
    {18.95f, true, 40.0f, 0x02, -3.0f, 600, false},  // at its minimum: water warmer than asked
    {18.95f, true, 27.0f, 0x02, -3.0f, 600, true},
    {18.90f, true, 20.0f, 0x02, 3.0f, 600, false},   // at its maximum: water colder than asked
  };
  for (const Case &c : cases) {
    PidConfig cfg = curveOnly();
    cfg.bEnabled = true;
    cfg.fKi = 0.0f;
    cfg.bLearnCurve = true;
    PidController pid;
    t += 100000000UL;
    run(cfg, pid, 18.7f, 5.0f, c.out, c.water, c.status, 1);
    assert(pid.bHeating);
    pid.fITerm = c.i;
    run(cfg, pid, c.room, 5.0f, c.out, c.water, c.status, c.steps);
    assert((fabsf(cfg.fLearnedOffset) > 0.001f) == c.learns);
    assert(pid.bLearning == c.learns);
    // Switched off, the learned part does not count and stays as it was.
    const float kept = cfg.fLearnedOffset;
    cfg.bLearnCurve = false;
    run(cfg, pid, c.room, 5.0f, true, c.water, c.status, 100);
    assert(cfg.fLearnedOffset == kept && !pid.bLearning && approx(pid.fBaseFlow, 29.8f));
  }
  printf("test_learning_waits passed\n");
}

// With a continuous request a warm room lowers the water but never stops the
// request, and the integral does not run away while the heat pump rests.
static void test_continuous_request() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fTargetTemp = 20.0f;
  cfg.fKp = 8.0f;
  cfg.fDeadband = 1.0f;
  PidController pid;
  uint32_t t = 10000;
  auto run = [&](float room, uint8_t status, int steps) {
    PidStepResult r;
    for (int k = 0; k < steps; k++, t += 10000) {
      pid.onRoomTemp(room, t);
      pid.onOutsideTemp(12.0f, t);
      pid.onBoilerTemp(28.0f, t);
      pid.onSlaveStatus(status);
      r = pid.step(cfg, t);
      if (cfg.bContinuous) assert(pid.runState == PidRunState::Heating && pid.fOutputFlow >= cfg.fMinFlowTemp);
    }
    return r;
  };
  run(20.05f, 0x00, 2);
  assert(pid.runState == PidRunState::Idle);
  cfg.bContinuous = true;                       // starts at once, also inside the dead band
  PidStepResult r = run(20.05f, 0x00, 1);
  assert(r.action == PidAction::Heat && r.chEnable && approx(r.flowSetpoint, 25.2f, 0.11f));
  run(20.05f, 0x02, 360);
  for (int learn = 0; learn < 2; learn++) {
    cfg.bLearnCurve = learn;
    run(20.3f, 0x00, 8640);                     // a day too warm with the heat pump at rest
    assert(pid.fITerm >= PID_LEARN_IDLE_FLOOR_C - 0.01f);
    run(22.5f, 0x00, 8640);                     // far too warm: minimum water, still asked for
    assert(approx(pid.fOutputFlow, cfg.fMinFlowTemp));
  }
  run(19.5f, 0x00, 600);
  assert(pid.fOutputFlow > 27.0f);
  cfg.bModeHeat = false;                        // off is still off
  pid.onRoomTemp(19.5f, t);
  r = pid.step(cfg, t);
  assert(r.action == PidAction::Idle && !r.chEnable);
  cfg.bModeHeat = true;
  run(19.5f, 0x02, 2);
  r = pid.step(cfg, t + 400000);                // stale room temperature still hands over
  assert(r.action == PidAction::Release);
  printf("test_continuous_request passed\n");
}

// A value on the thermostat: sent when it changes, repeated for a PIC that was
// reset, taken back when nothing new comes in or the PID is off.
static void test_thermostat_answer() {
  typedef ThermostatAnswer::Action A;
  ThermostatAnswer p(17, true, 100.0f);
  uint32_t t = 4294900000UL;  // rolls over on the way
  assert(p.step(true, t) == A::Clear && p.step(true, t) == A::None);  // left over from before the start
  assert(!p.onValue(-1.0f, t) && !p.onValue(101.0f, t) && !p.onValue(NAN, t) && !p.bHasValue && p.value() == -1.0f);
  assert(p.onValue(29.0f, t) && p.step(true, t) == A::Set && p.iSent == 29 * 256);
  assert(p.step(true, t += 1000) == A::None);
  assert(p.onValue(0.0f, t) && p.step(true, t) == A::Set && p.iSent == 0);
  assert(p.step(true, t += PID_ANSWER_REFRESH_MS) == A::Set);
  assert(p.step(true, t += PID_ANSWER_REFRESH_MS + 1) == A::Clear && !p.bHasValue);
  assert(p.step(true, t += 1000) == A::None);
  assert(p.onValue(49.9f, t) && p.step(true, t) == A::Set && approx(p.value(), 49.9f, 0.01f));
  assert(p.step(false, t += 1000) == A::Clear && p.step(false, t += 1000) == A::None);
  assert(p.step(true, t += 1000) == A::Set);  // back in charge with a fresh figure
  ThermostatAnswer c(120, false, 65535.0f);
  assert(c.onValue(1234.0f, t) && c.step(true, t) == A::Set && c.iSent == 1234 && c.value() == 1234.0f);
  assert(c.onValue(65535.0f, t) && c.iRaw == 65535 && !c.onValue(65536.0f, t));
  printf("test_thermostat_answer passed\n");
}

// The house as measured in December 2026: a water circuit of 0.147 kWh/K that
// gives off 0.13 to 0.18 kW/K, the air and the walls behind it, and a compressor
// whose own PI on (asked - water) winds up past its maximum. The water sensor
// shows the hot water loop during a hot water run.
struct Step { float hoursTo80; float over; float error; float tooWarm; };

static Step stepResponse(bool follow, float from, float to, float outside, float maxPower, float hotFrom = -1.0f, float hotTo = -1.0f) {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.fTargetTemp = 16.5f;
  cfg.fKp = 8.0f;
  cfg.fKi = 0.0006f;
  cfg.fCurveSlope = 0.6f;
  cfg.fCurveOffset = 27.0f;
  cfg.fMinFlowTemp = 15.0f;
  cfg.bContinuous = true;
  cfg.bClimb = follow;
  PidController pid;
  float room = from, wall = from, water = 25.0f, windup = 0.0f, power = 0.0f, rest = 0.0f;
  bool on = false;
  Step r = {99.0f, 0.0f, 0.0f, 0.0f};
  uint32_t t = 10000;
  for (int k = -180; k < 24 * 360; k++, t += 10000) {
    const float h = k / 360.0f;
    if (k == 0) pid.onExternalTargetSet(cfg, to, t);
    const bool hot = h >= hotFrom && h < hotTo;
    pid.onRoomTemp(roundf(room * 100.0f) / 100.0f, t);
    pid.onOutsideTemp(outside, t);
    pid.onBoilerTemp(hot ? 46.0f : water, t);
    pid.onSlaveStatus(hot ? 0x04 : on ? 0x02 : 0x00);
    pid.step(cfg, t);
    if (k < 0) continue;
    const float e = pid.fOutputFlow - water;
    rest += 10.0f;
    if (hot) { on = false; }
    else if (!on && e >= 3.0f && rest > 300.0f) { on = true; windup = 6.0f; power = 16.0f; }
    if (on && power <= 16.5f && e < -4.0f) { on = false; rest = 0.0f; }
    if (on) {
      windup = PidController::clampf(windup + 0.5f * e / 6.0f, 0.0f, maxPower + 80.0f);
      power += PidController::clampf(PidController::clampf(2.4f * e + windup, 16.0f, maxPower) - power, -0.83f, 0.83f);
      r.tooWarm = fmaxf(r.tooWarm, -e);
    }
    const float made = on ? 0.0845f * power + 0.16f + 0.00139f * power * (water - 35.0f) : 0.0f;
    const float fan = PidController::clampf((water - 30.0f) * 0.017f, 0.0f, 0.3f);
    const float given = (on ? 0.129f + 0.164f * fan : 0.068f) * (water - room);
    const float flow = 0.28f * (wall - room);
    water += (made - given) / 360.0f / 0.147f;
    room += (given + flow - 0.155f * (room - outside)) / 360.0f / 5.2f;
    wall -= flow / 360.0f / 30.0f;
    r.over = fmaxf(r.over, room - to);
    r.error += fabsf(to - room) / 360.0f;
    if (r.hoursTo80 > 90.0f && room >= from + 0.8f * (to - from)) r.hoursTo80 = h;
  }
  return r;
}

// The compressor gives at most 98 %. In quiet hours it stops at 46 %, and some
// runs outside them stayed level at 69 % without a known reason.
static void test_climb_beats_the_curve() {
  const float cases[][4] = {{20.0f, 21.0f, 8.0f, 98.0f}, {19.0f, 20.0f, 3.0f, 98.0f}, {19.1f, 19.6f, 10.6f, 98.0f},
                           {20.0f, 21.0f, 8.0f, 69.0f}, {19.0f, 20.0f, 3.0f, 69.0f}, {18.8f, 20.0f, 10.5f, 46.0f}, {19.1f, 19.6f, 10.6f, 46.0f}};
  for (const auto &c : cases) {
    const Step a = stepResponse(false, c[0], c[1], c[2], c[3]), b = stepResponse(true, c[0], c[1], c[2], c[3]);
    printf("  %.1f -> %.1f at %.1f, %.0f %%: 80 %% in %.1f h (was %.1f), over %.2f (%.2f), error %.2f K.h (%.2f), water too warm %.1f (%.1f)\n",
           c[0], c[1], c[2], c[3], b.hoursTo80, a.hoursTo80, b.over, a.over, b.error, a.error, b.tooWarm, a.tooWarm);
    assert(b.hoursTo80 < a.hoursTo80 && b.error < 0.95f * a.error && b.over <= a.over + 0.05f);
  }
  // Hot water halfway delays it, but does not make it overshoot.
  const float limits[] = {69.0f, 98.0f};
  for (float most : limits) {
    const Step hot = stepResponse(true, 20.0f, 21.0f, 8.0f, most, 1.0f, 1.6f);
    assert(hot.over < 0.15f && hot.hoursTo80 < 6.0f);
  }
  printf("test_climb_beats_the_curve passed\n");
}

static void test_climb_details() {
  PidConfig cfg = curveOnly();
  cfg.bEnabled = true;
  cfg.bContinuous = true;
  cfg.bClimb = true;
  cfg.fKp = 8.0f;
  cfg.fKi = 0.0006f;
  cfg.fCurveSlope = 0.6f;
  cfg.fCurveOffset = 27.0f;
  cfg.fMinFlowTemp = 15.0f;
  cfg.fTargetTemp = 20.0f;
  PidController pid;
  uint32_t t = 10000;
  auto run = [&](float room, float water, uint8_t status, int steps) {
    for (int k = 0; k < steps; k++, t += 10000) {
      pid.onRoomTemp(room, t);
      pid.onOutsideTemp(10.0f, t);
      pid.onBoilerTemp(water, t);
      pid.onSlaveStatus(status);
      pid.step(cfg, t);
    }
    return pid.fOutputFlow;
  };
  // At the target it is the ordinary controller: curve 27 + 0.6 * 10 = 33.
  assert(approx(run(20.0f, 33.0f, 0x02, 60), 33.0f) && !pid.bClimbing && pid.fBoost == 0.0f);
  // A colder room without a new target is for the PID, not a climb.
  run(19.3f, 33.0f, 0x02, 1);
  assert(!pid.bClimbing && approx(pid.fPTerm, 5.6f));
  run(20.0f, 33.0f, 0x02, 60);
  // A new target asks for more at once: 27 + 0.6 * 11 + 10 + 8 is over the
  // maximum of 45, led from 33.
  pid.onExternalTargetSet(cfg, 21.0f, t);
  assert(approx(run(20.0f, 33.0f, 0x02, 1), 33.0f + 0.4f * 12.0f, 0.11f) && approx(pid.fBoost, 10.0f) && pid.bClimbing);
  // A heat pump at rest gets enough to start on; standing or hot water that is
  // warmer than wanted does not matter.
  assert(run(20.0f, 40.5f, 0x00, 1) >= 44.9f);
  // The extra goes down over the last half degree, and only there the integral
  // works faster, while the water follows.
  const float far = pid.fITerm;
  run(20.4f, 44.8f, 0x02, 60);
  assert(approx(pid.fBoost, 10.0f) && pid.fITerm - far < 0.5f);
  const float near = pid.fITerm;
  run(20.75f, 38.0f, 0x04, 60);                 // hot water: it waits
  assert(approx(pid.fBoost, 5.0f) && pid.fITerm == near);
  run(20.75f, 41.0f, 0x02, 360);
  assert(approx(pid.fITerm - near, 1.25f, 0.1f));  // 10 / 0.5 / 4 h * 0.25 for an hour
  // Arrived: the ordinary controller goes on with what the integral found.
  const float taken = pid.fITerm;
  run(20.98f, 38.0f, 0x02, 1);
  assert(!pid.bClimbing && pid.fBoost == 0.0f && approx(pid.fITerm, taken, 0.01f));
  run(20.6f, 38.0f, 0x02, 1);
  assert(!pid.bClimbing);
  // The curve does not learn from it for 12 hours.
  cfg.bLearnCurve = true;
  run(20.95f, 36.0f, 0x02, 11 * 360);
  assert(!pid.bLearning && cfg.fLearnedOffset == 0.0f);
  for (int k = 0; k < 720; k++) run(20.95f, pid.fOutputFlow, 0x02, 1);
  assert(pid.bLearning && cfg.fLearnedOffset > 0.0f);
  cfg.bLearnCurve = false;
  // A lower target ends a climb.
  pid.onExternalTargetSet(cfg, 22.0f, t);
  run(21.0f, 38.0f, 0x02, 1);
  assert(pid.bClimbing);
  pid.onExternalTargetSet(cfg, 17.0f, t);
  run(21.0f, 38.0f, 0x02, 1);
  assert(!pid.bClimbing && pid.fBoost == 0.0f);
  assert(approx(run(21.0f, 38.0f, 0x02, 600), 15.0f));
  // Never above the maximum. Switched off it leaves nothing behind.
  cfg.fMaxFlowTemp = 40.0f;
  pid.onExternalTargetSet(cfg, 22.0f, t);
  assert(run(20.0f, 39.5f, 0x02, 60) <= 40.0f && pid.bClimbing);
  cfg.bClimb = false;
  run(20.0f, 25.0f, 0x02, 1);
  assert(!pid.bClimbing && pid.fBoost == 0.0f);
  // A restart in a cold room is a climb too, in one that is nearly warm it is not.
  cfg.bClimb = true;
  pid = PidController();
  run(21.0f, 35.0f, 0x02, 1);
  assert(pid.bClimbing);
  pid = PidController();
  run(21.7f, 35.0f, 0x02, 1);
  assert(!pid.bClimbing);
  printf("test_climb_details passed\n");
}

static void test_supervisory_controls() {
  PidConfig cfg;
  cfg.bEnabled = true;
  cfg.bModeHeat = true;
  cfg.bLearnCurve = true;
  cfg.bClimb = true;
  cfg.fTargetTemp = 20.0f;
  cfg.fCurveSlope = 0.8f;
  cfg.fCurveOffset = 20.0f;
  cfg.fKp = 2.0f;
  cfg.fKi = 0.0f;

  PidController pid;
  uint32_t t = 10000;
  pid.onRoomTemp(20.0f, t);
  pid.onOutsideTemp(5.0f, t);
  pid.onBoilerTemp(32.0f, t);
  pid.onSlaveStatus(0x02);
  pid.step(cfg, t, true);
  assert(!pid.bClimbing);
  const float basePlain = pid.fBaseFlow;

  // Bounded feed_correction clamps to [-3, +3], slews smoothly, and same-value keepalive returns false.
  assert(pid.setFeedCorrection(5.0f, t));
  assert(!pid.setFeedCorrection(5.0f, t + 1000));
  assert(approx(pid.activeFeedCorrection(t + 1000), 3.0f));
  pid.step(cfg, t + 10000, true);
  assert(pid.fAppliedFeedCorrection > 0.0f && pid.fAppliedFeedCorrection < 0.05f);
  assert(approx(pid.fBaseFlow, basePlain + pid.fAppliedFeedCorrection, 0.005f));
  assert(!pid.bLearning);

  // target_shift clamps to [-0.15, +0.30], shifts both base flow and error,
  // does not trigger climb boost even on cold start with room 0.30 below target,
  // and pauses native learning.
  PidController cold;
  cold.onRoomTemp(19.70f, t);
  cold.onOutsideTemp(5.0f, t);
  cold.onBoilerTemp(32.0f, t);
  cold.onSlaveStatus(0x02);
  assert(cold.setTargetShift(1.0f, t));
  assert(!cold.setTargetShift(1.0f, t + 1000));
  assert(approx(cold.activeTargetShift(t + 1000), 0.30f));
  cold.step(cfg, t + 10000, true);
  assert(approx(cold.fError, 0.60f, 0.005f)); // 20.30 - 19.70
  assert(approx(cold.fBaseFlow, basePlain + 0.8f * 0.30f, 0.005f));
  assert(!cold.bClimbing); // unshifted scheduleError 0.30 <= taper 0.50
  assert(approx(cold.fBoost, 0.0f));
  assert(!cold.bLearning);

  // Negative target_shift clamps to -0.15.
  assert(cold.setTargetShift(-1.0f, t + 20000));
  assert(approx(cold.activeTargetShift(t + 20000), -0.15f));

  // TTL expiry clears internal flags so a 49.7-day rollover cannot resurrect stale values.
  const uint32_t afterTtl = t + 20000 + PID_SUPERVISORY_TTL_MS + 1;
  cold.expireSupervisory(afterTtl);
  assert(!cold.bHasTargetShift);
  assert(approx(cold.activeTargetShift(afterTtl), 0.0f));
  assert(approx(cold.activeTargetShift(t + 20000), 0.0f)); // even if millis wrapped back

  // Disabling clears all supervisory state immediately.
  assert(cold.setFeedCorrection(2.0f, t + 30000));
  assert(cold.setTargetShift(0.15f, t + 30000));
  cfg.bEnabled = false;
  cold.step(cfg, t + 40000, true);
  assert(!cold.bHasFeedCorrection && !cold.bHasTargetShift);
  assert(approx(cold.fAppliedFeedCorrection, 0.0f));
  printf("test_supervisory_controls passed\n");
}

static void test_identification_lease() {
  PidConfig cfg;
  cfg.bEnabled = true;
  cfg.bModeHeat = true;
  cfg.bContinuous = true;
  cfg.bClimb = false;
  cfg.bFollowIsense = true;
  cfg.fTargetTemp = 18.0f;

  PidController pid;
  const uint32_t t = UINT32_MAX - 1000;
  pid.onRoomTemp(18.0f, t);
  pid.onOutsideTemp(5.0f, t);
  pid.step(cfg, t, true);
  assert(pid.bControllingPic);

  assert(!pid.startIdentification(cfg, 1800, -101, t, 3000));
  assert(!pid.startIdentification(cfg, 1800, 151, t, 3000));
  assert(!pid.startIdentification(cfg, 1850, 10, t, 3000));
  assert(!pid.startIdentification(cfg, 1800, 10, t, 0));
  assert(!pid.startIdentification(cfg, 1800, 10, t, 600001));
  assert(pid.startIdentification(cfg, 1800, 10, t, 3000));
  assert(!pid.startIdentification(cfg, 1800, 10, t+10, 3000));
  assert(!pid.setTargetShift(.15f,t+10));
  assert(!pid.setFeedCorrection(1.0f,t+10));
  pid.step(cfg,t+2999,true);
  assert(pid.bIdentificationActive && approx(pid.fError,.10f,.001f));
  pid.step(cfg,t+3000);
  assert(!pid.bIdentificationActive && approx(pid.fError,0.0f,.001f));

  cfg.fTargetTemp = 20.0f;
  pid.onRoomTemp(20.0f, t+5000);
  assert(!pid.startIdentification(cfg, 2000, 101, t+5000, 3000));
  assert(pid.startIdentification(cfg, 2000, -10, t+5000, 3000));
  pid.onExternalTargetSet(cfg,20.0f,t+5001);
  assert(!pid.bIdentificationActive); // even an explicit same-target write
  assert(pid.startIdentification(cfg,2000,-10,t+5002,3000));
  cfg.fTargetTemp = 20.5f; // bypass the setters to test the final guard
  pid.step(cfg,t+5003);
  assert(!pid.bIdentificationActive && approx(pid.fError,.5f,.001f));

  cfg.fTargetTemp = 19.0f;
  pid.onRoomTemp(19.0f,t+6000);
  pid.onIsenseTrSet(cfg,19.0f,t+6000);
  assert(pid.startIdentification(cfg,1900,10,t+6000,3000));
  // Unchanged iSense report must NOT cancel an active identification lease.
  assert(!pid.onIsenseTrSet(cfg,19.0f,t+6001));
  assert(pid.bIdentificationActive);
  assert(!pid.onIsenseTrSet(cfg,19.03f,t+6002));
  assert(pid.bIdentificationActive);
  // Changed iSense report cancels identification.
  assert(pid.onIsenseTrSet(cfg,19.5f,t+6003));
  assert(!pid.bIdentificationActive);

  // Same-base/same-shift renewal within short TTL with expiry check (across rollover).
  pid.onRoomTemp(19.5f,t+6004);
  assert(pid.startIdentification(cfg,1950,10,t+6004,3000));
  assert(!pid.renewIdentification(cfg,1950,-10,t+7000,3000)); // different shift
  assert(!pid.renewIdentification(cfg,1900,10,t+7000,3000));  // different expected base
  assert(!pid.renewIdentification(cfg,1950,10,t+7000,0));     // zero TTL
  assert(!pid.renewIdentification(cfg,1950,10,t+7000,PID_IDENTIFICATION_MAX_TTL_MS+1)); // over short TTL
  assert(pid.renewIdentification(cfg,1950,10,t+8500,3000));   // extends to t+11500
  pid.onRoomTemp(19.5f,t+11499);
  pid.step(cfg,t+11499,true);
  assert(pid.bIdentificationActive && approx(pid.fError,.10f,.001f));
  // Renewal after expiry must fail and clear the lease.
  assert(!pid.renewIdentification(cfg,1950,10,t+11500,3000));
  assert(!pid.bIdentificationActive);

  // Deny lease grants during iSense sync suppression window, allow after window expires.
  cfg.bSyncToIsense = true;
  pid.onExternalTargetSet(cfg, 19.0f, t+12000);
  pid.onRoomTemp(19.0f, t+12000);
  pid.step(cfg, t+12000, true);
  assert(!pid.startIdentification(cfg, 1900, 10, t+12001, 3000));
  assert(!pid.startIdentification(cfg, 1900, 10, t+12000+PID_ISENSE_SYNC_SUPPRESS_MS-1, 3000));
  const uint32_t afterSuppress = t + 12000 + PID_ISENSE_SYNC_SUPPRESS_MS;
  pid.onRoomTemp(19.0f, afterSuppress);
  assert(pid.startIdentification(cfg, 1900, 10, afterSuppress, 3000));
  assert(pid.bIdentificationActive);

  // Explicit mutual exclusion in guardIdentification (direct supervisory state cancels lease).
  pid.bHasTargetShift = true;
  pid.fTargetShift = 0.10f;
  pid.lastTargetShiftMs = afterSuppress;
  pid.step(cfg, afterSuppress+10, true);
  assert(!pid.bIdentificationActive);
  pid.clearSupervisory();

  assert(pid.startIdentification(cfg, 1900, 10, afterSuppress+20, 3000));
  pid.bHasFeedCorrection = true;
  pid.fFeedCorrection = 0.5f;
  pid.lastFeedCorrMs = afterSuppress+20;
  pid.guardIdentification(cfg, afterSuppress+25);
  assert(!pid.bIdentificationActive);
  pid.clearSupervisory();

  assert(pid.startIdentification(cfg, 1900, 10, afterSuppress+30, 3000));
  pid.fAppliedFeedCorrection = 0.25f;
  pid.guardIdentification(cfg, afterSuppress+35);
  assert(!pid.bIdentificationActive);
  pid.clearSupervisory();

  // DHW active cancels identification.
  assert(pid.startIdentification(cfg, 1900, 10, afterSuppress+40, 3000));
  pid.onSlaveStatus(0x04);
  pid.step(cfg, afterSuppress+45);
  assert(!pid.bIdentificationActive);

  // Preserve 17–21 C bounds on start and renewal.
  pid.onSlaveStatus(0x02);
  cfg.fTargetTemp = 17.0f;
  pid.onRoomTemp(17.0f, afterSuppress+50);
  assert(!pid.startIdentification(cfg, 1700, -1, afterSuppress+50, 3000));
  assert(pid.startIdentification(cfg, 1700, 150, afterSuppress+50, 3000));
  cfg.fTargetTemp = 17.9f;
  assert(!pid.renewIdentification(cfg, 1790, 150, afterSuppress+55, 3000));
  assert(!pid.bIdentificationActive);

  cfg.fTargetTemp = 21.0f;
  assert(pid.validIdentificationTarget(cfg, 2100, -150));
  assert(!pid.validIdentificationTarget(cfg, 2100, 1));
  cfg.fTargetTemp = 19.0f;
  assert(pid.validIdentificationTarget(cfg, 1900, 150));
  assert(pid.validIdentificationTarget(cfg, 1900, -150));
  assert(!pid.validIdentificationTarget(cfg, 1900, 151));
  assert(!pid.validIdentificationTarget(cfg, 1900, -151));
  assert(!PidController{}.bIdentificationActive);
}

int main() {
  test_disabled_by_default();
  test_failsafe_without_room_temp();
  test_weather_curve_and_pid_heating();
  test_min_on_off_and_idle_safe_cs();
  test_heartbeat_refresh_and_stale_sensor_failsafe();
  test_dhw_freezes_integral();
  test_isense_setpoint_input_and_ha_independence();
  test_disable_and_mode_off();
  test_short_target_dip_does_not_stop();
  test_flow_setpoint_moves_gradually();
  test_takeover_keeps_running_boiler_on();
  test_integral_holds_while_boiler_does_not_follow();
  test_millis_rollover();
  test_integral_drains_while_idle();
  test_integral_holds_while_water_lags();
  test_continuous_request();
  test_thermostat_answer();
  test_climb_details();
  test_climb_beats_the_curve();
  test_learning_waits();
  test_learning_converges();
  test_supervisory_controls();
  test_identification_lease();
  printf("ALL PID THERMOSTAT TESTS PASSED!\n");
  return 0;
}
