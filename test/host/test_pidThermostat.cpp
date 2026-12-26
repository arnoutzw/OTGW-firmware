#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../../src/OTGW-firmware/pidThermostatCore.h"

static bool approx(float a, float b, float eps = 0.05f) {
  return fabsf(a - b) <= eps;
}

static void test_disabled_by_default() {
  PidConfig cfg;
  PidController pid;
  assert(!cfg.bEnabled);
  PidStepResult r = pid.step(cfg, 1000);
  assert(r.action == PidAction::None);
  assert(pid.runState == PidRunState::Disabled);
}

static void test_failsafe_without_room_temp() {
  PidConfig cfg;
  cfg.bEnabled = true;
  PidController pid;
  PidStepResult r = pid.step(cfg, 1000);
  assert(pid.runState == PidRunState::Failsafe);
  assert(r.action == PidAction::None); // never held PIC control yet
}

static void test_weather_curve_and_pid_heating() {
  PidConfig cfg;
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
  PidConfig cfg;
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
  PidConfig cfg;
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
  PidConfig cfg;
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
  PidConfig cfg;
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
  PidConfig cfg;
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
  PidConfig cfg;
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

int main() {
  test_disabled_by_default();
  test_failsafe_without_room_temp();
  test_weather_curve_and_pid_heating();
  test_min_on_off_and_idle_safe_cs();
  test_heartbeat_refresh_and_stale_sensor_failsafe();
  test_dhw_freezes_integral();
  test_isense_setpoint_input_and_ha_independence();
  test_disable_and_mode_off();
  test_millis_rollover();
  printf("ALL PID THERMOSTAT TESTS PASSED!\n");
  return 0;
}
