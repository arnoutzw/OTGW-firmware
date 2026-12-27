#ifndef PID_THERMOSTAT_CORE_H
#define PID_THERMOSTAT_CORE_H

/*
***************************************************************************
**  Program  : pidThermostatCore.h
**  Purpose  : Pure, zero-allocation weather-compensated PID thermostat
**             controller for ESP8266 OTGW (PIC16F1847 gateway 6.x).
**
**  Design for Remeha iSense (setpoint input + room temp sensor + failsafe)
**  and modulating boilers / heat pumps (e.g. Weheat Sparrow P60):
**
**   - Room temp input  : OpenTherm MsgID 24 (Tr) from the connected iSense.
**   - Outdoor temp     : OpenTherm MsgID 27 (Toutside) from the boiler/HP.
**   - Setpoint input   : Both Home Assistant / REST / MQTT AND physical
**                        iSense dial or schedule changes (MsgID 16 TrSet).
**                        HA changes apply immediately without waiting for
**                        the iSense's 42 s clear-before-set cycle.
**   - Actuation        : PIC commands CH=1 + CS=<flow> when heating, and
**                        CH=0 + CS=8.00 when idle/off (refreshed every 25 s).
**   - Hardware failsafe: Because idle uses CS=8.00 (>= 8 °C), PIC 6.x
**                        CommandExpiry automatically drops CS= and restores
**                        both MsgID 0 (CH) and MsgID 1 (TSet) to the iSense
**                        within 60-120 s if the ESP ever hangs or loses
**                        power. When disabled or if Tr goes stale, the core
**                        explicitly emits Release (CH=1 + CS=0) immediately.
***************************************************************************
*/

#include <cmath>
#include <math.h>
#include <stdint.h>

// Idle control setpoint >= 8.0 °C so PIC gateway.asm CommandExpiry
// (controlsetpt1 & 0xF8 != 0) always reverts control to the iSense
// within 60-120 s if the ESP8266 crashes or reboots.
static constexpr float    PID_IDLE_SAFE_CS_C           = 8.0f;
static constexpr float    PID_DEFAULT_OUTSIDE_TEMP_C   = 10.0f;
static constexpr float    PID_INTEGRAL_CLAMP_C         = 10.0f;
static constexpr float    PID_DERIV_EMA_ALPHA          = 0.2f;
static constexpr float    PID_ISENSE_CHANGE_EPS_C      = 0.05f;
static constexpr float    PID_CS_SEND_DELTA_C          = 0.2f;
static constexpr uint32_t PID_COMPUTE_INTERVAL_MS      = 10000UL;   // 10 s control step
static constexpr uint32_t PID_COMMAND_REFRESH_MS       = 25000UL;   // 25 s (< 60 s PIC expiry)
static constexpr uint32_t PID_OUTSIDE_STALE_MS         = 1800000UL; // 30 min
static constexpr uint32_t PID_ISENSE_SYNC_SUPPRESS_MS  = 95000UL;   // covers 2x 42 s iSense cycles

// A heat pump that is stopped can stay off for about an hour, so short dips
// in the demand must not reach it.
static constexpr uint32_t PID_STOP_CONFIRM_MS          = 300000UL;  // room above the band this long before CH=0
static constexpr float    PID_FLOW_SLEW_C_PER_S        = 1.0f / 60.0f; // flow setpoint moves at most 1 °C per minute

// While idle the integral drains if the room is above target, but only up to
// this far above it: a lowered target or strong sun says nothing about the
// heating curve.
static constexpr float    PID_IDLE_DRAIN_MAX_C         = 0.5f;

enum class PidAction : uint8_t {
  None = 0,     // No serial command needed on this tick
  Heat,         // Send CH=1 and CS=<flowSetpoint>
  Idle,         // Send CH=0 and CS=8.00 (keeps heat off + preserves PIC crash failsafe)
  Release       // Send CH=1 and CS=0 (hand control immediately back to Remeha iSense)
};

enum class PidRunState : uint8_t {
  Disabled = 0,
  Off,
  Idle,
  Heating,
  Failsafe
};

struct PidConfig {
  bool     bEnabled          = false;   // Opt-in; off by default after flashing
  bool     bModeHeat         = true;    // true = "heat", false = "off"
  bool     bFollowIsense     = true;    // Adopt physical iSense TrSet changes as target
  bool     bSyncToIsense     = false;   // Optional: send TT=<target> on HA target changes
  float    fTargetTemp       = 19.0f;   // Desired room temperature (°C)
  float    fKp               = 10.0f;   // Proportional gain (°C flow / °C error)
  float    fKi               = 0.002f;  // Integral gain (°C flow / (°C * s))
  float    fKd               = 0.0f;    // Derivative gain (°C flow / (°C / s))
  float    fCurveSlope       = 0.7f;    // Weather curve slope (°C flow / °C outdoor delta)
  float    fCurveOffset      = 20.0f;   // Base flow temp when Toutside == fTargetTemp (°C)
  float    fMinFlowTemp      = 22.0f;   // Minimum CH flow setpoint when heating (°C)
  float    fMaxFlowTemp      = 45.0f;   // Maximum CH flow setpoint when heating (°C)
  float    fDeadband         = 0.15f;   // Room temp hysteresis half-band (°C)
  uint16_t iMinOnSec         = 600;     // Min compressor/burner on time (s)
  uint16_t iMinOffSec        = 300;     // Min compressor/burner off time (s)
  uint16_t iSensorTimeoutSec = 300;     // Failsafe if no Tr frame for this many seconds
};

struct PidStepResult {
  PidAction action       = PidAction::None;
  float     flowSetpoint = 0.0f;   // Meaningful when action == Heat (clamped) or Idle (8.0)
  bool      chEnable     = false;  // Desired CH bit for Heat/Idle/Release
  bool      stateChanged = false;  // RunState or Heating transitioned (triggers MQTT publish)
};

struct PidController {
  PidRunState runState         = PidRunState::Disabled;
  bool        bHeating         = false;
  bool        bControllingPic  = false;  // True once we have sent CS!=0; cleared on Release
  bool        bHasRoomTemp     = false;
  bool        bHasOutsideTemp  = false;
  bool        bHasIsenseTrSet  = false;
  bool        bDhwActive       = false;
  bool        bBoilerChActive  = false;
  bool        bHasSlaveStatus  = false;
  bool        bAboveBand       = false;  // Room is above target + deadband since aboveBandSinceMs

  float       fRoomTemp        = 0.0f;
  float       fOutsideTemp     = PID_DEFAULT_OUTSIDE_TEMP_C;
  float       fLastIsenseTrSet = 0.0f;

  float       fError           = 0.0f;
  float       fBaseFlow        = 0.0f;
  float       fPTerm           = 0.0f;
  float       fITerm           = 0.0f;
  float       fDTerm           = 0.0f;
  float       fOutputFlow      = 0.0f;
  float       fSlewedFlow      = 0.0f;   // fOutputFlow before rounding

  float       fPrevRoomTemp    = 0.0f;
  float       fFilteredDeriv   = 0.0f;
  bool        bHasPrevRoom     = false;

  float       fLastSentCs      = -1.0f;
  bool        bLastSentCh      = true;

  uint32_t    lastRoomTempMs      = 0;
  uint32_t    lastOutsideTempMs   = 0;
  uint32_t    lastComputeMs       = 0;
  uint32_t    lastStateChangeMs   = 0;
  uint32_t    aboveBandSinceMs    = 0;
  uint32_t    lastCommandSendMs   = 0;
  uint32_t    ignoreIsenseUntilMs = 0;
  bool        bHasStateChange     = false;
  bool        bSuppressIsense     = false;

  static float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
  }

  static float roundTenth(float v) {
    return floorf(v * 10.0f + 0.5f) * 0.1f;
  }

  void resetIntegrator() {
    fITerm = 0.0f;
    fDTerm = 0.0f;
    fFilteredDeriv = 0.0f;
    bHasPrevRoom = false;
  }

  void onRoomTemp(float tempC, uint32_t nowMs) {
    if (!std::isfinite(tempC) || tempC < -20.0f || tempC > 60.0f) return;
    fRoomTemp = tempC;
    bHasRoomTemp = true;
    lastRoomTempMs = nowMs;
  }

  void onOutsideTemp(float tempC, uint32_t nowMs) {
    if (!std::isfinite(tempC) || tempC < -45.0f || tempC > 65.0f) return;
    fOutsideTemp = tempC;
    bHasOutsideTemp = true;
    lastOutsideTempMs = nowMs;
  }

  void onSlaveStatus(uint8_t slaveStatus) {
    bHasSlaveStatus = true;
    bBoilerChActive = (slaveStatus & 0x02) != 0;
    bDhwActive      = (slaveStatus & 0x04) != 0;
  }

  // Called when Home Assistant / REST / MQTT sets a new target temperature.
  // Arms suppression window if bSyncToIsense will send TT= so the iSense
  // clear-before-set 42 s fallback blip is not misread as a manual dial turn.
  void onExternalTargetSet(PidConfig &cfg, float targetC, uint32_t nowMs) {
    cfg.fTargetTemp = clampf(roundTenth(targetC), 12.0f, 30.0f);
    if (cfg.bSyncToIsense) {
      bSuppressIsense = true;
      ignoreIsenseUntilMs = nowMs + PID_ISENSE_SYNC_SUPPRESS_MS;
    }
    // Force immediate recompute on next step
    lastComputeMs = 0;
  }

  // Called on every genuine Thermostat Write-Data MsgID 16 (TrSet) frame.
  // Returns true iff cfg.fTargetTemp was updated from a real iSense dial or
  // schedule change.
  bool onIsenseTrSet(PidConfig &cfg, float trSetC, uint32_t nowMs) {
    if (!std::isfinite(trSetC) || trSetC < 5.0f || trSetC > 35.0f) return false;

    if (!bHasIsenseTrSet) {
      fLastIsenseTrSet = trSetC;
      bHasIsenseTrSet = true;
      return false;
    }

    if (bSuppressIsense) {
      if ((int32_t)(nowMs - ignoreIsenseUntilMs) < 0) {
        fLastIsenseTrSet = trSetC;
        return false;
      }
      bSuppressIsense = false;
    }

    if (fabsf(trSetC - fLastIsenseTrSet) < PID_ISENSE_CHANGE_EPS_C) {
      return false;
    }

    fLastIsenseTrSet = trSetC;
    if (!cfg.bFollowIsense) return false;

    const float clamped = clampf(roundTenth(trSetC), 12.0f, 30.0f);
    if (fabsf(clamped - cfg.fTargetTemp) >= PID_ISENSE_CHANGE_EPS_C) {
      cfg.fTargetTemp = clamped;
      lastComputeMs = 0;
      return true;
    }
    return false;
  }

  bool isRoomTempFresh(const PidConfig &cfg, uint32_t nowMs) const {
    if (!bHasRoomTemp) return false;
    const uint32_t timeoutMs = (uint32_t)cfg.iSensorTimeoutSec * 1000UL;
    return (uint32_t)(nowMs - lastRoomTempMs) <= timeoutMs;
  }

  bool isOutsideTempFresh(uint32_t nowMs) const {
    if (!bHasOutsideTemp) return false;
    return (uint32_t)(nowMs - lastOutsideTempMs) <= PID_OUTSIDE_STALE_MS;
  }

  // Periodic tick — safe to call every 1 s from doTaskEvery1s().
  PidStepResult step(const PidConfig &cfg, uint32_t nowMs, bool forceImmediate = false) {
    PidStepResult out;
    const PidRunState prevRunState = runState;

    // 1. Disabled: release PIC control back to Remeha iSense if we held it.
    if (!cfg.bEnabled) {
      runState = PidRunState::Disabled;
      bHeating = false;
      fOutputFlow = 0.0f;
      resetIntegrator();
      if (bControllingPic) {
        bControllingPic = false;
        fLastSentCs = 0.0f;
        bLastSentCh = true;
        out.action = PidAction::Release;
        out.flowSetpoint = 0.0f;
        out.chEnable = true;
      }
      out.stateChanged = (runState != prevRunState);
      return out;
    }

    // 2. Failsafe: room temperature missing or stale -> release immediately to iSense.
    if (!isRoomTempFresh(cfg, nowMs)) {
      runState = PidRunState::Failsafe;
      bHeating = false;
      fOutputFlow = 0.0f;
      if (bControllingPic) {
        bControllingPic = false;
        fLastSentCs = 0.0f;
        bLastSentCh = true;
        out.action = PidAction::Release;
        out.flowSetpoint = 0.0f;
        out.chEnable = true;
      }
      out.stateChanged = (runState != prevRunState);
      return out;
    }

    // 3. HVAC mode OFF: actively hold heating OFF via CH=0 + CS=8.00
    //    (CS >= 8.00 keeps PIC 60-120 s crash-expiry failsafe armed!).
    if (!cfg.bModeHeat) {
      runState = PidRunState::Off;
      if (bHeating) {
        bHeating = false;
        lastStateChangeMs = nowMs;
        bHasStateChange = true;
      }
      fOutputFlow = 0.0f;
      fError = cfg.fTargetTemp - fRoomTemp;
      fPTerm = 0.0f;
      resetIntegrator();

      const bool needRefresh = !bControllingPic
          || bLastSentCh
          || fabsf(fLastSentCs - PID_IDLE_SAFE_CS_C) >= PID_CS_SEND_DELTA_C
          || (uint32_t)(nowMs - lastCommandSendMs) >= PID_COMMAND_REFRESH_MS
          || forceImmediate;
      if (needRefresh) {
        bControllingPic = true;
        bLastSentCh = false;
        fLastSentCs = PID_IDLE_SAFE_CS_C;
        lastCommandSendMs = nowMs;
        out.action = PidAction::Idle;
        out.flowSetpoint = PID_IDLE_SAFE_CS_C;
        out.chEnable = false;
      }
      out.stateChanged = (runState != prevRunState);
      return out;
    }

    // 4. Recompute PID on 10 s cadence (or immediately when forced / first run).
    const bool firstCompute = (lastComputeMs == 0);
    const uint32_t elapsedMs = firstCompute ? PID_COMPUTE_INTERVAL_MS : (uint32_t)(nowMs - lastComputeMs);
    if (firstCompute || forceImmediate || elapsedMs >= PID_COMPUTE_INTERVAL_MS) {
      const float dtSec = firstCompute
          ? ((float)PID_COMPUTE_INTERVAL_MS / 1000.0f)
          : clampf((float)elapsedMs / 1000.0f, 1.0f, 120.0f);
      lastComputeMs = nowMs;

      const float minFlow = clampf(cfg.fMinFlowTemp, 15.0f, 70.0f);
      const float maxFlow = clampf(cfg.fMaxFlowTemp, minFlow, 80.0f);
      const float deadband = clampf(cfg.fDeadband, 0.0f, 2.0f);

      const float outsideT = isOutsideTempFresh(nowMs) ? fOutsideTemp : PID_DEFAULT_OUTSIDE_TEMP_C;
      const float deltaOut = (cfg.fTargetTemp > outsideT) ? (cfg.fTargetTemp - outsideT) : 0.0f;
      fBaseFlow = cfg.fCurveOffset + cfg.fCurveSlope * deltaOut;

      fError = cfg.fTargetTemp - fRoomTemp;
      fPTerm = cfg.fKp * fError;

      // Derivative on measurement (avoids derivative kick on setpoint steps).
      if (bHasPrevRoom && dtSec > 0.0f) {
        const float rawDeriv = -(fRoomTemp - fPrevRoomTemp) / dtSec;
        fFilteredDeriv = PID_DERIV_EMA_ALPHA * rawDeriv + (1.0f - PID_DERIV_EMA_ALPHA) * fFilteredDeriv;
      } else {
        fFilteredDeriv = 0.0f;
      }
      fPrevRoomTemp = fRoomTemp;
      bHasPrevRoom = true;
      fDTerm = cfg.fKd * fFilteredDeriv;

      // Hysteresis + heat-pump min on/off anti-short-cycling.
      const uint32_t sinceChangeMs = bHasStateChange ? (uint32_t)(nowMs - lastStateChangeMs) : 0xFFFFFFFFUL;
      const uint32_t minOnMs  = (uint32_t)cfg.iMinOnSec * 1000UL;
      const uint32_t minOffMs = (uint32_t)cfg.iMinOffSec * 1000UL;

      // Taking over (switched on, after a restart or a failsafe) while the
      // boiler already heats: keep it going instead of starting from idle.
      const bool wasHeating = bHeating;
      if (!bControllingPic && !bHeating && bBoilerChActive && fError >= -deadband) {
        bHeating = true;
        lastStateChangeMs = nowMs;
        bHasStateChange = true;
      }

      const bool above = fError < -deadband;
      if (above && !bAboveBand) aboveBandSinceMs = nowMs;
      bAboveBand = above;
      const bool stopConfirmed = above && (uint32_t)(nowMs - aboveBandSinceMs) >= PID_STOP_CONFIRM_MS;

      if (bHeating) {
        if (stopConfirmed && (!bHasStateChange || sinceChangeMs >= minOnMs)) {
          bHeating = false;
          lastStateChangeMs = nowMs;
          bHasStateChange = true;
        }
      } else {
        if (fError > deadband && (!bHasStateChange || sinceChangeMs >= minOffMs)) {
          bHeating = true;
          lastStateChangeMs = nowMs;
          bHasStateChange = true;
        }
      }

      // Tentative output before integral update (for conditional anti-windup).
      const float preIntegralFlow = fBaseFlow + fPTerm + fITerm + fDTerm;
      const bool satHigh = (preIntegralFlow >= maxFlow) && (fError > 0.0f);
      const bool satLow  = bHeating && (preIntegralFlow <= minFlow) && (fError < 0.0f);

      // Demand that the boiler does not follow must not wind up the integral.
      const bool notFollowed = bHasSlaveStatus && !bBoilerChActive && (fError > 0.0f);

      // Overshoot after a stop counts too, or the integral only ever climbs from
      // one run to the next. Idle time can undo a positive integral but never
      // push it below zero.
      const bool idleAbove = !bHeating && (fError < 0.0f);
      const bool idleHold  = idleAbove && (fITerm <= 0.0f || fError < -PID_IDLE_DRAIN_MAX_C);

      if (!bDhwActive && !satHigh && !satLow && !notFollowed && !idleHold) {
        const float low = idleAbove ? 0.0f : -PID_INTEGRAL_CLAMP_C;
        fITerm = clampf(fITerm + cfg.fKi * fError * dtSec, low, PID_INTEGRAL_CLAMP_C);
      }

      if (bHeating) {
        const float rawFlow = fBaseFlow + fPTerm + fITerm + fDTerm;
        const float wanted = clampf(rawFlow, minFlow, maxFlow);
        const float maxMove = PID_FLOW_SLEW_C_PER_S * dtSec;
        // A new run starts at the wanted temperature; within a run it moves gradually.
        fSlewedFlow = wasHeating ? clampf(wanted, fSlewedFlow - maxMove, fSlewedFlow + maxMove) : wanted;
        fSlewedFlow = clampf(fSlewedFlow, minFlow, maxFlow);
        fOutputFlow = roundTenth(fSlewedFlow);
        runState = PidRunState::Heating;
      } else {
        fOutputFlow = 0.0f;
        runState = PidRunState::Idle;
      }
    }

    // 5. Decide whether to emit PIC commands on this tick.
    const bool desiredCh = bHeating;
    const float desiredCs = bHeating ? fOutputFlow : PID_IDLE_SAFE_CS_C;
    const bool stateFlip = (!bControllingPic) || (desiredCh != bLastSentCh);
    const bool csChanged = fabsf(desiredCs - fLastSentCs) >= PID_CS_SEND_DELTA_C;
    const bool refreshDue = (uint32_t)(nowMs - lastCommandSendMs) >= PID_COMMAND_REFRESH_MS;

    if (stateFlip || csChanged || refreshDue || forceImmediate) {
      bControllingPic = true;
      bLastSentCh = desiredCh;
      fLastSentCs = desiredCs;
      lastCommandSendMs = nowMs;
      out.action = desiredCh ? PidAction::Heat : PidAction::Idle;
      out.flowSetpoint = desiredCs;
      out.chEnable = desiredCh;
    }

    out.stateChanged = (runState != prevRunState);
    return out;
  }

  static const char* runStateToStr(PidRunState st) {
    switch (st) {
      case PidRunState::Disabled: return "disabled";
      case PidRunState::Off:      return "off";
      case PidRunState::Idle:     return "idle";
      case PidRunState::Heating:  return "heating";
      case PidRunState::Failsafe: return "failsafe";
      default:                    return "disabled";
    }
  }
};

#endif // PID_THERMOSTAT_CORE_H
