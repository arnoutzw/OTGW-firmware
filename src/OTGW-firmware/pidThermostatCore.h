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
// Ephemeral supervisory inputs from Home Assistant (RLS/weather feedforward and MPC target shift).
// Both expire back to zero automatically if HA stops refreshing them.
static constexpr float    PID_FEED_CORRECTION_MAX_C    = 3.0f;
static constexpr float    PID_FEED_CORRECTION_SLEW_S   = 300.0f;    // max 1 °C per 5 min (matches adaptive-stooklijn)
static constexpr float    PID_TARGET_SHIFT_MIN_C       = -0.15f;
static constexpr float    PID_TARGET_SHIFT_MAX_C       = 0.30f;
static constexpr uint32_t PID_SUPERVISORY_TTL_MS       = 600000UL;  // 10 min
static constexpr uint32_t PID_IDENTIFICATION_MAX_TTL_MS = 600000UL; // 10 min

// A heat pump that is stopped can stay off for about an hour, so short dips
// in the demand must not reach it.
static constexpr uint32_t PID_STOP_CONFIRM_MS          = 300000UL;  // room above the band this long before CH=0
static constexpr float    PID_FLOW_SLEW_C_PER_S        = 1.0f / 60.0f; // flow setpoint moves at most 1 °C per minute

// While idle the integral drains if the room is above target, but only up to
// this far above it: a lowered target or strong sun says nothing about the
// heating curve.
static constexpr float    PID_IDLE_DRAIN_MAX_C         = 0.5f;

// Self-learning heating curve. In a settled run the integral is what the curve
// lacks, so it moves gradually into the curve. The flow setpoint does not
// change by that: what the curve gains, the integral loses.
static constexpr float    PID_LEARN_TAU_S              = 172800.0f; // 48 h of settled heating
static constexpr float    PID_LEARN_MAX_ERROR_C        = 0.3f;      // only with the room this close to target
static constexpr uint32_t PID_LEARN_SETTLE_MS          = 3600000UL; // boiler heating without a break this long
static constexpr uint32_t PID_FOLLOW_SETTLE_MS         = 1800000UL; // after this the water shows whether it follows
static constexpr uint32_t PID_BOILER_TEMP_STALE_MS     = 300000UL;
static constexpr float    PID_FOLLOW_SLACK_C           = 1.0f;      // warmer than asked by more: boiler at its minimum
static constexpr float    PID_LAG_SLACK_C              = 1.0f;      // colder than asked by more: boiler gives all it can or may
static constexpr float    PID_LEARN_IDLE_FLOOR_C       = -2.0f;     // overshoot after a run may take the integral here
static constexpr float    PID_LEARN_SLOPE_MIN          = 0.2f;      // limits of the curve that learning can reach
static constexpr float    PID_LEARN_SLOPE_MAX          = 1.5f;
static constexpr float    PID_LEARN_OFFSET_MIN         = 15.0f;
static constexpr float    PID_LEARN_OFFSET_MAX         = 35.0f;
static constexpr float    PID_LEARN_MID_C              = 12.0f;     // usual target - outside, and its spread
static constexpr float    PID_LEARN_SPREAD_C           = 8.0f;

// Climbing: an optional way to handle a higher target. Until the room is there,
// up to fClimbBoost comes on top of the curve. It goes down again over the last
// fClimbTaper degrees, and the ordinary PID takes over.
//  - Measured in December 2026: the water circuit with its radiators holds
//    0.147 kWh/K and gives off about 0.13 kW/K. Water that is 10 °C warmer than
//    needed still holds 1.5 kWh, enough for the last tenths in the room.
//  - The compressor is steered by a PI on (asked - water) that winds up when it
//    asks for more than fits. It then goes on at full power until the water has
//    been some 5 °C too warm for half an hour. So the request leads the water by
//    a part of what is still missing.
static constexpr float    PID_CLIMB_ARRIVED_C          = 0.025f;
static constexpr float    PID_CLIMB_START_C            = 0.05f;     // a target higher by more than this starts a climb
static constexpr float    PID_CLIMB_HANDOVER_S         = 14400.0f;  // integral time in the last part: takes over what cold walls ask for
static constexpr uint32_t PID_CLIMB_LEARN_REST_MS      = 43200000UL; // 12 h: what the walls asked for is not the curve
static constexpr float    PID_CLIMB_LEAD               = 0.4f;      // lead, as part of wanted - water
static constexpr float    PID_CLIMB_LEAD_MIN_C         = 1.0f;
static constexpr float    PID_CLIMB_LEAD_START_C       = 5.0f;      // a heat pump at rest needs this to start

// Values on the thermostat that the heat pump does not give, such as its power,
// hours and starts. Home Assistant supplies them and the PIC answers them to the
// thermostat (SR=). The PIC keeps an answer until it is cleared, so it is taken
// back when no new figure comes in, and once after a start, since the PIC may
// still hold one from before.
static constexpr uint32_t PID_ANSWER_EXPIRE_MS         = 600000UL;  // 10 min without a new figure
static constexpr uint32_t PID_ANSWER_REFRESH_MS        = 300000UL;  // the PIC forgets it when it resets

struct ThermostatAnswer {
  enum class Action : uint8_t { None = 0, Set, Clear };

  uint8_t  iMsgId     = 0;
  bool     bFixed     = false;  // f8.8, otherwise a counter of 16 bits
  float    fMax       = 0.0f;

  bool     bHasValue  = false;
  bool     bCleared   = false;  // False after a start: the PIC may hold an old answer
  uint16_t iRaw       = 0;
  uint16_t iSent      = 0;
  uint32_t lastValueMs = 0;
  uint32_t lastSentMs  = 0;

  ThermostatAnswer(uint8_t msgId, bool fixed, float maxValue) : iMsgId(msgId), bFixed(fixed), fMax(maxValue) {}

  bool onValue(float value, uint32_t nowMs) {
    if (!std::isfinite(value) || value < 0.0f || value > fMax) return false;
    iRaw = (uint16_t)(value * (bFixed ? 256.0f : 1.0f) + 0.5f);
    bHasValue = true;
    lastValueMs = nowMs;
    return true;
  }

  float value() const { return bHasValue ? (bFixed ? iRaw / 256.0f : (float)iRaw) : -1.0f; }

  // active: the PID is in charge. Otherwise the thermostat gets the boiler's own answer.
  Action step(bool active, uint32_t nowMs) {
    if (bHasValue && (uint32_t)(nowMs - lastValueMs) > PID_ANSWER_EXPIRE_MS) bHasValue = false;
    if (!active || !bHasValue) {
      if (bCleared) return Action::None;
      bCleared = true;
      return Action::Clear;
    }
    if (!bCleared && lastSentMs != 0 && iSent == iRaw
        && (uint32_t)(nowMs - lastSentMs) < PID_ANSWER_REFRESH_MS) return Action::None;
    bCleared = false;
    iSent = iRaw;
    lastSentMs = nowMs ? nowMs : 1;
    return Action::Set;
  }
};

struct NamedAnswer {
  const char *name;  // in MQTT and REST
  ThermostatAnswer answer;
};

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
  bool     bContinuous       = false;   // Always ask for heat; the heat pump stops and starts by itself
  bool     bLearnCurve       = false;   // Let the integral correct the curve; off = the two below are ignored
  bool     bClimb            = true;    // Climb to a higher target with extra warm water; off = the two below do nothing
  float    fClimbBoost       = 10.0f;   // Most that a climb adds to the curve (°C flow)
  float    fClimbTaper       = 0.5f;    // The extra goes down over this last part (°C room)
  float    fLearnedSlope     = 0.0f;    // Learned correction on fCurveSlope
  float    fLearnedOffset    = 0.0f;    // Learned correction on fCurveOffset (°C)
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
  bool        bHasBoilerTemp   = false;
  bool        bChRun           = false;  // Boiler heats the house, without hot water, since chRunSinceMs
  bool        bFollows         = false;  // Its water was not warmer than asked, so the setpoint counts
  bool        bLags            = false;  // Its water is colder than asked: warming up, or at its maximum
  bool        bLearning        = false;  // The integral moves into the curve at this moment
  bool        bClimbing        = false;  // On the way to a higher target
  bool        bHasGoal         = false;
  bool        bHasArrived      = false;
  bool        bAboveBand       = false;  // Room is above target + deadband since aboveBandSinceMs

  float       fRoomTemp        = 0.0f;
  float       fOutsideTemp     = PID_DEFAULT_OUTSIDE_TEMP_C;
  float       fLastIsenseTrSet = 0.0f;
  float       fBoilerTemp      = 0.0f;

  float       fError           = 0.0f;
  float       fGoal            = 0.0f;   // Target at the previous computation
  float       fBoost           = 0.0f;   // What the climb adds to the curve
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
  uint32_t    lastBoilerTempMs    = 0;
  uint32_t    chRunSinceMs        = 0;
  uint32_t    lastComputeMs       = 0;
  uint32_t    lastStateChangeMs   = 0;
  uint32_t    aboveBandSinceMs    = 0;
  uint32_t    arrivedMs           = 0;
  uint32_t    lastCommandSendMs   = 0;
  uint32_t    ignoreIsenseUntilMs = 0;
  bool        bHasStateChange     = false;
  bool        bSuppressIsense     = false;

  bool        bHasFeedCorrection     = false;
  bool        bHasTargetShift        = false;
  float       fFeedCorrection        = 0.0f;
  float       fAppliedFeedCorrection = 0.0f;
  float       fTargetShift           = 0.0f;
  uint32_t    lastFeedCorrMs         = 0;
  uint32_t    lastTargetShiftMs      = 0;

  // Identification is RAM only. A future command transport must bind grants
  // to a boot session and reject replay; this core has no external endpoint.
  bool bIdentificationActive = false;
  float identificationBase = 0.0f;
  int16_t identificationShiftCenti = 0;
  uint32_t identificationStartedMs = 0;
  uint32_t identificationDurationMs = 0;

  bool isIsenseSuppressed(uint32_t nowMs) const {
    return bSuppressIsense && (int32_t)(nowMs - ignoreIsenseUntilMs) < 0;
  }

  bool hasSupervisoryConflict(uint32_t nowMs) const {
    return activeTargetShift(nowMs) != 0.0f ||
           activeFeedCorrection(nowMs) != 0.0f ||
           fAppliedFeedCorrection != 0.0f;
  }

  bool validIdentificationTarget(const PidConfig &cfg, int16_t expectedBaseCenti,
                                 int16_t shiftCenti) const {
    if (!std::isfinite(cfg.fTargetTemp) || shiftCenti < -150 || shiftCenti > 150) return false;
    const int32_t baseCenti = lroundf(cfg.fTargetTemp * 100.0f);
    const int32_t shiftedCenti = baseCenti + shiftCenti;
    if (baseCenti != expectedBaseCenti || shiftedCenti < 1700 || shiftedCenti > 2100) return false;
    const float effective = cfg.fTargetTemp + (float)shiftCenti / 100.0f;
    return effective >= 17.0f && effective <= 21.0f;
  }

  bool canIdentify(const PidConfig &cfg, uint32_t nowMs) const {
    return cfg.bEnabled && cfg.bModeHeat && bControllingPic &&
        isRoomTempFresh(cfg, nowMs) && !bDhwActive && !bClimbing &&
        !isIsenseSuppressed(nowMs) &&
        (!cfg.bClimb || (bHasGoal && fGoal == cfg.fTargetTemp)) &&
        std::isfinite(cfg.fTargetTemp) && cfg.fTargetTemp >= 17.0f && cfg.fTargetTemp <= 21.0f;
  }

  bool startIdentification(const PidConfig &cfg, int16_t expectedBaseCenti,
                           int16_t shiftCenti, uint32_t nowMs, uint32_t durationMs) {
    guardIdentification(cfg, nowMs);
    if (bIdentificationActive || !canIdentify(cfg, nowMs) ||
        durationMs == 0 || durationMs > PID_IDENTIFICATION_MAX_TTL_MS ||
        hasSupervisoryConflict(nowMs) ||
        !validIdentificationTarget(cfg, expectedBaseCenti, shiftCenti)) return false;

    identificationBase = cfg.fTargetTemp;
    identificationShiftCenti = shiftCenti;
    identificationStartedMs = nowMs;
    identificationDurationMs = durationMs;
    bIdentificationActive = true;
    lastComputeMs = 0;
    return true;
  }

  bool renewIdentification(const PidConfig &cfg, int16_t expectedBaseCenti,
                           int16_t shiftCenti, uint32_t nowMs, uint32_t durationMs) {
    guardIdentification(cfg, nowMs);
    if (!bIdentificationActive ||
        durationMs == 0 || durationMs > PID_IDENTIFICATION_MAX_TTL_MS ||
        shiftCenti != identificationShiftCenti ||
        !validIdentificationTarget(cfg, expectedBaseCenti, shiftCenti)) return false;

    identificationStartedMs = nowMs;
    identificationDurationMs = durationMs;
    return true;
  }

  void stopIdentification() {
    if (!bIdentificationActive) return;
    bIdentificationActive = false;
    identificationShiftCenti = 0;
    lastComputeMs = 0;
  }

  void guardIdentification(const PidConfig &cfg, uint32_t nowMs) {
    if (bSuppressIsense && (int32_t)(nowMs - ignoreIsenseUntilMs) >= 0) {
      bSuppressIsense = false;
    }
    if (!bIdentificationActive) return;
    if (!canIdentify(cfg, nowMs) || cfg.fTargetTemp != identificationBase ||
        hasSupervisoryConflict(nowMs) ||
        (uint32_t)(nowMs - identificationStartedMs) >= identificationDurationMs) {
      stopIdentification();
    }
  }

  void clearSupervisory() {
    stopIdentification();
    bHasFeedCorrection = false;
    bHasTargetShift = false;
    fFeedCorrection = 0.0f;
    fAppliedFeedCorrection = 0.0f;
    fTargetShift = 0.0f;
  }

  void expireSupervisory(uint32_t nowMs) {
    if (bHasFeedCorrection && (uint32_t)(nowMs - lastFeedCorrMs) > PID_SUPERVISORY_TTL_MS) {
      bHasFeedCorrection = false;
      fFeedCorrection = 0.0f;
    }
    if (bHasTargetShift && (uint32_t)(nowMs - lastTargetShiftMs) > PID_SUPERVISORY_TTL_MS) {
      bHasTargetShift = false;
      fTargetShift = 0.0f;
    }
  }

  // Returns true only when the clamped value actually changed (not on a same-value TTL keepalive).
  bool setFeedCorrection(float corrC, uint32_t nowMs) {
    if (!std::isfinite(corrC) || bIdentificationActive) return false;
    const float prev = activeFeedCorrection(nowMs);
    fFeedCorrection = clampf(corrC, -PID_FEED_CORRECTION_MAX_C, PID_FEED_CORRECTION_MAX_C);
    bHasFeedCorrection = (fFeedCorrection != 0.0f);
    lastFeedCorrMs = nowMs;
    return fabsf(fFeedCorrection - prev) > 1e-4f;
  }

  float activeFeedCorrection(uint32_t nowMs) const {
    if (!bHasFeedCorrection) return 0.0f;
    if ((uint32_t)(nowMs - lastFeedCorrMs) > PID_SUPERVISORY_TTL_MS) return 0.0f;
    return fFeedCorrection;
  }

  bool setTargetShift(float shiftC, uint32_t nowMs) {
    if (!std::isfinite(shiftC) || bIdentificationActive) return false;
    const float prev = activeTargetShift(nowMs);
    fTargetShift = clampf(shiftC, PID_TARGET_SHIFT_MIN_C, PID_TARGET_SHIFT_MAX_C);
    bHasTargetShift = (fTargetShift != 0.0f);
    lastTargetShiftMs = nowMs;
    return fabsf(fTargetShift - prev) > 1e-4f;
  }

  float activeTargetShift(uint32_t nowMs) const {
    if (!bHasTargetShift) return 0.0f;
    if ((uint32_t)(nowMs - lastTargetShiftMs) > PID_SUPERVISORY_TTL_MS) return 0.0f;
    return fTargetShift;
  }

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
    endClimb();
  }

  void endClimb() {
    bClimbing = false;
    bHasGoal = false;
    fBoost = 0.0f;
  }

  bool isBoilerTempFresh(uint32_t nowMs) const {
    return bHasBoilerTemp && (uint32_t)(nowMs - lastBoilerTempMs) <= PID_BOILER_TEMP_STALE_MS;
  }

  // A higher target starts a climb, or a cold room when the PID takes over. A
  // room that gets colder later on is for the PID. Always uses the unshifted
  // schedule error so a supervisory target_shift never triggers or prolongs boost.
  void updateClimb(const PidConfig &cfg, float scheduleError, uint32_t nowMs) {
    if (!cfg.bClimb) {
      endClimb();
      return;
    }
    const float taper = climbTaper(cfg);
    if (bHasGoal ? (cfg.fTargetTemp > fGoal + PID_CLIMB_START_C && scheduleError > PID_CLIMB_START_C)
                 : (scheduleError > taper)) {
      bClimbing = true;
    }
    if (bClimbing && scheduleError <= PID_CLIMB_ARRIVED_C) {
      bClimbing = false;
      bHasArrived = true;
      arrivedMs = nowMs;
    }
    if (bHasArrived && (uint32_t)(nowMs - arrivedMs) >= PID_CLIMB_LEARN_REST_MS) bHasArrived = false;
    fGoal = cfg.fTargetTemp;
    bHasGoal = true;
    const float most = climbBoost(cfg);
    fBoost = bClimbing ? clampf(most * scheduleError / taper, 0.0f, most) : 0.0f;
  }

  static float climbBoost(const PidConfig &cfg) { return clampf(cfg.fClimbBoost, 0.0f, 30.0f); }
  static float climbTaper(const PidConfig &cfg) { return clampf(cfg.fClimbTaper, 0.1f, 3.0f); }

  // The request with climbing on: at once, but not further ahead of the
  // water than the compressor's own regulator can use.
  float leadWater(float wanted, uint32_t nowMs) const {
    if (bDhwActive || !isBoilerTempFresh(nowMs) || wanted <= fBoilerTemp) return wanted;
    const float least = bBoilerChActive ? PID_CLIMB_LEAD_MIN_C : PID_CLIMB_LEAD_START_C;
    return fminf(wanted, fBoilerTemp + fmaxf(least, PID_CLIMB_LEAD * (wanted - fBoilerTemp)));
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

  void onBoilerTemp(float tempC, uint32_t nowMs) {
    if (!std::isfinite(tempC) || tempC < 0.0f || tempC > 100.0f) return;
    fBoilerTemp = tempC;
    bHasBoilerTemp = true;
    lastBoilerTempMs = nowMs;
  }

  // The curve in use: the settings, with what was learned when that is on.
  static float curveSlope(const PidConfig &cfg) {
    return cfg.bLearnCurve ? cfg.fCurveSlope + cfg.fLearnedSlope : cfg.fCurveSlope;
  }
  static float curveOffset(const PidConfig &cfg) {
    return cfg.bLearnCurve ? cfg.fCurveOffset + cfg.fLearnedOffset : cfg.fCurveOffset;
  }

  // Whether the water follows the setpoint. A heat pump at its minimum makes
  // it warmer than asked; then a lower setpoint changes nothing and the
  // integral says nothing about the curve. A heat pump at its maximum leaves
  // it colder than asked. That maximum is not fixed: quiet hours lower it (the
  // Weheat then stops at 38 or 46 % of its compressor) and OpenTherm does not
  // tell, so the water is what shows it.
  void watchBoiler(uint32_t nowMs) {
    const bool run = bHeating && bBoilerChActive && !bDhwActive;
    if (run && !bChRun) chRunSinceMs = nowMs;
    bChRun = run;
    if (!bHasBoilerTemp || (uint32_t)(nowMs - lastBoilerTempMs) > PID_BOILER_TEMP_STALE_MS) {
      bFollows = false;
      bLags = false;
      return;
    }
    bLags = run && fBoilerTemp < fSlewedFlow - PID_LAG_SLACK_C;
    if (run && (uint32_t)(nowMs - chRunSinceMs) >= PID_FOLLOW_SETTLE_MS) {
      bFollows = fBoilerTemp <= fSlewedFlow + PID_FOLLOW_SLACK_C;
    }
  }

  // Moves a bit of the integral into the curve, divided over slope and offset
  // by how far the weather is from usual. Together they give exactly what the
  // integral loses, also at a limit of the curve.
  void learnCurve(PidConfig &cfg, float deltaOut, float dtSec) {
    const float move = fITerm * dtSec / PID_LEARN_TAU_S;
    const float x = (deltaOut - PID_LEARN_MID_C) / PID_LEARN_SPREAD_C;
    const float slope = clampf(cfg.fLearnedSlope + move * x / (1.0f + x * x) / PID_LEARN_SPREAD_C,
                               PID_LEARN_SLOPE_MIN - cfg.fCurveSlope, PID_LEARN_SLOPE_MAX - cfg.fCurveSlope);
    const float bySlope = (slope - cfg.fLearnedSlope) * deltaOut;
    const float offset = clampf(cfg.fLearnedOffset + move - bySlope,
                                PID_LEARN_OFFSET_MIN - cfg.fCurveOffset, PID_LEARN_OFFSET_MAX - cfg.fCurveOffset);
    const float moved = bySlope + (offset - cfg.fLearnedOffset);
    cfg.fLearnedSlope = slope;
    cfg.fLearnedOffset = offset;
    fBaseFlow += moved;
    fITerm -= moved;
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
    stopIdentification();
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
    stopIdentification();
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
  // Changes only the learned correction in cfg.
  PidStepResult step(PidConfig &cfg, uint32_t nowMs, bool forceImmediate = false) {
    PidStepResult out;
    guardIdentification(cfg, nowMs);
    bLearning = bLearning && cfg.bEnabled && cfg.bModeHeat && cfg.bLearnCurve && bHeating;
    const PidRunState prevRunState = runState;

    // 1. Disabled: release PIC control back to Remeha iSense if we held it.
    if (!cfg.bEnabled) {
      runState = PidRunState::Disabled;
      bHeating = false;
      fOutputFlow = 0.0f;
      resetIntegrator();
      clearSupervisory();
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
      endClimb();
      clearSupervisory();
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

      expireSupervisory(nowMs);
      const float targetFeedCorr = activeFeedCorrection(nowMs);
      const float maxFeedMove = dtSec / PID_FEED_CORRECTION_SLEW_S;
      fAppliedFeedCorrection += clampf(targetFeedCorr - fAppliedFeedCorrection, -maxFeedMove, maxFeedMove);
      const float targetShift = bIdentificationActive ?
          (float)identificationShiftCenti / 100.0f : activeTargetShift(nowMs);
      const float activeTarget = cfg.fTargetTemp + targetShift;
      const float outsideT = isOutsideTempFresh(nowMs) ? fOutsideTemp : PID_DEFAULT_OUTSIDE_TEMP_C;
      const float deltaOut = (activeTarget > outsideT) ? (activeTarget - outsideT) : 0.0f;
      fBaseFlow = curveOffset(cfg) + curveSlope(cfg) * deltaOut + fAppliedFeedCorrection;

      const float scheduleError = cfg.fTargetTemp - fRoomTemp;
      fError = activeTarget - fRoomTemp;
      updateClimb(cfg, scheduleError, nowMs);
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

      if (cfg.bContinuous) {
        // No room hysteresis: the request stays on and only its temperature
        // moves. The heat pump guards its own stops and starts.
        if (!bHeating) {
          bHeating = true;
          lastStateChangeMs = nowMs;
          bHasStateChange = true;
        }
      } else if (bHeating) {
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

      watchBoiler(nowMs);

      // Tentative output before integral update (for conditional anti-windup).
      const float preIntegralFlow = fBaseFlow + fBoost + fPTerm + fITerm + fDTerm;
      const bool satHigh = (preIntegralFlow >= maxFlow) && (fError > 0.0f);
      const bool satLow  = bHeating && (preIntegralFlow <= minFlow) && (fError < 0.0f);

      // Demand that the boiler does not follow must not wind up the integral.
      const bool notFollowed = bHasSlaveStatus && !bBoilerChActive && (fError > 0.0f);

      // Nor must demand that it cannot meet: more would not make it warmer.
      const bool atMaximum = bLags && (fError > 0.0f);

      // Overshoot after a stop counts too, or the integral only ever climbs from
      // one run to the next. Idle time can undo a positive integral but does not
      // push it below zero. Only while learning, and if the water followed the
      // setpoint, it goes a little further: that is how a curve that is too
      // high shows itself, because its runs are short.
      const bool learn = cfg.bLearnCurve;
      const float idleFloor = (learn && bFollows) ? PID_LEARN_IDLE_FLOOR_C : 0.0f;
      // With a continuous request the boiler rests while the request stays on.
      const bool resting = !bHeating || (cfg.bContinuous && bHasSlaveStatus && !bBoilerChActive);
      const bool idleAbove = resting && (fError < 0.0f);
      const bool idleHold  = idleAbove && (fITerm <= idleFloor || fError < -PID_IDLE_DRAIN_MAX_C);
      const bool atMinimum = learn && bHeating && !bFollows && (fError < 0.0f);

      if (!bDhwActive && !satHigh && !satLow && !notFollowed && !idleHold && !atMinimum && !atMaximum) {
        const float low = idleAbove ? idleFloor : -PID_INTEGRAL_CLAMP_C;
        const bool lastPart = bClimbing && fError < climbTaper(cfg);
        const float ki = lastPart ? fmaxf(cfg.fKi, climbBoost(cfg) / climbTaper(cfg) / PID_CLIMB_HANDOVER_S) : cfg.fKi;
        fITerm = clampf(fITerm + ki * fError * dtSec, low, PID_INTEGRAL_CLAMP_C);
      }

      bLearning = learn && !bIdentificationActive && bChRun && !bLags && !bClimbing && !bHasArrived
          && fabsf(fAppliedFeedCorrection) < 1e-4f && targetFeedCorr == 0.0f && targetShift == 0.0f
          && (uint32_t)(nowMs - chRunSinceMs) >= PID_LEARN_SETTLE_MS
          && isOutsideTempFresh(nowMs) && fabsf(fError) <= PID_LEARN_MAX_ERROR_C
          && preIntegralFlow > minFlow && preIntegralFlow < maxFlow
          && bHasBoilerTemp && (uint32_t)(nowMs - lastBoilerTempMs) <= PID_BOILER_TEMP_STALE_MS
          && (bFollows || fITerm > 0.0f);
      if (bLearning) learnCurve(cfg, deltaOut, dtSec);

      if (bHeating) {
        const float rawFlow = fBaseFlow + fBoost + fPTerm + fITerm + fDTerm;
        const float wanted = clampf(rawFlow, minFlow, maxFlow);
        const float maxMove = PID_FLOW_SLEW_C_PER_S * dtSec;
        // A new run starts at the wanted temperature; within a run it moves gradually.
        if (cfg.bClimb) {
          const float ahead = leadWater(wanted, nowMs);
          fSlewedFlow = wasHeating ? fmaxf(ahead, fSlewedFlow - maxMove) : ahead;
        } else {
          fSlewedFlow = wasHeating ? clampf(wanted, fSlewedFlow - maxMove, fSlewedFlow + maxMove) : wanted;
        }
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
