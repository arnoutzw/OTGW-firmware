/*
***************************************************************************
**  Program  : pidThermostat.ino
**  Version  : v1.7.11
**
**  Weather-compensated PID thermostat running on the ESP8266 OTGW.
**  Uses the connected Remeha iSense as room temperature sensor (Tr),
**  manual/schedule setpoint input (TrSet), and hardware failsafe
**  (via PIC 6.x CS>=8.0 expiry + explicit Release on stale/disabled).
**
**  TERMS OF USE: MIT License.
***************************************************************************
*/

#include "pidThermostatCore.h"

static PidController g_pid;
static bool          g_pidForceStep   = false;
static uint32_t      g_pidLastMqttMs  = 0;

static constexpr uint32_t PID_MQTT_HEARTBEAT_MS = 60000UL;

// What was learned goes to flash at most this often, and only if it changed.
static constexpr uint32_t PID_LEARN_SAVE_MS     = 21600000UL; // 6 h
static uint32_t      g_pidLearnSavedMs     = 0;
static float         g_pidSavedSlope       = 0.0f;
static float         g_pidSavedOffset      = 0.0f;

static void pidFormatFloat(float val, uint8_t decimals, char *buf, size_t bufSize)
{
  if (!std::isfinite(val)) val = 0.0f;
  char tmp[16];
  dtostrf(val, 1, decimals, tmp);
  const char *p = tmp;
  while (*p == ' ') p++;
  strlcpy(buf, p, bufSize);
}

static void pidSendPicCmd(const char *cmd)
{
  if (!isPICEnabled() || !isGatewayFirmware()) return;
  addOTWGcmdtoqueue(cmd, static_cast<int>(strlen(cmd)), false, 0);
}

static void pidApplyAction(const PidStepResult &res)
{
  char cmd[16];
  char num[10];
  switch (res.action) {
    case PidAction::Heat:
      pidSendPicCmd("CH=1");
      pidFormatFloat(res.flowSetpoint, 2, num, sizeof(num));
      snprintf_P(cmd, sizeof(cmd), PSTR("CS=%s"), num);
      pidSendPicCmd(cmd);
      break;
    case PidAction::Idle:
      pidSendPicCmd("CH=0");
      pidFormatFloat(res.flowSetpoint, 2, num, sizeof(num));
      snprintf_P(cmd, sizeof(cmd), PSTR("CS=%s"), num);
      pidSendPicCmd(cmd);
      break;
    case PidAction::Release:
      pidSendPicCmd("CH=1");
      pidSendPicCmd("CS=0");
      break;
    case PidAction::None:
    default:
      break;
  }
}

void publishPidState(bool forceAll)
{
  if (!settings.mqtt.bEnable || !state.mqtt.bConnected) return;

  const uint32_t now = millis();
  if (!forceAll && g_pidLastMqttMs != 0 && (uint32_t)(now - g_pidLastMqttMs) < PID_MQTT_HEARTBEAT_MS) {
    return;
  }
  g_pidLastMqttMs = now;

  char num[16];
  sendMQTTData(F("pid/enable"), settings.pid.bEnabled ? "ON" : "OFF", true);
  sendMQTTData(F("pid/mode"),   settings.pid.bModeHeat ? "heat" : "off", true);

  pidFormatFloat(settings.pid.fTargetTemp, 1, num, sizeof(num));
  sendMQTTData(F("pid/target"), num, true);

  const char *actionStr = "off";
  if (!settings.pid.bEnabled) {
    actionStr = g_pid.bBoilerChActive ? "heating" : "idle";
  } else if (!settings.pid.bModeHeat) {
    actionStr = "off";
  } else if (g_pid.runState == PidRunState::Heating || g_pid.bBoilerChActive) {
    actionStr = "heating";
  } else {
    actionStr = "idle";
  }
  sendMQTTData(F("pid/action"), actionStr, false);
  sendMQTTData(F("pid/state"),  PidController::runStateToStr(g_pid.runState), false);

  pidFormatFloat(g_pid.fOutputFlow, 1, num, sizeof(num));
  sendMQTTData(F("pid/flow_setpoint"), num, false);

  pidFormatFloat(g_pid.fBaseFlow, 1, num, sizeof(num));
  sendMQTTData(F("pid/base_flow"), num, false);

  pidFormatFloat(g_pid.fPTerm, 2, num, sizeof(num));
  sendMQTTData(F("pid/p_term"), num, false);

  pidFormatFloat(g_pid.fITerm, 2, num, sizeof(num));
  sendMQTTData(F("pid/i_term"), num, false);
}

static NamedAnswer g_answers[] = {
  {"power",      ThermostatAnswer(17,  true,  100.0f)},    // compressor, %
  {"tank_temp",  ThermostatAnswer(29,  true,  100.0f)},    // hot water tank, as solar storage
  {"ch_starts",  ThermostatAnswer(116, false, 65535.0f)},
  {"dhw_starts", ThermostatAnswer(119, false, 65535.0f)},
  {"ch_hours",   ThermostatAnswer(120, false, 65535.0f)},
  {"dhw_hours",  ThermostatAnswer(123, false, 65535.0f)},
};
static bool g_pidTargetMirrored = false;  // The iSense got the target since the start

// Shows the target of the PID on the iSense, as a temporary override.
static void pidMirrorTarget()
{
  char num[10], cmd[16];
  pidFormatFloat(settings.pid.fTargetTemp, 1, num, sizeof(num));
  snprintf_P(cmd, sizeof(cmd), PSTR("TT=%s"), num);
  addOTWGcmdtoqueue(cmd, static_cast<int>(strlen(cmd)), false, 0);
}

// What the iSense shows while the PID is in charge.
static void pidUpdateThermostat()
{
  if (!isPICEnabled() || !isGatewayFirmware()) return;
  const uint32_t now = millis();

  // The PIC may have lost the override in a restart. The iSense would fall back
  // to its own setting and the PID would take that for a turn of the dial.
  if (!g_pidTargetMirrored && g_pid.bHasIsenseTrSet) {
    g_pidTargetMirrored = true;
    if (settings.pid.bEnabled && settings.pid.bSyncToIsense) {
      g_pid.onExternalTargetSet(settings.pid, settings.pid.fTargetTemp, now);
      pidMirrorTarget();
    }
  }

  // At most one command per second. Forced into the queue: a waiting SR= for
  // the date or another value must not be replaced.
  char cmd[16];
  for (NamedAnswer &a : g_answers) {
    const ThermostatAnswer::Action action = a.answer.step(settings.pid.bEnabled, now);
    if (action == ThermostatAnswer::Action::None) continue;
    if (action == ThermostatAnswer::Action::Set) {
      snprintf_P(cmd, sizeof(cmd), PSTR("SR=%u:%u,%u"), (unsigned)a.answer.iMsgId,
                 (unsigned)(a.answer.iSent >> 8), (unsigned)(a.answer.iSent & 0xFF));
    } else {
      snprintf_P(cmd, sizeof(cmd), PSTR("CR=%u"), (unsigned)a.answer.iMsgId);
    }
    addOTWGcmdtoqueue(cmd, static_cast<int>(strlen(cmd)), true, 0);
    break;
  }
}

// A value for the thermostat by its name, from MQTT or REST.
static bool pidAnswerValue(NamedAnswer &a, const char *text)
{
  char *endp = nullptr;
  const float v = strtof(text, &endp);
  return endp != text && a.answer.onValue(v, millis());
}

static void pidStoreLearned()
{
  char num[12];
  g_pidLearnSavedMs = millis();
  g_pidSavedSlope  = settings.pid.fLearnedSlope;
  g_pidSavedOffset = settings.pid.fLearnedOffset;
  pidFormatFloat(g_pidSavedSlope, 4, num, sizeof(num));
  updateSetting("PIDlearnedslope", num);
  pidFormatFloat(g_pidSavedOffset, 3, num, sizeof(num));
  updateSetting("PIDlearnedoffset", num);
}

static void pidSaveLearned()
{
  if ((uint32_t)(millis() - g_pidLearnSavedMs) < PID_LEARN_SAVE_MS) return;
  if (fabsf(settings.pid.fLearnedSlope - g_pidSavedSlope) < 0.005f
      && fabsf(settings.pid.fLearnedOffset - g_pidSavedOffset) < 0.05f) return;
  pidStoreLearned();
}

static void pidForgetLearned()
{
  settings.pid.fLearnedSlope = 0.0f;
  settings.pid.fLearnedOffset = 0.0f;
  pidStoreLearned();
}

void initPidThermostat()
{
  g_pidLearnSavedMs = millis();
  g_pidSavedSlope  = settings.pid.fLearnedSlope;
  g_pidSavedOffset = settings.pid.fLearnedOffset;
  g_pid = PidController();
  g_pidForceStep = false;
  g_pidLastMqttMs = 0;
  g_pidTargetMirrored = false;
  DebugTf(PSTR("[PID] Initialized (enabled=%s, mode=%s, target=%.1f, slope=%.2f, offset=%.1f, Kp=%.2f, Ki=%.4f)\r\n"),
          CBOOLEAN(settings.pid.bEnabled),
          settings.pid.bModeHeat ? "heat" : "off",
          settings.pid.fTargetTemp,
          settings.pid.fCurveSlope,
          settings.pid.fCurveOffset,
          settings.pid.fKp,
          settings.pid.fKi);
}

void pidOnRoomTemp(float tempC, uint32_t nowMs)
{
  g_pid.onRoomTemp(tempC, nowMs);
}

void pidOnOutsideTemp(float tempC, uint32_t nowMs)
{
  g_pid.onOutsideTemp(tempC, nowMs);
}

void pidOnBoilerTemp(float tempC, uint32_t nowMs)
{
  g_pid.onBoilerTemp(tempC, nowMs);
}

void pidOnSlaveStatus(uint8_t slaveStatus)
{
  const bool prevCh = g_pid.bBoilerChActive;
  g_pid.onSlaveStatus(slaveStatus);
  if (prevCh != g_pid.bBoilerChActive) {
    publishPidState(true);
  }
}

void pidOnIsenseTrSet(float trSetC, uint32_t nowMs)
{
  if (g_pid.onIsenseTrSet(settings.pid, trSetC, nowMs)) {
    DebugTf(PSTR("[PID] Adopted iSense setpoint change -> %.1f C\r\n"), settings.pid.fTargetTemp);
    char num[10];
    pidFormatFloat(settings.pid.fTargetTemp, 1, num, sizeof(num));
    updateSetting("PIDtarget", num);
    g_pidForceStep = true;
    publishPidState(true);
  }
}

void pidSetExternalTarget(float targetC)
{
  g_pid.onExternalTargetSet(settings.pid, targetC, millis());
  char num[10];
  pidFormatFloat(settings.pid.fTargetTemp, 1, num, sizeof(num));
  updateSetting("PIDtarget", num);

  // Optional LCD mirror to Remeha iSense (off by default to avoid 42 s PIC clear blip).
  if (settings.pid.bSyncToIsense && isPICEnabled() && isGatewayFirmware()) {
    pidMirrorTarget();
    g_pidTargetMirrored = true;
  }

  g_pidForceStep = true;
  publishPidState(true);
}

void handlePidThermostat()
{
  const bool forced = g_pidForceStep;
  g_pidForceStep = false;

  const PidStepResult res = g_pid.step(settings.pid, millis(), forced);
  if (res.action != PidAction::None) {
    pidApplyAction(res);
  }
  pidSaveLearned();
  pidUpdateThermostat();
  if (res.stateChanged || forced || res.action != PidAction::None) {
    publishPidState(true);
  } else {
    publishPidState(false);
  }
}

// Handle MQTT commands on <topTopic>/set/<nodeId>/pid/<subcmd>
bool handlePidMQTTCommand(const char *subcmd, const char *payload)
{
  if (!subcmd || !payload || subcmd[0] == '\0') return false;

  if (strcasecmp_P(subcmd, PSTR("enable")) == 0) {
    const bool en = (strcasecmp_P(payload, PSTR("ON")) == 0)
                 || (strcasecmp_P(payload, PSTR("true")) == 0)
                 || (strcmp_P(payload, PSTR("1")) == 0);
    updateSetting("PIDenabled", en ? "true" : "false");
    g_pidForceStep = true;
    handlePidThermostat();
    return true;
  }
  if (strcasecmp_P(subcmd, PSTR("mode")) == 0) {
    const bool heat = (strcasecmp_P(payload, PSTR("heat")) == 0)
                   || (strcasecmp_P(payload, PSTR("auto")) == 0)
                   || (strcasecmp_P(payload, PSTR("1")) == 0);
    updateSetting("PIDmode", heat ? "heat" : "off");
    g_pidForceStep = true;
    handlePidThermostat();
    return true;
  }
  if (strcasecmp_P(subcmd, PSTR("target")) == 0) {
    char *endp = nullptr;
    float t = strtof(payload, &endp);
    if (endp != payload && std::isfinite(t)) {
      pidSetExternalTarget(t);
      handlePidThermostat();
      return true;
    }
    return false;
  }
  for (NamedAnswer &a : g_answers) {
    if (strcasecmp(subcmd, a.name) == 0) return pidAnswerValue(a, payload);
  }
  if (strcasecmp_P(subcmd, PSTR("kp")) == 0)            { updateSetting("PIDkp", payload); g_pidForceStep = true; return true; }
  if (strcasecmp_P(subcmd, PSTR("ki")) == 0)            { updateSetting("PIDki", payload); g_pidForceStep = true; return true; }
  if (strcasecmp_P(subcmd, PSTR("kd")) == 0)            { updateSetting("PIDkd", payload); g_pidForceStep = true; return true; }
  if (strcasecmp_P(subcmd, PSTR("curve_slope")) == 0)   { updateSetting("PIDcurveslope", payload); pidForgetLearned(); g_pidForceStep = true; return true; }
  if (strcasecmp_P(subcmd, PSTR("curve_offset")) == 0)  { updateSetting("PIDcurveoffset", payload); pidForgetLearned(); g_pidForceStep = true; return true; }
  if (strcasecmp_P(subcmd, PSTR("continuous")) == 0)    { updateSetting("PIDcontinuous", payload); g_pidForceStep = true; return true; }
  if (strcasecmp_P(subcmd, PSTR("climb")) == 0)         { updateSetting("PIDclimb", payload); g_pidForceStep = true; return true; }
  if (strcasecmp_P(subcmd, PSTR("climb_boost")) == 0)   { updateSetting("PIDclimbboost", payload); g_pidForceStep = true; return true; }
  if (strcasecmp_P(subcmd, PSTR("climb_taper")) == 0)   { updateSetting("PIDclimbtaper", payload); g_pidForceStep = true; return true; }
  if (strcasecmp_P(subcmd, PSTR("learn")) == 0)         { updateSetting("PIDlearn", payload); g_pidForceStep = true; return true; }
  if (strcasecmp_P(subcmd, PSTR("min_flow")) == 0)      { updateSetting("PIDminflow", payload); g_pidForceStep = true; return true; }
  if (strcasecmp_P(subcmd, PSTR("max_flow")) == 0)      { updateSetting("PIDmaxflow", payload); g_pidForceStep = true; return true; }
  if (strcasecmp_P(subcmd, PSTR("deadband")) == 0)      { updateSetting("PIDdeadband", payload); g_pidForceStep = true; return true; }
  if (strcasecmp_P(subcmd, PSTR("follow_isense")) == 0) { updateSetting("PIDfollowisense", payload); return true; }
  if (strcasecmp_P(subcmd, PSTR("sync_to_isense")) == 0){ updateSetting("PIDsynctoisense", payload); return true; }

  return false;
}

// The state and settings as JSON. Apart from the handler below, so that its
// large buffers are on the 4 KB stack only once, also after a POST.
static void __attribute__((noinline)) pidSendStatus()
{
  const uint32_t now = millis();
  char buf[1280];
  char answers[128] = "";
  for (const NamedAnswer &a : g_answers) {
    char num[12];
    pidFormatFloat(a.answer.value(), a.answer.bFixed ? 1 : 0, num, sizeof(num));
    const size_t used = strlen(answers);
    snprintf_P(answers + used, sizeof(answers) - used, PSTR("\"%s\":%s,"), a.name, num);
  }
  char fTarget[10], fRoom[10], fOut[10], fBase[10], fP[10], fI[10], fD[10], fFlow[10];
  char fKp[10], fKi[10], fKd[10], fSlope[10], fOffset[10], fMin[10], fMax[10], fDb[10], fLSlope[12], fLOffset[12], fBoost[10], fClimbBoost[10], fClimbTaper[10], fFeedCorr[10], fShift[10];

  pidFormatFloat(settings.pid.fTargetTemp,  1, fTarget, sizeof(fTarget));
  pidFormatFloat(g_pid.fRoomTemp,           2, fRoom,   sizeof(fRoom));
  pidFormatFloat(g_pid.fOutsideTemp,        2, fOut,    sizeof(fOut));
  pidFormatFloat(g_pid.fBaseFlow,           2, fBase,   sizeof(fBase));
  pidFormatFloat(g_pid.fPTerm,              2, fP,      sizeof(fP));
  pidFormatFloat(g_pid.fITerm,              2, fI,      sizeof(fI));
  pidFormatFloat(g_pid.fDTerm,              2, fD,      sizeof(fD));
  pidFormatFloat(g_pid.fOutputFlow,         1, fFlow,   sizeof(fFlow));
  pidFormatFloat(settings.pid.fKp,          2, fKp,     sizeof(fKp));
  pidFormatFloat(settings.pid.fKi,          4, fKi,     sizeof(fKi));
  pidFormatFloat(settings.pid.fKd,          2, fKd,     sizeof(fKd));
  pidFormatFloat(settings.pid.fCurveSlope,  2, fSlope,  sizeof(fSlope));
  pidFormatFloat(settings.pid.fCurveOffset, 1, fOffset, sizeof(fOffset));
  pidFormatFloat(settings.pid.fLearnedSlope,  3, fLSlope,  sizeof(fLSlope));
  pidFormatFloat(settings.pid.fLearnedOffset, 2, fLOffset, sizeof(fLOffset));
  pidFormatFloat(g_pid.fBoost,              2, fBoost,  sizeof(fBoost));
  pidFormatFloat(settings.pid.fClimbBoost,  1, fClimbBoost, sizeof(fClimbBoost));
  pidFormatFloat(settings.pid.fClimbTaper,  2, fClimbTaper, sizeof(fClimbTaper));
  pidFormatFloat(settings.pid.fMinFlowTemp, 1, fMin,    sizeof(fMin));
  pidFormatFloat(settings.pid.fMaxFlowTemp, 1, fMax,    sizeof(fMax));
  pidFormatFloat(settings.pid.fDeadband,    2, fDb,     sizeof(fDb));
  pidFormatFloat(g_pid.fAppliedFeedCorrection,    2, fFeedCorr, sizeof(fFeedCorr));
  pidFormatFloat(g_pid.activeTargetShift(now),    2, fShift,    sizeof(fShift));

  const uint32_t roomAgeSec = g_pid.bHasRoomTemp ? ((uint32_t)(now - g_pid.lastRoomTempMs) / 1000UL) : 0;

  snprintf_P(buf, sizeof(buf),
    PSTR("{\"pid\":{"
         "\"enabled\":%s,\"mode\":\"%s\",\"state\":\"%s\","
         "\"target\":%s,\"room_temp\":%s,\"room_temp_fresh\":%s,\"room_temp_age_s\":%lu,"
         "\"outside_temp\":%s,\"outside_temp_fresh\":%s,"
         "\"base_flow\":%s,\"p_term\":%s,\"i_term\":%s,\"d_term\":%s,\"flow_setpoint\":%s,"
         "\"heating\":%s,\"lagging\":%s,\"dhw_active\":%s,\"controlling_pic\":%s,"
         "\"follow_isense\":%s,\"sync_to_isense\":%s,%s"
         "\"kp\":%s,\"ki\":%s,\"kd\":%s,"
         "\"curve_slope\":%s,\"curve_offset\":%s,"
         "\"continuous\":%s,\"learn\":%s,\"learning\":%s,\"learned_slope\":%s,\"learned_offset\":%s,"
         "\"climb\":%s,\"climb_boost\":%s,\"climb_taper\":%s,\"climbing\":%s,\"boost\":%s,"
         "\"feed_correction\":%s,\"target_shift\":%s,"
         "\"min_flow\":%s,\"max_flow\":%s,\"deadband\":%s,"
         "\"min_on_s\":%u,\"min_off_s\":%u,\"sensor_timeout_s\":%u}}"),
    settings.pid.bEnabled ? "true" : "false",
    settings.pid.bModeHeat ? "heat" : "off",
    PidController::runStateToStr(g_pid.runState),
    fTarget, fRoom, g_pid.isRoomTempFresh(settings.pid, now) ? "true" : "false", (unsigned long)roomAgeSec,
    fOut, g_pid.isOutsideTempFresh(now) ? "true" : "false",
    fBase, fP, fI, fD, fFlow,
    g_pid.bHeating ? "true" : "false",
    g_pid.bLags ? "true" : "false",
    g_pid.bDhwActive ? "true" : "false",
    g_pid.bControllingPic ? "true" : "false",
    settings.pid.bFollowIsense ? "true" : "false",
    settings.pid.bSyncToIsense ? "true" : "false",
    answers,
    fKp, fKi, fKd, fSlope, fOffset,
    settings.pid.bContinuous ? "true" : "false",
    settings.pid.bLearnCurve ? "true" : "false",
    g_pid.bLearning ? "true" : "false",
    fLSlope, fLOffset,
    settings.pid.bClimb ? "true" : "false", fClimbBoost, fClimbTaper, g_pid.bClimbing ? "true" : "false", fBoost,
    fFeedCorr, fShift,
    fMin, fMax, fDb,
    (unsigned)settings.pid.iMinOnSec,
    (unsigned)settings.pid.iMinOffSec,
    (unsigned)settings.pid.iSensorTimeoutSec);

  sendCorsOriginHeader();
  httpServer.send(200, F("application/json"), buf);
}

// REST endpoint: GET/POST /api/v2/pid
void handlePidAPI(HTTPMethod method)
{
  if (method == HTTP_GET) {
    pidSendStatus();
    return;
  }

  if (method == HTTP_POST || method == HTTP_PUT) {
    const String &body = httpServer.arg(0);
    if (body.length() == 0 || body[0] != '{') {
      sendApiError(400, F("Expected JSON object"));
      return;
    }
    char val[32];
    bool updated = false;
    bool forceStep = false;

    if (extractJsonField(body, F("enabled"), val, sizeof(val)))          { updateSetting("PIDenabled", val); updated = forceStep = true; }
    if (extractJsonField(body, F("mode"), val, sizeof(val)))             { updateSetting("PIDmode", val); updated = forceStep = true; }
    if (extractJsonField(body, F("target"), val, sizeof(val))) {
      char *endp = nullptr;
      float t = strtof(val, &endp);
      if (endp != val && std::isfinite(t)) { pidSetExternalTarget(t); updated = forceStep = true; }
    }
    for (NamedAnswer &a : g_answers) {
      if (extractJsonField(body, FPSTR(a.name), val, sizeof(val)) && pidAnswerValue(a, val)) updated = true;
    }
    if (extractJsonField(body, F("kp"), val, sizeof(val)))               { updateSetting("PIDkp", val); updated = forceStep = true; }
    if (extractJsonField(body, F("ki"), val, sizeof(val)))               { updateSetting("PIDki", val); updated = forceStep = true; }
    if (extractJsonField(body, F("kd"), val, sizeof(val)))               { updateSetting("PIDkd", val); updated = forceStep = true; }
    if (extractJsonField(body, F("curve_slope"), val, sizeof(val)))      { updateSetting("PIDcurveslope", val); pidForgetLearned(); updated = forceStep = true; }
    if (extractJsonField(body, F("curve_offset"), val, sizeof(val)))     { updateSetting("PIDcurveoffset", val); pidForgetLearned(); updated = forceStep = true; }
    if (extractJsonField(body, F("continuous"), val, sizeof(val)))       { updateSetting("PIDcontinuous", val); updated = forceStep = true; }
    if (extractJsonField(body, F("climb"), val, sizeof(val)))            { updateSetting("PIDclimb", val); updated = forceStep = true; }
    if (extractJsonField(body, F("climb_boost"), val, sizeof(val)))      { updateSetting("PIDclimbboost", val); updated = forceStep = true; }
    if (extractJsonField(body, F("climb_taper"), val, sizeof(val)))      { updateSetting("PIDclimbtaper", val); updated = forceStep = true; }
    if (extractJsonField(body, F("learn"), val, sizeof(val)))            { updateSetting("PIDlearn", val); updated = forceStep = true; }
    if (extractJsonField(body, F("forget_learned"), val, sizeof(val)) && EVALBOOLEAN(val)) { pidForgetLearned(); updated = forceStep = true; }
    if (extractJsonField(body, F("min_flow"), val, sizeof(val)))         { updateSetting("PIDminflow", val); updated = forceStep = true; }
    if (extractJsonField(body, F("max_flow"), val, sizeof(val)))         { updateSetting("PIDmaxflow", val); updated = forceStep = true; }
    if (extractJsonField(body, F("deadband"), val, sizeof(val)))         { updateSetting("PIDdeadband", val); updated = forceStep = true; }
    if (extractJsonField(body, F("min_on_s"), val, sizeof(val)))         { updateSetting("PIDminonsec", val); updated = forceStep = true; }
    if (extractJsonField(body, F("min_off_s"), val, sizeof(val)))        { updateSetting("PIDminoffsec", val); updated = forceStep = true; }
    if (extractJsonField(body, F("sensor_timeout_s"), val, sizeof(val))) { updateSetting("PIDsensortimeout", val); updated = forceStep = true; }
    if (extractJsonField(body, F("follow_isense"), val, sizeof(val)))    { updateSetting("PIDfollowisense", val); updated = forceStep = true; }
    if (extractJsonField(body, F("sync_to_isense"), val, sizeof(val)))   { updateSetting("PIDsynctoisense", val); updated = forceStep = true; }
    if (extractJsonField(body, F("feed_correction"), val, sizeof(val))) {
      char *endp = nullptr;
      float v = strtof(val, &endp);
      if (endp != val && std::isfinite(v)) {
        if (g_pid.setFeedCorrection(v, millis())) forceStep = true;
        updated = true;
      }
    }
    if (extractJsonField(body, F("target_shift"), val, sizeof(val))) {
      char *endp = nullptr;
      float v = strtof(val, &endp);
      if (endp != val && std::isfinite(v)) {
        if (g_pid.setTargetShift(v, millis())) forceStep = true;
        updated = true;
      }
    }

    if (!updated) {
      sendApiError(400, F("No recognized PID fields in JSON body"));
      return;
    }

    if (forceStep) {
      g_pidForceStep = true;
      handlePidThermostat();
    }
    pidSendStatus();
    return;
  }

  sendApiMethodNotAllowed(F("GET, POST, PUT"));
}
