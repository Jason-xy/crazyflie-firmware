/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 * sysid_bsync.c - Wireless 250 Hz B-Sync-RF SysID exciter and telemetry
 */

#include <math.h>
#include <string.h>

#include "autoconf.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include "controller.h"
#include "crtp.h"
#include "log.h"
#include "motors.h"
#include "platformservice.h"
#include "supervisor.h"
#include "sysid_bsync.h"

#define SYSID_CMD_QUEUE_LEN         8u
#define SYSID_TX_FREE_MIN_SLOTS     32
#define SYSID_MAX_FREQ_CHZ          5000u
#define SYSID_MAX_TONE_AMP_CDEGS    10000u
#define SYSID_MAX_DURATION_MS       20000u
#define SYSID_MIN_PULSE_MS          20u
#define SYSID_MAX_PULSE_MS          2000u
#define SYSID_WDT_TIMEOUT_MS        250u
#define SYSID_MAX_TILT_DEG          35.0f
#define SYSID_MAX_GYRO_DEGS         300.0f
#define SYSID_GYRO_DEBOUNCE_TICKS   8u    /* 16 ms @ 500 Hz */
#define SYSID_SAT_DEBOUNCE_TICKS    50u   /* 100 ms @ 500 Hz */
#define SYSID_RENORM_PERIOD_TICKS   250u  /* 0.5 s @ 500 Hz */
#define SYSID_AMP_HARD_MAX_RP       80.0f
#define SYSID_AMP_HARD_MAX_YAW      100.0f
#define SYSID_PI_F                  3.14159265358979323846f

typedef struct {
  uint32_t seq;
  uint8_t size;
  uint8_t data[CRTP_MAX_DATA_SIZE];
} sysid_cmd_item_t;

typedef struct {
  uint16_t freq_cHz;
  int16_t  phase_mrad;
  uint16_t amp_cdeg_s;
} sysid_tone_cfg_t;

typedef struct {
  float amp, c, s, dc, ds;
} sysid_osc_t;

typedef struct {
  uint8_t  axis;
  bool     exciterActive, yawKdMuted;
  int16_t  uInj, rateRef, rateMeas, cmdTorque;
  uint16_t actuatorThrust;
} sysid_tick_snap_t;

static struct {
  bool isInit, streamEnabled, muteYawKdStream;
  bool exciterActive, exciterMuteYawKd, appliedYawKdMuted, pendingNormalFinish;
  bool softAborted, txDropPrev, prevConnected, prevArmed, doubletWaitAlign;
  uint8_t streamAxisMonitor, lastSegId, activeAxis, waveType, numTones, loadedLoadId;
  uint32_t loadedMask, totalTicks, rampTicks, tickIdx, lastHbTick, txDropCnt;
  uint16_t gyroConsecTicks, satConsecTicks;
  float ampCap;
  sysid_tone_cfg_t tones[SYSID_MAX_TONES];
  sysid_osc_t osc[SYSID_MAX_TONES];
  sysid_tick_snap_t snap;
} ctx;

static QueueHandle_t cmdQueue;
/* Keep static queue buffers in regular .bss (0 B CCM) so CCM-tight configs (e.g. cf2) also fit. */
static uint8_t cmdQueueStorage[SYSID_CMD_QUEUE_LEN * sizeof(sysid_cmd_item_t)];
static StaticQueue_t cmdQueueMgm;
static uint32_t cmdSeqProd;
static uint32_t stopSeqProd;
static uint32_t stopSeqCons;

static inline uint16_t readU16Le(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline bool isStopPending(void) {
  return (int32_t)(__atomic_load_n(&stopSeqProd, __ATOMIC_ACQUIRE) - stopSeqCons) > 0;
}

static int16_t scaleDegsToI16(float degs) {
  if (!isfinite(degs)) { return 0; }
  const float scaled = degs * 50.0f;
  if (scaled >= 32767.0f) { return 32767; }
  if (scaled <= -32767.0f) { return -32767; }
  return (int16_t)lroundf(scaled);
}

static int16_t clampI32ToI16(int32_t v) {
  if (v > 32767) { return 32767; }
  if (v < -32767) { return -32767; }
  return (int16_t)v;
}

static uint16_t clampFloatToU16(float v) {
  if (!isfinite(v) || v <= 0.0f) { return 0u; }
  if (v >= 65535.0f) { return 65535u; }
  return (uint16_t)lroundf(v);
}

static bool isHoverGateOk(const setpoint_t *sp) {
  return sp != NULL &&
         controllerGetType() == ControllerTypePID &&
         supervisorIsArmed() && supervisorCanFly() && supervisorIsFlying() &&
         sp->mode.x == modeVelocity && sp->mode.y == modeVelocity &&
         sp->mode.z == modeAbs && sp->mode.roll == modeDisable &&
         sp->mode.pitch == modeDisable;
}

static void stopExciter(bool isFwSafetyTrip) {
  ctx.exciterActive = false;
  ctx.exciterMuteYawKd = false;
  ctx.pendingNormalFinish = false;
  ctx.doubletWaitAlign = false;
  ctx.gyroConsecTicks = 0u;
  ctx.satConsecTicks = 0u;
  if (isFwSafetyTrip) {
    ctx.muteYawKdStream = false;
    ctx.softAborted = true;
  }
}

static void stopStreamAndClearLatch(bool resetSession) {
  stopExciter(false);
  ctx.streamEnabled = false;
  ctx.streamAxisMonitor = SYSID_AXIS_NONE;
  ctx.muteYawKdStream = false;
  ctx.appliedYawKdMuted = false;
  ctx.softAborted = false;
  ctx.txDropPrev = false;
  if (resetSession) {
    ctx.lastSegId = 0u;
    ctx.loadedMask = 0u;
  }
}

static void handleCmdStream(const uint8_t *d, uint8_t size) {
  if (size != 5u || d[2] > 1u || d[3] > SYSID_AXIS_YAW || d[4] > 1u) {
    return;
  }
  if (d[2] == 0u) {
    stopStreamAndClearLatch(false);
    return;
  }
  ctx.streamEnabled = true;
  ctx.streamAxisMonitor = d[3];
  ctx.muteYawKdStream = (d[3] == SYSID_AXIS_YAW) && (d[4] == 1u);
}

static void handleCmdLoadTones(const uint8_t *d, uint8_t size) {
  if (ctx.exciterActive || size < 5u) {
    return;
  }
  const uint8_t loadId = d[2], startIdx = d[3], count = d[4];
  if (count == 0u || count > SYSID_MAX_TONES_PER_PKT ||
      (uint16_t)startIdx + (uint16_t)count > SYSID_MAX_TONES ||
      size != (uint8_t)(5u + count * 6u)) {
    return;
  }

  sysid_tone_cfg_t parsed[SYSID_MAX_TONES_PER_PKT];
  for (uint8_t i = 0u; i < count; i++) {
    const uint8_t *e = &d[5u + i * 6u];
    const uint16_t freq = readU16Le(e);
    const int16_t phase = (int16_t)readU16Le(e + 2u);
    const uint16_t amp = readU16Le(e + 4u);
    if (freq == 0u || freq > SYSID_MAX_FREQ_CHZ || amp > SYSID_MAX_TONE_AMP_CDEGS) {
      return;
    }
    parsed[i] = (sysid_tone_cfg_t){ .freq_cHz = freq, .phase_mrad = phase, .amp_cdeg_s = amp };
  }

  if (loadId != ctx.loadedLoadId) {
    ctx.loadedLoadId = loadId;
    ctx.loadedMask = 0u;
  }
  for (uint8_t i = 0u; i < count; i++) {
    const uint8_t idx = (uint8_t)(startIdx + i);
    ctx.tones[idx] = parsed[i];
    ctx.loadedMask |= (1u << idx);
  }
}

static void handleCmdStart(const uint8_t *d, uint8_t size, const setpoint_t *sp) {
  if (size != 14u || ctx.exciterActive) {
    return;
  }
  const uint8_t segId = d[2], axis = d[3], waveType = d[4];
  const uint8_t loadId = d[5], numTones = d[6], muteYawKd = d[7];
  const uint16_t ampCdegs = readU16Le(&d[8]);
  const uint16_t durationMs = readU16Le(&d[10]);
  const uint16_t rampOrPulseMs = readU16Le(&d[12]);

  if (segId == 0u || segId == ctx.lastSegId ||
      axis < SYSID_AXIS_ROLL || axis > SYSID_AXIS_YAW || muteYawKd > 1u ||
      durationMs == 0u || durationMs > SYSID_MAX_DURATION_MS || !isHoverGateOk(sp)) {
    return;
  }

  if (waveType == SYSID_WAVE_MULTISINE) {
    if (numTones == 0u || numTones > SYSID_MAX_TONES || loadId != ctx.loadedLoadId) {
      return;
    }
    const uint32_t reqMask = (numTones == 32u) ? 0xFFFFFFFFu : ((1u << numTones) - 1u);
    if ((ctx.loadedMask & reqMask) != reqMask) {
      return;
    }
    ctx.numTones = numTones;
    ctx.totalTicks = ((uint32_t)durationMs + 1u) / 2u;
    ctx.rampTicks = (uint32_t)rampOrPulseMs / 2u;
    if (2u * ctx.rampTicks > ctx.totalTicks) {
      ctx.rampTicks = ctx.totalTicks / 2u;
    }
    ctx.doubletWaitAlign = false;
    for (uint8_t k = 0u; k < numTones; k++) {
      const float phaseRad = (float)ctx.tones[k].phase_mrad * 0.001f;
      const float omega = (2.0f * SYSID_PI_F * (float)ctx.tones[k].freq_cHz) / 50000.0f;
      ctx.osc[k] = (sysid_osc_t){
        .amp = (float)ctx.tones[k].amp_cdeg_s * 0.01f,
        .c = cosf(phaseRad), .s = sinf(phaseRad),
        .dc = cosf(omega),   .ds = sinf(omega),
      };
    }
  } else if (waveType == SYSID_WAVE_DOUBLET_POS || waveType == SYSID_WAVE_DOUBLET_NEG) {
    if (numTones != 0u || rampOrPulseMs < SYSID_MIN_PULSE_MS ||
        rampOrPulseMs > SYSID_MAX_PULSE_MS || (rampOrPulseMs % 4u) != 0u ||
        durationMs != (uint16_t)(2u * rampOrPulseMs)) {
      return;
    }
    ctx.numTones = 0u;
    ctx.totalTicks = (uint32_t)durationMs / 2u;
    ctx.rampTicks = 0u;
    ctx.doubletWaitAlign = true;
  } else {
    return;
  }

  const float hardMax = (axis == SYSID_AXIS_YAW) ? SYSID_AMP_HARD_MAX_YAW : SYSID_AMP_HARD_MAX_RP;
  const float reqAmp = (float)ampCdegs * 0.01f;
  ctx.ampCap = (reqAmp < hardMax) ? reqAmp : hardMax;
  ctx.softAborted = false;
  ctx.pendingNormalFinish = false;
  ctx.lastSegId = segId;
  ctx.activeAxis = axis;
  ctx.waveType = waveType;
  ctx.streamEnabled = true;
  ctx.streamAxisMonitor = axis;
  if (axis != SYSID_AXIS_YAW || muteYawKd == 0u) {
    ctx.muteYawKdStream = false;
  }
  ctx.exciterMuteYawKd = (axis == SYSID_AXIS_YAW) && (muteYawKd == 1u);
  ctx.tickIdx = 0u;
  ctx.gyroConsecTicks = 0u;
  ctx.satConsecTicks = 0u;
  ctx.lastHbTick = xTaskGetTickCount();
  ctx.exciterActive = true;
}

static void drainCommandQueue(const setpoint_t *sp, bool discardStaleActive) {
  if (cmdQueue == NULL) {
    return;
  }
  const uint32_t latestStop = __atomic_load_n(&stopSeqProd, __ATOMIC_ACQUIRE);
  bool stopApplied = !((int32_t)(latestStop - stopSeqCons) > 0);
  sysid_cmd_item_t item;
  while (xQueueReceive(cmdQueue, &item, 0) == pdTRUE) {
    const bool beforeStop = !stopApplied && ((int32_t)(item.seq - latestStop) <= 0);
    if (!stopApplied && !beforeStop) {
      stopExciter(false);
      stopSeqCons = latestStop;
      stopApplied = true;
    }
    if (item.size < 2u || item.data[0] != SYSID_BSYNC_MAGIC) {
      continue;
    }
    switch (item.data[1]) {
      case SYSID_CMD_STREAM:
        handleCmdStream(item.data, item.size);
        break;
      case SYSID_CMD_LOAD_TONES:
        handleCmdLoadTones(item.data, item.size);
        break;
      case SYSID_CMD_START:
        if (!beforeStop && !discardStaleActive) {
          handleCmdStart(item.data, item.size, sp);
        }
        break;
      case SYSID_CMD_HEARTBEAT:
        if (!beforeStop && !discardStaleActive &&
            item.size == 4u && ctx.exciterActive && item.data[2] == ctx.lastSegId) {
          ctx.lastHbTick = xTaskGetTickCount();
        }
        break;
      default:
        break;
    }
  }
  if (!stopApplied) {
    stopExciter(false);
    stopSeqCons = latestStop;
  }
}

void sysidBsyncInit(void) {
  if (ctx.isInit) {
    return;
  }
  memset(&ctx, 0, sizeof(ctx));
  cmdSeqProd = 0u;
  __atomic_store_n(&stopSeqProd, 0u, __ATOMIC_RELEASE);
  stopSeqCons = 0u;
  cmdQueue = xQueueCreateStatic(SYSID_CMD_QUEUE_LEN, sizeof(sysid_cmd_item_t),
                                cmdQueueStorage, &cmdQueueMgm);
  ctx.isInit = true;
}

void sysidBsyncHandleUplink(const uint8_t *data, uint8_t size) {
  if (data == NULL || size < 2u || size > CRTP_MAX_DATA_SIZE ||
      data[0] != SYSID_BSYNC_MAGIC || cmdQueue == NULL) {
    return;
  }
  const uint32_t seq = ++cmdSeqProd;
  if (data[1] == SYSID_CMD_STOP) {
    __atomic_store_n(&stopSeqProd, seq, __ATOMIC_RELEASE);
    return;
  }
  sysid_cmd_item_t item;
  item.seq = seq;
  item.size = size;
  memcpy(item.data, data, size);
  (void)xQueueSend(cmdQueue, &item, 0);
}

bool sysidBsyncShouldMuteYawKd(void) {
  bool mute = false;
  if (supervisorIsArmed() && crtpIsConnected()) {
    if (ctx.exciterActive && !isStopPending()) {
      mute = (ctx.activeAxis == SYSID_AXIS_YAW) && ctx.exciterMuteYawKd;
    } else if (ctx.streamEnabled) {
      mute = (ctx.streamAxisMonitor == SYSID_AXIS_YAW) && ctx.muteYawKdStream;
    }
  }
  ctx.appliedYawKdMuted = mute;
  return mute;
}

static float evalExciterSample(stabilizerStep_t step) {
  if (ctx.waveType == SYSID_WAVE_MULTISINE) {
    float u = 0.0f;
    const bool doRenorm = (((ctx.tickIdx + 1u) % SYSID_RENORM_PERIOD_TICKS) == 0u);
    for (uint8_t k = 0u; k < ctx.numTones; k++) {
      sysid_osc_t *o = &ctx.osc[k];
      u += o->amp * o->s;
      const float nc = o->c * o->dc - o->s * o->ds;
      const float ns = o->s * o->dc + o->c * o->ds;
      o->c = nc;
      o->s = ns;
      if (doRenorm) {
        const float inv = 1.5f - 0.5f * (o->c * o->c + o->s * o->s);
        o->c *= inv;
        o->s *= inv;
      }
    }
    float env = 1.0f;
    if (ctx.rampTicks > 0u) {
      if (ctx.tickIdx < ctx.rampTicks) {
        env = 0.5f * (1.0f - cosf(SYSID_PI_F * (float)ctx.tickIdx / (float)ctx.rampTicks));
      } else if (ctx.tickIdx >= (ctx.totalTicks - ctx.rampTicks)) {
        env = 0.5f * (1.0f - cosf(SYSID_PI_F * (float)(ctx.totalTicks - 1u - ctx.tickIdx) / (float)ctx.rampTicks));
      }
    }
    u *= env;
    if (u > ctx.ampCap) { u = ctx.ampCap; }
    else if (u < -ctx.ampCap) { u = -ctx.ampCap; }
    if (++ctx.tickIdx >= ctx.totalTicks) {
      ctx.pendingNormalFinish = true;
    }
    return u;
  }

  /* Doublet: align rising edge on stabilizerStep % 4 == 0 (at most 2 ms wait) */
  if (ctx.doubletWaitAlign) {
    if ((step % 4u) != 0u) {
      return 0.0f;
    }
    ctx.doubletWaitAlign = false;
  }
  const float firstSign = (ctx.waveType == SYSID_WAVE_DOUBLET_POS) ? 1.0f : -1.0f;
  const float u = (ctx.tickIdx < (ctx.totalTicks / 2u)) ? (firstSign * ctx.ampCap) : (-firstSign * ctx.ampCap);
  if (++ctx.tickIdx >= ctx.totalTicks) {
    ctx.pendingNormalFinish = true;
  }
  return u;
}

void sysidBsyncStepAndInject(stabilizerStep_t stabilizerStep,
                             const setpoint_t *setpoint,
                             const sensorData_t *sensors,
                             const state_t *state,
                             attitude_t *rateDesired) {
  float uInjFlu = 0.0f;
  bool activeThisTick = false;

  if (ctx.exciterActive) {
    const uint32_t nowTick = xTaskGetTickCount();
    const float tiltSq = state->attitude.roll * state->attitude.roll +
                         state->attitude.pitch * state->attitude.pitch;
    const bool gyroHigh = !(fabsf(sensors->gyro.x) <= SYSID_MAX_GYRO_DEGS &&
                            fabsf(sensors->gyro.y) <= SYSID_MAX_GYRO_DEGS &&
                            fabsf(sensors->gyro.z) <= SYSID_MAX_GYRO_DEGS);

    if (ctx.pendingNormalFinish || isStopPending()) {
      stopExciter(false);
    } else if ((uint32_t)(nowTick - ctx.lastHbTick) > M2T(SYSID_WDT_TIMEOUT_MS) ||
               !isHoverGateOk(setpoint) ||
               !(tiltSq <= (SYSID_MAX_TILT_DEG * SYSID_MAX_TILT_DEG))) {
      stopExciter(true);
    } else if (gyroHigh) {
      if (ctx.gyroConsecTicks < 0xFFFFu) { ctx.gyroConsecTicks++; }
      if (ctx.gyroConsecTicks >= SYSID_GYRO_DEBOUNCE_TICKS) { stopExciter(true); }
    } else {
      ctx.gyroConsecTicks = 0u;
    }

    if (ctx.exciterActive) {
      const uint8_t axis = ctx.activeAxis;
      activeThisTick = true;
      uInjFlu = evalExciterSample(stabilizerStep);
      if (axis == SYSID_AXIS_ROLL)       { rateDesired->roll  += uInjFlu; }
      else if (axis == SYSID_AXIS_PITCH) { rateDesired->pitch -= uInjFlu; }
      else if (axis == SYSID_AXIS_YAW)   { rateDesired->yaw   += uInjFlu; }
    }
  }

  const uint8_t axis = activeThisTick ? ctx.activeAxis : ctx.streamAxisMonitor;
  float rateRefFlu = 0.0f, rateMeasFlu = 0.0f;
  if (axis == SYSID_AXIS_ROLL) {
    rateRefFlu = rateDesired->roll;   rateMeasFlu = sensors->gyro.x;
  } else if (axis == SYSID_AXIS_PITCH) {
    rateRefFlu = -rateDesired->pitch; rateMeasFlu = sensors->gyro.y;
  } else if (axis == SYSID_AXIS_YAW) {
    rateRefFlu = rateDesired->yaw;    rateMeasFlu = sensors->gyro.z;
  }

  ctx.snap.axis = axis;
  ctx.snap.exciterActive = activeThisTick;
  ctx.snap.yawKdMuted = ctx.appliedYawKdMuted;
  ctx.snap.uInj = scaleDegsToI16(uInjFlu);
  ctx.snap.rateRef = scaleDegsToI16(rateRefFlu);
  ctx.snap.rateMeas = scaleDegsToI16(rateMeasFlu);
}

void sysidBsyncCaptureControl(const control_t *control) {
  int32_t torqueFlu = 0;
  if (ctx.snap.axis == SYSID_AXIS_ROLL)       { torqueFlu = (int32_t)control->roll; }
  else if (ctx.snap.axis == SYSID_AXIS_PITCH) { torqueFlu = -(int32_t)control->pitch; }
  else if (ctx.snap.axis == SYSID_AXIS_YAW)   { torqueFlu = -(int32_t)control->yaw; }
  ctx.snap.cmdTorque = clampI32ToI16(torqueFlu);
  ctx.snap.actuatorThrust = clampFloatToU16(control->thrust);
}

void sysidBsyncOnStabilizerTick(stabilizerStep_t stabilizerStep,
                                const setpoint_t *setpoint,
                                bool isCapped,
                                bool hitIdle) {
  const bool nowConnected = crtpIsConnected();
  const bool nowArmed = supervisorIsArmed();
  const bool edgeReset = (ctx.prevConnected && !nowConnected) || (ctx.prevArmed && !nowArmed);
  ctx.prevConnected = nowConnected;
  ctx.prevArmed = nowArmed;

  if (edgeReset) {
    stopStreamAndClearLatch(true);
  }

  if (controllerGetType() != ControllerTypePID) {
    if (ctx.exciterActive) {
      stopExciter(true);
    }
    memset(&ctx.snap, 0, sizeof(ctx.snap));
    ctx.snap.axis = ctx.streamAxisMonitor;
  } else if (ctx.exciterActive && RATE_DO_EXECUTE(ATTITUDE_RATE, stabilizerStep)) {
    if (isCapped || hitIdle) {
      if (ctx.satConsecTicks < 0xFFFFu) { ctx.satConsecTicks++; }
      if (ctx.satConsecTicks >= SYSID_SAT_DEBOUNCE_TICKS) { stopExciter(true); }
    } else {
      ctx.satConsecTicks = 0u;
    }
    if (ctx.pendingNormalFinish && ctx.exciterActive) {
      stopExciter(false);
    }
  }

  if (RATE_DO_EXECUTE(RATE_250_HZ, stabilizerStep) && ctx.streamEnabled && nowConnected) {
    if (crtpGetFreeTxQueuePackets() < SYSID_TX_FREE_MIN_SLOTS) {
      ctx.txDropCnt++;
      ctx.txDropPrev = true;
    } else {
      sysid_bsync_frame_t frame;
      frame.step16 = (uint16_t)(stabilizerStep & 0xFFFFu);
      frame.u_inj = ctx.snap.uInj;
      frame.rate_ref = ctx.snap.rateRef;
      frame.rate_meas = ctx.snap.rateMeas;
      frame.cmd_torque = ctx.snap.cmdTorque;
      frame.actuator_thrust = ctx.snap.actuatorThrust;
      for (uint32_t i = 0u; i < 4u; i++) {
        frame.m[i] = motorsGetRatio(i);
#ifdef CONFIG_MOTORS_ESC_PROTOCOL_DSHOT_BIDIRECTIONAL
        frame.rpm[i] = motorsGetRPM(i);
#else
        frame.rpm[i] = 0xFFFFu;
#endif
      }
      frame.flags = (uint16_t)((ctx.snap.axis & SYSID_FLAG_AXIS_MASK) |
          (ctx.snap.exciterActive ? SYSID_FLAG_EXCITER_ACTIVE : 0u) |
          (ctx.snap.yawKdMuted    ? SYSID_FLAG_YAW_KD_MUTED   : 0u) |
          (isCapped               ? SYSID_FLAG_IS_CAPPED      : 0u) |
          (hitIdle                ? SYSID_FLAG_HIT_IDLE       : 0u) |
          (ctx.txDropPrev         ? SYSID_FLAG_TX_DROP_PREV   : 0u) |
          (ctx.softAborted        ? SYSID_FLAG_SOFT_ABORTED   : 0u) |
          ((supervisorGetInfoBitfield() & 0xFFu) << SYSID_FLAG_SUP_INFO_SHIFT));

      CRTPPacket pk;
      pk.header = 0u;
      pk.size = sizeof(frame);
      memcpy(pk.data, &frame, sizeof(frame));
      if (platformserviceSendAppchannelPacket(&pk) == pdTRUE) {
        ctx.txDropPrev = false;
      } else {
        ctx.txDropCnt++;
        ctx.txDropPrev = true;
      }
    }
  }

  drainCommandQueue(setpoint, edgeReset);
}

#ifdef UNIT_TEST_MODE
void sysidBsyncResetForTest(void) {
  memset(&ctx, 0, sizeof(ctx));
  cmdSeqProd = 0u;
  __atomic_store_n(&stopSeqProd, 0u, __ATOMIC_RELEASE);
  stopSeqCons = 0u;
  cmdQueue = NULL;
}
uint32_t sysidBsyncGetTxDropCountForTest(void) { return ctx.txDropCnt; }
bool sysidBsyncIsActiveForTest(void) { return ctx.exciterActive; }
#endif

LOG_GROUP_START(sysid)
LOG_ADD(LOG_UINT32, txDrop, &ctx.txDropCnt)
LOG_ADD(LOG_UINT8, active, &ctx.exciterActive)
LOG_GROUP_STOP(sysid)
