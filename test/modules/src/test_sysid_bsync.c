// File under test sysid_bsync.c
// @MODULE "controller/attitude_pid_controller.c"
// @MODULE "pid.c"
// @MODULE "filter.c"
// @MODULE "num.c"
#include "sysid_bsync.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "unity.h"
#include "FreeRTOS.h"            // @NO_MODULE
#include "queue.h"               // @NO_MODULE
#include "crtp.h"                // @NO_MODULE
#include "controller.h"          // @NO_MODULE
#include "attitude_controller.h" // @NO_MODULE
#include "pid.h"                 // @NO_MODULE
#include "autoconf.h"            // @NO_MODULE

extern PidObject pidYaw;

/* ---- Fake FreeRTOS tick & static queue ---- */
static uint32_t fakeTickMs;

typedef struct {
  uint8_t *storage;
  UBaseType_t capacity, itemSize, head, tail, count;
} FakeQueue;

static FakeQueue fakeQueue;

TickType_t xTaskGetTickCount(void) { return (TickType_t)fakeTickMs; }

QueueHandle_t xQueueGenericCreateStatic(const UBaseType_t uxQueueLength,
                                        const UBaseType_t uxItemSize,
                                        uint8_t *pucQueueStorage,
                                        StaticQueue_t *pxStaticQueue,
                                        const uint8_t ucQueueType) {
  (void)pxStaticQueue;
  (void)ucQueueType;
  fakeQueue = (FakeQueue){ .storage = pucQueueStorage, .capacity = uxQueueLength, .itemSize = uxItemSize };
  return (QueueHandle_t)&fakeQueue;
}

BaseType_t xQueueGenericSend(QueueHandle_t xQueue, const void *const pvItemToQueue,
                             TickType_t xTicksToWait, const BaseType_t xCopyPosition) {
  (void)xTicksToWait;
  (void)xCopyPosition;
  FakeQueue *q = (FakeQueue *)xQueue;
  if (q == NULL || q->count >= q->capacity) { return errQUEUE_FULL; }
  memcpy(q->storage + (q->tail * q->itemSize), pvItemToQueue, q->itemSize);
  q->tail = (q->tail + 1u) % q->capacity;
  q->count++;
  return pdTRUE;
}

BaseType_t xQueueReceive(QueueHandle_t xQueue, void *const pvBuffer, TickType_t xTicksToWait) {
  (void)xTicksToWait;
  FakeQueue *q = (FakeQueue *)xQueue;
  if (q == NULL || q->count == 0u) { return pdFALSE; }
  memcpy(pvBuffer, q->storage + (q->head * q->itemSize), q->itemSize);
  q->head = (q->head + 1u) % q->capacity;
  q->count--;
  return pdTRUE;
}

/* ---- Fake firmware platform/controller/supervisor/motors/CRTP hooks ---- */
static bool fakeConnected, fakeCanFly, fakeIsFlying, fakeIsArmed;
static int fakeFreeTxSlots, fakeSendReturn;
static ControllerType fakeControllerType;
static uint16_t fakeSupInfo, fakeMotorRatios[4], fakeMotorRpms[4];
static CRTPPacket capturedTxPkts[32];
static uint32_t capturedTxCount;

bool crtpIsConnected(void) { return fakeConnected; }
int crtpGetFreeTxQueuePackets(void) { return fakeFreeTxSlots; }
ControllerType controllerGetType(void) { return fakeControllerType; }
bool supervisorCanFly(void) { return fakeCanFly; }
bool supervisorIsFlying(void) { return fakeIsFlying; }
bool supervisorIsArmed(void) { return fakeIsArmed; }
uint16_t supervisorGetInfoBitfield(void) { return fakeSupInfo; }
uint16_t motorsGetRatio(uint32_t id) { return (id < 4u) ? fakeMotorRatios[id] : 0u; }
#ifdef CONFIG_MOTORS_ESC_PROTOCOL_DSHOT_BIDIRECTIONAL
uint16_t motorsGetRPM(uint32_t id) { return (id < 4u) ? fakeMotorRpms[id] : 0xFFFFu; }
#endif

int platformserviceSendAppchannelPacket(CRTPPacket *p) {
  if (fakeSendReturn != pdTRUE) { return fakeSendReturn; }
  p->port = CRTP_PORT_PLATFORM;
  p->channel = 0x02u;
  if (capturedTxCount < 32u) { capturedTxPkts[capturedTxCount] = *p; }
  capturedTxCount++;
  return pdTRUE;
}

/* ---- Wire & simulation helpers ---- */
static void putU16Le(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)((v >> 8) & 0xFFu);
}
static uint16_t getU16Le(const uint8_t *p) { return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }
static int16_t getI16Le(const uint8_t *p) { return (int16_t)getU16Le(p); }

static setpoint_t makeHoverSetpoint(void) {
  setpoint_t sp;
  memset(&sp, 0, sizeof(sp));
  sp.mode.x = modeVelocity;
  sp.mode.y = modeVelocity;
  sp.mode.z = modeAbs;
  sp.mode.roll = modeDisable;
  sp.mode.pitch = modeDisable;
  sp.mode.yaw = modeVelocity;
  sp.position.z = 0.6f;
  return sp;
}

static void sendCmdStream(uint8_t en, uint8_t axis, uint8_t mute) {
  const uint8_t pkt[5] = { SYSID_BSYNC_MAGIC, SYSID_CMD_STREAM, en, axis, mute };
  sysidBsyncHandleUplink(pkt, sizeof(pkt));
}
static void sendCmdStop(void) {
  const uint8_t pkt[2] = { SYSID_BSYNC_MAGIC, SYSID_CMD_STOP };
  sysidBsyncHandleUplink(pkt, sizeof(pkt));
}
static void sendCmdHeartbeat(uint8_t segId, uint8_t en) {
  const uint8_t pkt[4] = { SYSID_BSYNC_MAGIC, SYSID_CMD_HEARTBEAT, segId, en };
  sysidBsyncHandleUplink(pkt, sizeof(pkt));
}
static void sendCmdLoadOneTone(uint8_t loadId, uint8_t idx, uint16_t freqChz, int16_t phaseMrad, uint16_t ampCdegs) {
  uint8_t pkt[11] = { SYSID_BSYNC_MAGIC, SYSID_CMD_LOAD_TONES, loadId, idx, 1u };
  putU16Le(&pkt[5], freqChz);
  putU16Le(&pkt[7], (uint16_t)phaseMrad);
  putU16Le(&pkt[9], ampCdegs);
  sysidBsyncHandleUplink(pkt, sizeof(pkt));
}
static void sendCmdStart(uint8_t segId, uint8_t axis, uint8_t wave, uint8_t loadId, uint8_t nTones,
                         uint8_t mute, uint16_t amp, uint16_t durMs, uint16_t rampOrPulseMs) {
  uint8_t pkt[14] = { SYSID_BSYNC_MAGIC, SYSID_CMD_START, segId, axis, wave, loadId, nTones, mute };
  putU16Le(&pkt[8], amp);
  putU16Le(&pkt[10], durMs);
  putU16Le(&pkt[12], rampOrPulseMs);
  sysidBsyncHandleUplink(pkt, sizeof(pkt));
}

static void drainTick(stabilizerStep_t step, const setpoint_t *sp) {
  sysidBsyncOnStabilizerTick(step, sp, false, false);
}

static uint16_t stepAndGetFlags(stabilizerStep_t step, const setpoint_t *sp,
                                const sensorData_t *sensors, const state_t *state,
                                attitude_t *rateDes, const control_t *ctrl,
                                bool isCapped, bool hitIdle) {
  sensorData_t zeroSens;
  state_t zeroState;
  attitude_t zeroRd = { 0 };
  control_t zeroCtrl;
  if (!sensors) { memset(&zeroSens, 0, sizeof(zeroSens)); sensors = &zeroSens; }
  if (!state)   { memset(&zeroState, 0, sizeof(zeroState)); state = &zeroState; }
  if (!rateDes) { rateDes = &zeroRd; }
  if (!ctrl)    { memset(&zeroCtrl, 0, sizeof(zeroCtrl)); ctrl = &zeroCtrl; }

  capturedTxCount = 0u;
  if (fakeControllerType == ControllerTypePID && RATE_DO_EXECUTE(ATTITUDE_RATE, step)) {
    (void)sysidBsyncShouldMuteYawKd();
    sysidBsyncStepAndInject(step, sp, sensors, state, rateDes);
    sysidBsyncCaptureControl(ctrl);
  }
  sysidBsyncOnStabilizerTick(step, sp, isCapped, hitIdle);
  return (capturedTxCount > 0u) ? getU16Le(&capturedTxPkts[0].data[28]) : 0u;
}

void setUp(void) {
  fakeTickMs = 1000u;
  fakeConnected = true;
  fakeFreeTxSlots = 100;
  fakeSendReturn = pdTRUE;
  fakeControllerType = ControllerTypePID;
  fakeCanFly = true;
  fakeIsFlying = true;
  fakeIsArmed = true;
  fakeSupInfo = 0x041Bu; /* lower 8 bits = 0x1B */
  for (uint32_t i = 0u; i < 4u; i++) {
    fakeMotorRatios[i] = (uint16_t)(20000u + 1000u * i);
    fakeMotorRpms[i] = (uint16_t)(11000u + 500u * i);
  }
  capturedTxCount = 0u;
  memset(capturedTxPkts, 0, sizeof(capturedTxPkts));
  sysidBsyncResetForTest();
  sysidBsyncInit();
}

void tearDown(void) {}

/* ---- 1. Frame size, byte packing, and FLU sign conventions ---- */
void testFrameSizeAndBytePackingFluSigns(void) {
  TEST_ASSERT_EQUAL_UINT32(30u, (uint32_t)sizeof(sysid_bsync_frame_t));

  setpoint_t sp = makeHoverSetpoint();
  sensorData_t sensors = { .gyro = { .x = 12.5f, .y = -8.2f, .z = 25.0f } };
  control_t ctrl = { .roll = 1234, .pitch = -2345, .yaw = -3456, .thrust = 32768.4f };

  /* Roll (axis 1): u_inj = +20 deg/s */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 2000u, 40u, 20u);
  drainTick(99u, &sp);
  attitude_t rd = { .roll = 5.0f, .pitch = 10.0f, .yaw = -3.0f };
  uint16_t flags = stepAndGetFlags(100u, &sp, &sensors, NULL, &rd, &ctrl, true, false);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 25.0f, rd.roll);
  TEST_ASSERT_EQUAL_UINT32(1u, capturedTxCount);
  TEST_ASSERT_EQUAL_UINT8(30u, capturedTxPkts[0].size);
  TEST_ASSERT_EQUAL_UINT8(CRTP_PORT_PLATFORM, capturedTxPkts[0].port);
  TEST_ASSERT_EQUAL_UINT8(0x02u, capturedTxPkts[0].channel);
  const uint8_t *b = capturedTxPkts[0].data;
  TEST_ASSERT_EQUAL_UINT16(100u, getU16Le(&b[0]));
  TEST_ASSERT_EQUAL_INT16(1000, getI16Le(&b[2]));
  TEST_ASSERT_EQUAL_INT16(1250, getI16Le(&b[4]));
  TEST_ASSERT_EQUAL_INT16(625, getI16Le(&b[6]));
  TEST_ASSERT_EQUAL_INT16(1234, getI16Le(&b[8]));
  TEST_ASSERT_EQUAL_UINT16(32768u, getU16Le(&b[10]));
  TEST_ASSERT_EQUAL_UINT16(20000u, getU16Le(&b[12]));
  TEST_ASSERT_EQUAL_UINT16(23000u, getU16Le(&b[18]));
#ifdef CONFIG_MOTORS_ESC_PROTOCOL_DSHOT_BIDIRECTIONAL
  TEST_ASSERT_EQUAL_UINT16(11000u, getU16Le(&b[20]));
  TEST_ASSERT_EQUAL_UINT16(12500u, getU16Le(&b[26]));
#else
  TEST_ASSERT_EQUAL_UINT16(0xFFFFu, getU16Le(&b[20]));
#endif
  TEST_ASSERT_EQUAL_UINT16(SYSID_AXIS_ROLL, flags & SYSID_FLAG_AXIS_MASK);
  TEST_ASSERT_TRUE((flags & SYSID_FLAG_EXCITER_ACTIVE) != 0u);
  TEST_ASSERT_TRUE((flags & SYSID_FLAG_IS_CAPPED) != 0u);
  TEST_ASSERT_EQUAL_UINT16(0x1Bu, (flags >> 8) & 0xFFu);

  /* Pitch (axis 2): FLU +20 deg/s subtracts from legacy rateDesired.pitch */
  sendCmdStop();
  sendCmdStart(2u, SYSID_AXIS_PITCH, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 2000u, 40u, 20u);
  drainTick(103u, &sp);
  rd = (attitude_t){ .roll = 5.0f, .pitch = 10.0f, .yaw = -3.0f };
  flags = stepAndGetFlags(104u, &sp, &sensors, NULL, &rd, &ctrl, false, true);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -10.0f, rd.pitch);
  b = capturedTxPkts[0].data;
  TEST_ASSERT_EQUAL_INT16(1000, getI16Le(&b[2]));
  TEST_ASSERT_EQUAL_INT16(500, getI16Le(&b[4]));
  TEST_ASSERT_EQUAL_INT16(-410, getI16Le(&b[6]));
  TEST_ASSERT_EQUAL_INT16(2345, getI16Le(&b[8]));
  TEST_ASSERT_EQUAL_UINT16(SYSID_AXIS_PITCH, flags & SYSID_FLAG_AXIS_MASK);
  TEST_ASSERT_TRUE((flags & SYSID_FLAG_HIT_IDLE) != 0u);

  /* Yaw (axis 3): FLU +30 deg/s adds to rateDesired.yaw; cmd_torque = -ctrl.yaw */
  sendCmdStop();
  sendCmdStart(3u, SYSID_AXIS_YAW, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 1u, 3000u, 40u, 20u);
  drainTick(107u, &sp);
  rd = (attitude_t){ .yaw = -3.0f };
  flags = stepAndGetFlags(108u, &sp, &sensors, NULL, &rd, &ctrl, false, false);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 27.0f, rd.yaw);
  b = capturedTxPkts[0].data;
  TEST_ASSERT_EQUAL_INT16(1500, getI16Le(&b[2]));
  TEST_ASSERT_EQUAL_INT16(1350, getI16Le(&b[4]));
  TEST_ASSERT_EQUAL_INT16(1250, getI16Le(&b[6]));
  TEST_ASSERT_EQUAL_INT16(3456, getI16Le(&b[8]));
  TEST_ASSERT_EQUAL_UINT16(SYSID_AXIS_YAW, flags & SYSID_FLAG_AXIS_MASK);
  TEST_ASSERT_TRUE((flags & SYSID_FLAG_YAW_KD_MUTED) != 0u);
}

/* ---- 2. CMD_LOAD_TONES validation, partial-load & full 32-tone mask ---- */
void testLoadTonesValidationAndPartialLoadRejection(void) {
  setpoint_t sp = makeHoverSetpoint();
  sendCmdLoadOneTone(7u, 0u, 100u, 0, 500u);
  drainTick(1u, &sp);

  /* Partial load & wrong load_id rejected */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 7u, 2u, 0u, 2000u, 1000u, 100u);
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 8u, 1u, 0u, 2000u, 1000u, 100u);
  drainTick(2u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* Invalid tones/lengths must not mutate mask */
  sendCmdLoadOneTone(7u, 1u, 0u, 0, 500u);
  sendCmdLoadOneTone(7u, 1u, 5001u, 0, 500u);
  sendCmdLoadOneTone(7u, 1u, 500u, 0, 10001u);
  const uint8_t bad0[5] = { SYSID_BSYNC_MAGIC, SYSID_CMD_LOAD_TONES, 7u, 1u, 0u };
  const uint8_t bad5[5] = { SYSID_BSYNC_MAGIC, SYSID_CMD_LOAD_TONES, 7u, 1u, 5u };
  const uint8_t badOob[11] = { SYSID_BSYNC_MAGIC, SYSID_CMD_LOAD_TONES, 7u, 32u, 1u, 100u, 0u, 0u, 0u, 100u, 0u };
  const uint8_t badLen[10] = { SYSID_BSYNC_MAGIC, SYSID_CMD_LOAD_TONES, 7u, 1u, 1u, 100u, 0u, 0u, 0u, 100u };
  sysidBsyncHandleUplink(bad0, sizeof(bad0));
  sysidBsyncHandleUplink(bad5, sizeof(bad5));
  sysidBsyncHandleUplink(badOob, sizeof(badOob));
  sysidBsyncHandleUplink(badLen, sizeof(badLen));
  drainTick(3u, &sp);
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 7u, 2u, 0u, 2000u, 1000u, 100u);
  drainTick(4u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* Complete 2-tone load succeeds; load while active is rejected */
  sendCmdLoadOneTone(7u, 1u, 250u, 500, 500u);
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 7u, 2u, 0u, 2000u, 1000u, 100u);
  drainTick(5u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  sendCmdLoadOneTone(99u, 0u, 100u, 0, 500u);
  drainTick(6u, &sp);
  sendCmdStop();
  sendCmdStart(2u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 7u, 2u, 0u, 2000u, 1000u, 100u);
  drainTick(7u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  sendCmdStop();
  drainTick(8u, &sp);

  /* Full 32-tone mask (no shift-by-32 UB) */
  for (uint8_t base = 0u; base < 32u; base = (uint8_t)(base + 4u)) {
    uint8_t pkt[29] = { SYSID_BSYNC_MAGIC, SYSID_CMD_LOAD_TONES, 42u, base, 4u };
    for (uint8_t j = 0u; j < 4u; j++) {
      putU16Le(&pkt[5u + j * 6u], (uint16_t)(100u + (base + j) * 25u));
      putU16Le(&pkt[7u + j * 6u], (uint16_t)(int16_t)((base + j) * 100));
      putU16Le(&pkt[9u + j * 6u], 100u);
    }
    sysidBsyncHandleUplink(pkt, sizeof(pkt));
    drainTick((stabilizerStep_t)(20u + base), &sp);
  }
  sendCmdStart(3u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 42u, 32u, 0u, 5000u, 1000u, 100u);
  drainTick(60u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
}

/* ---- 3. Coupled-form oscillator accuracy over 15.5 s (7,750 ticks) ---- */
void testCoupledFormOscillatorAccuracyOver15p5s(void) {
  setpoint_t sp = makeHoverSetpoint();
  const uint16_t freqs[3] = { 50u, 325u, 1200u };
  const int16_t phases[3] = { 0, 1234, -2100 };
  for (uint8_t k = 0u; k < 3u; k++) { sendCmdLoadOneTone(11u, k, freqs[k], phases[k], 100u); }
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 11u, 3u, 0u, 8000u, 15500u, 0u);
  drainTick(2u, &sp);

  float maxAbsErr = 0.0f;
  const float twoPi = 6.28318530717958647692f;
  for (uint32_t t = 0u; t < 7750u; t++) {
    if ((t % 50u) == 0u) {
      sendCmdHeartbeat(1u, 1u);
      drainTick((stabilizerStep_t)(4u + t * 2u - 1u), &sp);
    }
    attitude_t rd = { 0 };
    (void)stepAndGetFlags((stabilizerStep_t)(4u + t * 2u), &sp, NULL, NULL, &rd, NULL, false, false);
    double ref = 0.0;
    for (uint8_t k = 0u; k < 3u; k++) {
      ref += sin((double)((float)phases[k] * 0.001f) + (double)((twoPi * (float)freqs[k]) / 50000.0f) * (double)t);
    }
    const float err = fabsf(rd.roll - (float)ref);
    if (err > maxAbsErr) { maxAbsErr = err; }
    fakeTickMs += 2u;
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, maxAbsErr);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  const uint16_t flags = stepAndGetFlags(15600u, &sp, NULL, NULL, NULL, NULL, false, false);
  TEST_ASSERT_FALSE((flags & SYSID_FLAG_SOFT_ABORTED) != 0u);
}

/* ---- 4. Cosine fade boundaries & hard amplitude caps (80 R/P, 100 Yaw) ---- */
void testCosineFadeBoundariesAndAmplitudeCap(void) {
  setpoint_t sp = makeHoverSetpoint();
  sendCmdLoadOneTone(5u, 0u, 1u, 1571, 9500u);
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 5u, 1u, 0u, 9500u, 20u, 6u);
  drainTick(2u, &sp);

  float u[10];
  for (uint32_t t = 0u; t < 10u; t++) {
    attitude_t rd = { 0 };
    (void)stepAndGetFlags((stabilizerStep_t)(4u + 2u * t), &sp, NULL, NULL, &rd, NULL, false, false);
    u[t] = rd.roll;
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, u[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 95.0f * 0.25f, u[1]);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 95.0f * 0.75f, u[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 80.0f, u[3]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 80.0f, u[6]);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 95.0f * 0.75f, u[7]);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 95.0f * 0.25f, u[8]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, u[9]);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  sendCmdStart(2u, SYSID_AXIS_YAW, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 15000u, 40u, 20u);
  drainTick(30u, &sp);
  attitude_t rdYaw = { 0 };
  (void)stepAndGetFlags(32u, &sp, NULL, NULL, &rdYaw, NULL, false, false);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.0f, rdYaw.yaw);
}

/* ---- 5. Doublet 4 ms edge alignment & validation ---- */
void testDoubletAlignmentAndValidation(void) {
  setpoint_t sp = makeHoverSetpoint();
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 44u, 22u);
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 50u, 20u);
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 1u, 0u, 1000u, 40u, 20u);
  drainTick(1u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_NEG, 0u, 0u, 0u, 1500u, 40u, 20u);
  drainTick(1u, &sp);
  attitude_t rd = { 0 };
  (void)stepAndGetFlags(2u, &sp, NULL, NULL, &rd, NULL, false, false); /* 2 % 4 != 0 waits */
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, rd.roll);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  for (uint32_t k = 0u; k < 20u; k++) {
    const stabilizerStep_t step = (stabilizerStep_t)(4u + 2u * k);
    rd.roll = 0.0f;
    (void)stepAndGetFlags(step, &sp, NULL, NULL, &rd, NULL, false, false);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, (k < 10u) ? -15.0f : 15.0f, rd.roll);
    if (k == 10u) { TEST_ASSERT_EQUAL_UINT32(0u, step % 4u); }
  }
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
}

/* ---- 6. 250 ms Heartbeat WDT (including 32-bit tick wraparound) ---- */
void testHeartbeatWdtAndTickWraparound(void) {
  setpoint_t sp = makeHoverSetpoint();
  fakeTickMs = 0xFFFFFF80u; /* 128 ms before uint32_t wraparound */
  sendCmdStart(5u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 2000u, 1000u);
  drainTick(3u, &sp);

  /* Wrong seg_id heartbeat must NOT refresh WDT */
  fakeTickMs = 0xFFFFFF80u + 200u;
  sendCmdHeartbeat(6u, 1u);
  drainTick(5u, &sp);

  /* Exact +250 ms across wraparound -> still active */
  fakeTickMs = 0xFFFFFF80u + 250u;
  attitude_t rd = { 0 };
  (void)stepAndGetFlags(8u, &sp, NULL, NULL, &rd, NULL, false, false);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, rd.roll);

  /* Matching seg_id=5 refreshes WDT; +252 ms later trips Soft Abort */
  sendCmdHeartbeat(5u, 1u);
  drainTick(9u, &sp);
  fakeTickMs += 200u;
  (void)stepAndGetFlags(12u, &sp, NULL, NULL, NULL, NULL, false, false);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  fakeTickMs += 52u;
  rd.roll = 0.0f;
  const uint16_t flags = stepAndGetFlags(16u, &sp, NULL, NULL, &rd, NULL, false, false);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, rd.roll);
  TEST_ASSERT_TRUE((flags & SYSID_FLAG_SOFT_ABORTED) != 0u);
}

/* ---- 7. Tilt > 35 deg, NaN, Gyro > 300 x 16 ms, Saturation 100 ms & Final-Tick Sat ---- */
void testTiltGyroSaturationAndFinalTickSatOrder(void) {
  setpoint_t sp = makeHoverSetpoint();
  sensorData_t sensors;
  state_t state;
  memset(&sensors, 0, sizeof(sensors));
  memset(&state, 0, sizeof(state));

  /* Tilt 33.94 deg OK, 35.36 deg Soft Abort */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 2000u, 1000u);
  drainTick(1u, &sp);
  state.attitude.roll = 24.0f; state.attitude.pitch = 24.0f;
  (void)stepAndGetFlags(4u, &sp, &sensors, &state, NULL, NULL, false, false);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  state.attitude.roll = 25.0f; state.attitude.pitch = 25.0f;
  TEST_ASSERT_TRUE((stepAndGetFlags(8u, &sp, &sensors, &state, NULL, NULL, false, false) & SYSID_FLAG_SOFT_ABORTED) != 0u);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* NaN tilt Soft Abort + CMD_STREAM(0) clears latch */
  state.attitude.roll = NAN; state.attitude.pitch = 0.0f;
  sendCmdStart(2u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 400u, 200u);
  drainTick(9u, &sp);
  TEST_ASSERT_TRUE((stepAndGetFlags(12u, &sp, &sensors, &state, NULL, NULL, false, false) & SYSID_FLAG_SOFT_ABORTED) != 0u);
  sendCmdStream(0u, 0u, 0u);
  sendCmdStream(1u, SYSID_AXIS_ROLL, 0u);
  drainTick(13u, &sp);
  TEST_ASSERT_FALSE((stepAndGetFlags(16u, &sp, &sensors, NULL, NULL, NULL, false, false) & SYSID_FLAG_SOFT_ABORTED) != 0u);

  /* Gyro > 300 deg/s: 7 ticks reset cleanly on 8th clean tick, 8 consecutive ticks trip */
  state.attitude.roll = 0.0f;
  sendCmdStart(3u, SYSID_AXIS_PITCH, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 2000u, 1000u);
  drainTick(17u, &sp);
  sensors.gyro.y = -305.0f;
  for (uint32_t i = 0u; i < 7u; i++) {
    (void)stepAndGetFlags((stabilizerStep_t)(20u + 2u * i), &sp, &sensors, &state, NULL, NULL, false, false);
    TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  }
  sensors.gyro.y = 0.0f;
  (void)stepAndGetFlags(34u, &sp, &sensors, &state, NULL, NULL, false, false);
  sensors.gyro.z = 301.0f;
  for (uint32_t i = 0u; i < 7u; i++) {
    (void)stepAndGetFlags((stabilizerStep_t)(36u + 2u * i), &sp, &sensors, &state, NULL, NULL, false, false);
    TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  }
  (void)stepAndGetFlags(50u, &sp, &sensors, &state, NULL, NULL, false, false);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* Final-tick (100 ms = 50 ticks) sustained saturation MUST latch soft_aborted=1 (IR #2) */
  sensors.gyro.z = 0.0f;
  sendCmdLoadOneTone(1u, 0u, 100u, 0, 500u);
  sendCmdStart(4u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 1u, 1u, 0u, 1000u, 100u, 0u);
  drainTick(51u, &sp);
  for (uint32_t i = 0u; i < 49u; i++) {
    (void)stepAndGetFlags((stabilizerStep_t)(52u + 2u * i), &sp, &sensors, &state, NULL, NULL, false, true);
    TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  }
  /* 50th and final tick (step=150): must latch SOFT_ABORTED instead of silent normal finish */
  (void)stepAndGetFlags(150u, &sp, &sensors, &state, NULL, NULL, false, true);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  const uint16_t postFlags = stepAndGetFlags(152u, &sp, &sensors, &state, NULL, NULL, false, false);
  TEST_ASSERT_TRUE((postFlags & SYSID_FLAG_SOFT_ABORTED) != 0u);

  /* Zero-idle hitIdle detection (motorsAllowed && m <= 0 when idle == 0) */
  sendCmdStart(5u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 400u, 200u);
  drainTick(153u, &sp);
  const uint32_t idle0 = 0u;
  const uint16_t m[4] = { 1000u, 0u, 1200u, 1100u };
  const bool hitIdleZero = (true && (m[0] <= idle0 || m[1] <= idle0 || m[2] <= idle0 || m[3] <= idle0));
  TEST_ASSERT_TRUE(hitIdleZero);
  const uint16_t fZero = stepAndGetFlags(156u, &sp, &sensors, &state, NULL, NULL, false, hitIdleZero);
  TEST_ASSERT_TRUE((fZero & SYSID_FLAG_HIT_IDLE) != 0u);
}

/* ---- 8. WarningLevelOut & Non-PID controller switch (IR #3) ---- */
void testWarningLevelOutAndNonPidControllerGuard(void) {
  setpoint_t levelOut = makeHoverSetpoint();
  levelOut.mode.x = modeDisable; levelOut.mode.y = modeDisable;
  levelOut.mode.roll = modeAbs;  levelOut.mode.pitch = modeAbs;

  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 1000u, 500u);
  drainTick(1u, &levelOut);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  setpoint_t hover = makeHoverSetpoint();
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 1000u, 500u);
  drainTick(2u, &hover);
  TEST_ASSERT_TRUE((stepAndGetFlags(4u, &levelOut, NULL, NULL, NULL, NULL, false, false) & SYSID_FLAG_SOFT_ABORTED) != 0u);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* Non-PID controller switch stops active exciter, zeroes stale snapshot, and rejects CMD_START */
  sensorData_t sensors = { .gyro = { .x = 40.0f } };
  control_t ctrl = { .roll = 2500, .thrust = 30000.0f };
  sendCmdStart(2u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 2000u, 1000u, 500u);
  drainTick(7u, &hover);
  (void)stepAndGetFlags(8u, &hover, &sensors, NULL, NULL, &ctrl, false, false);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  fakeControllerType = ControllerTypeMellinger;
  const uint16_t flags = stepAndGetFlags(12u, &hover, &sensors, NULL, NULL, &ctrl, false, false);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_TRUE((flags & SYSID_FLAG_SOFT_ABORTED) != 0u);
  TEST_ASSERT_EQUAL_INT16(0, getI16Le(&capturedTxPkts[0].data[2]));  /* u_inj zeroed */
  TEST_ASSERT_EQUAL_INT16(0, getI16Le(&capturedTxPkts[0].data[4]));  /* rate_ref zeroed */
  TEST_ASSERT_EQUAL_INT16(0, getI16Le(&capturedTxPkts[0].data[6]));  /* rate_meas zeroed */
  TEST_ASSERT_EQUAL_INT16(0, getI16Le(&capturedTxPkts[0].data[8]));  /* cmd_torque zeroed */
  TEST_ASSERT_EQUAL_UINT16(0u, getU16Le(&capturedTxPkts[0].data[10])); /* thrust zeroed */

  sendCmdStart(3u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 1000u, 500u);
  drainTick(13u, &hover);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
}

/* ---- 9. seg_id dedup, reconnect loadedMask reset (IR #4), & disarm 40 ms lag race (IR #1) ---- */
void testSegIdDedupReconnectLoadedMaskAndDisarmRace(void) {
  setpoint_t sp = makeHoverSetpoint();
  drainTick(1u, &sp); /* latch connected & armed */

  sendCmdLoadOneTone(3u, 0u, 100u, 0, 500u);
  sendCmdLoadOneTone(3u, 1u, 200u, 0, 500u);
  sendCmdStart(0u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 40u, 20u); /* seg_id=0 invalid */
  sendCmdStart(9u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 3u, 2u, 0u, 1000u, 40u, 0u);
  drainTick(2u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  sendCmdStop();
  drainTick(3u, &sp);
  sendCmdStart(9u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 40u, 20u); /* duplicate seg_id */
  drainTick(4u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* Reconnect resets last_seg_id AND loadedMask -> reusing load_id=3 with partial packet rejected */
  fakeConnected = false; drainTick(5u, &sp);
  fakeConnected = true;  drainTick(6u, &sp);
  sendCmdLoadOneTone(3u, 0u, 150u, 0, 500u); /* only tone 0 reloaded; tone 1 must be cleared! */
  sendCmdStart(9u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 3u, 2u, 0u, 1000u, 40u, 0u);
  drainTick(7u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  sendCmdStart(9u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 3u, 1u, 0u, 1000u, 40u, 0u);
  drainTick(8u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  /* Disarm 40 ms lag window (isArmed=false while canFly & isFlying STILL true!):
     queued CMD_START must be discarded & active exciter must abort with 0 pulse */
  sendCmdStart(10u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 2000u, 40u, 20u);
  fakeIsArmed = false; /* canFly and isFlying remain true during 25 Hz supervisor lag */
  attitude_t rd = { 0 };
  (void)stepAndGetFlags(12u, &sp, NULL, NULL, &rd, NULL, false, false);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, rd.roll);

  /* Post-disarm bench CMD_STREAM still works cleanly while CMD_START remains rejected */
  sendCmdStream(1u, SYSID_AXIS_ROLL, 0u);
  sendCmdStart(11u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 2000u, 40u, 20u);
  drainTick(13u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  capturedTxCount = 0u;
  sysidBsyncOnStabilizerTick(16u, &sp, false, false);
  TEST_ASSERT_EQUAL_UINT32(1u, capturedTxCount);
}

/* ---- 10. Yaw Kd mute safety (ER P0-1) & pidYaw.kd restoration ---- */
void testYawKdMuteSafetyAndPidRestoration(void) {
  setpoint_t sp = makeHoverSetpoint();
  state_t state;
  memset(&state, 0, sizeof(state));

  /* Disarmed bench stream: telemetry flows, yaw_kd_muted stays false */
  fakeIsArmed = false;
  sendCmdStream(1u, SYSID_AXIS_YAW, 1u);
  drainTick(1u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncShouldMuteYawKd());
  TEST_ASSERT_FALSE((stepAndGetFlags(4u, &sp, NULL, NULL, NULL, NULL, false, false) & SYSID_FLAG_YAW_KD_MUTED) != 0u);

  /* Armed Yaw baseline stream -> muted */
  fakeIsArmed = true;
  TEST_ASSERT_TRUE(sysidBsyncShouldMuteYawKd());

#ifdef CONFIG_SYSID_BSYNC
  attitudeControllerInit(0.002f);
  pidYaw.kp = 6.0f; pidYaw.ki = 0.0f; pidYaw.kd = 0.35f; pidYaw.prevMeasured = 0.0f;
  float rR = 0.0f, pR = 0.0f, yMuted = 0.0f, yRestored = 0.0f;
  attitudeControllerCorrectAttitudePID(0.0f, 0.0f, 2.0f, 0.0f, 0.0f, 0.0f, &rR, &pR, &yMuted);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.35f, pidYaw.kd);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -12.0f, yMuted);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f, pidYaw.prevMeasured);

  /* ER P0-1a: FW Soft Abort during Yaw stream+exciter MUST clear muteYawKdStream & restore Kd damping! */
  sendCmdStart(1u, SYSID_AXIS_YAW, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 1u, 1000u, 1000u, 500u);
  drainTick(5u, &sp);
  state.attitude.roll = 40.0f; /* > 35 deg FW Soft Abort */
  const uint16_t abortFlags = stepAndGetFlags(8u, &sp, NULL, &state, NULL, NULL, false, false);
  TEST_ASSERT_TRUE((abortFlags & SYSID_FLAG_SOFT_ABORTED) != 0u);
  TEST_ASSERT_EQUAL_UINT32(1u, capturedTxCount); /* stream still running to report SOFT_ABORTED */
  TEST_ASSERT_FALSE(sysidBsyncShouldMuteYawKd()); /* stream mute cleared on FW Soft Abort! */
  attitudeControllerCorrectAttitudePID(0.0f, 0.0f, 4.0f, 0.0f, 0.0f, 0.0f, &rR, &pR, &yRestored);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.35f, pidYaw.kd);
  TEST_ASSERT_TRUE(yRestored < -24.5f); /* D-term damping active again */
#endif

  /* ER P0-1b: CMD_START(YAW, mute_yaw_kd=0) MUST clear pre-existing muteYawKdStream */
  sendCmdStream(1u, SYSID_AXIS_YAW, 1u);
  drainTick(9u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncShouldMuteYawKd());
  sendCmdStart(2u, SYSID_AXIS_YAW, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 40u, 20u);
  drainTick(11u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncShouldMuteYawKd());
  sendCmdStop();
  drainTick(12u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncShouldMuteYawKd());
}

/* ---- 11. Monotonic CMD_STOP / CMD_START sequence ordering (ER P1-1) & TX backpressure ---- */
void testMonotonicStopOrderingAndTxBackpressure(void) {
  setpoint_t sp = makeHoverSetpoint();

  /* TX < 32 slots drop & send failure drop accounting + INT16_MIN clamp */
  sendCmdStream(1u, SYSID_AXIS_PITCH, 0u);
  drainTick(1u, &sp);
  fakeFreeTxSlots = 31;
  (void)stepAndGetFlags(4u, &sp, NULL, NULL, NULL, NULL, false, false);
  TEST_ASSERT_EQUAL_UINT32(0u, capturedTxCount);
  TEST_ASSERT_EQUAL_UINT32(1u, sysidBsyncGetTxDropCountForTest());

  fakeFreeTxSlots = 32;
  fakeSendReturn = pdFALSE;
  (void)stepAndGetFlags(8u, &sp, NULL, NULL, NULL, NULL, false, false);
  TEST_ASSERT_EQUAL_UINT32(2u, sysidBsyncGetTxDropCountForTest());

  fakeSendReturn = pdTRUE;
  control_t ctrl = { .pitch = INT16_MIN, .thrust = -10.0f };
  const uint16_t f1 = stepAndGetFlags(12u, &sp, NULL, NULL, NULL, &ctrl, false, false);
  TEST_ASSERT_TRUE((f1 & SYSID_FLAG_TX_DROP_PREV) != 0u);
  TEST_ASSERT_EQUAL_INT16(32767, getI16Le(&capturedTxPkts[0].data[8]));
  TEST_ASSERT_EQUAL_UINT16(0u, getU16Le(&capturedTxPkts[0].data[10]));
  TEST_ASSERT_FALSE((stepAndGetFlags(16u, &sp, NULL, NULL, NULL, &ctrl, false, false) & SYSID_FLAG_TX_DROP_PREV) != 0u);

  /* [CMD_START, CMD_STOP]: older START skipped cleanly, does not even burn seg_id=10 */
  sendCmdStart(10u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 40u, 20u);
  sendCmdStop();
  drainTick(17u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* [CMD_STOP, CMD_START(10)]: stop applied first, newer START succeeds */
  sendCmdStop();
  sendCmdStart(10u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 400u, 200u);
  drainTick(19u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  /* While active: [CMD_STOP, CMD_LOAD_TONES, CMD_START(11)] -> stop runs BEFORE load & start! */
  sendCmdStop();
  sendCmdLoadOneTone(20u, 0u, 100u, 0, 500u);
  sendCmdStart(11u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 20u, 1u, 0u, 1000u, 400u, 0u);
  drainTick(21u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  /* Full 8-slot FIFO + CMD_STOP: STOP bypasses FIFO, 0-latency stop in stepAndInject, soft_aborted=0 */
  for (uint8_t i = 0u; i < 8u; i++) { sendCmdHeartbeat(11u, 1u); }
  sendCmdStop();
  attitude_t rd = { 0 };
  const uint16_t fStop = stepAndGetFlags(24u, &sp, NULL, NULL, &rd, NULL, false, false);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, rd.roll);
  TEST_ASSERT_FALSE((fStop & SYSID_FLAG_SOFT_ABORTED) != 0u);

  /* [CMD_START(12), CMD_STOP, CMD_START(13)] in one burst -> only seg 13 runs */
  sendCmdStart(12u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 400u, 200u);
  sendCmdStop();
  sendCmdStart(13u, SYSID_AXIS_PITCH, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 400u, 200u);
  drainTick(25u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_EQUAL_UINT16(SYSID_AXIS_PITCH, stepAndGetFlags(28u, &sp, NULL, NULL, NULL, NULL, false, false) & SYSID_FLAG_AXIS_MASK);
}
