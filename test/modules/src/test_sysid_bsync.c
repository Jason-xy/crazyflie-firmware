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
#include "FreeRTOS.h" // @NO_MODULE
#include "queue.h"    // @NO_MODULE
#include "crtp.h"     // @NO_MODULE
#include "attitude_controller.h" // @NO_MODULE
#include "pid.h"      // @NO_MODULE
#include "autoconf.h" // @NO_MODULE

extern PidObject pidYaw;

/* ---- Fake FreeRTOS tick & static queue ---- */
static uint32_t fakeTickMs;

typedef struct {
  uint8_t *storage;
  UBaseType_t capacity;
  UBaseType_t itemSize;
  UBaseType_t head;
  UBaseType_t tail;
  UBaseType_t count;
} FakeQueue;

static FakeQueue fakeQueue;

TickType_t xTaskGetTickCount(void)
{
  return (TickType_t)fakeTickMs;
}

QueueHandle_t xQueueGenericCreateStatic(const UBaseType_t uxQueueLength,
                                        const UBaseType_t uxItemSize,
                                        uint8_t *pucQueueStorage,
                                        StaticQueue_t *pxStaticQueue,
                                        const uint8_t ucQueueType)
{
  (void)pxStaticQueue;
  (void)ucQueueType;
  fakeQueue.storage = pucQueueStorage;
  fakeQueue.capacity = uxQueueLength;
  fakeQueue.itemSize = uxItemSize;
  fakeQueue.head = 0u;
  fakeQueue.tail = 0u;
  fakeQueue.count = 0u;
  return (QueueHandle_t)&fakeQueue;
}

BaseType_t xQueueGenericSend(QueueHandle_t xQueue,
                             const void *const pvItemToQueue,
                             TickType_t xTicksToWait,
                             const BaseType_t xCopyPosition)
{
  (void)xTicksToWait;
  (void)xCopyPosition;
  FakeQueue *q = (FakeQueue *)xQueue;
  if (q == NULL || q->count >= q->capacity) {
    return errQUEUE_FULL;
  }
  memcpy(q->storage + (q->tail * q->itemSize), pvItemToQueue, q->itemSize);
  q->tail = (q->tail + 1u) % q->capacity;
  q->count++;
  return pdTRUE;
}

BaseType_t xQueueReceive(QueueHandle_t xQueue,
                         void *const pvBuffer,
                         TickType_t xTicksToWait)
{
  (void)xTicksToWait;
  FakeQueue *q = (FakeQueue *)xQueue;
  if (q == NULL || q->count == 0u) {
    return pdFALSE;
  }
  memcpy(pvBuffer, q->storage + (q->head * q->itemSize), q->itemSize);
  q->head = (q->head + 1u) % q->capacity;
  q->count--;
  return pdTRUE;
}

/* ---- Fake firmware platform/supervisor/motors/CRTP hooks ---- */
static bool fakeConnected;
static int fakeFreeTxSlots;
static int fakeSendReturn;
static bool fakeCanFly;
static bool fakeIsFlying;
static bool fakeIsArmed;
static uint16_t fakeSupInfo;
static uint16_t fakeMotorRatios[4];
static uint16_t fakeMotorRpms[4];

static CRTPPacket capturedTxPkts[32];
static uint32_t capturedTxCount;

bool crtpIsConnected(void)
{
  return fakeConnected;
}

int crtpGetFreeTxQueuePackets(void)
{
  return fakeFreeTxSlots;
}

int platformserviceSendAppchannelPacket(CRTPPacket *p)
{
  if (fakeSendReturn != pdTRUE) {
    return fakeSendReturn;
  }
  p->port = CRTP_PORT_PLATFORM;
  p->channel = 0x02u;
  if (capturedTxCount < 32u) {
    capturedTxPkts[capturedTxCount] = *p;
  }
  capturedTxCount++;
  return pdTRUE;
}

bool supervisorCanFly(void)
{
  return fakeCanFly;
}

bool supervisorIsFlying(void)
{
  return fakeIsFlying;
}

bool supervisorIsArmed(void)
{
  return fakeIsArmed;
}

uint16_t supervisorGetInfoBitfield(void)
{
  return fakeSupInfo;
}

uint16_t motorsGetRatio(uint32_t id)
{
  return (id < 4u) ? fakeMotorRatios[id] : 0u;
}

#ifdef CONFIG_MOTORS_ESC_PROTOCOL_DSHOT_BIDIRECTIONAL
uint16_t motorsGetRPM(uint32_t id)
{
  return (id < 4u) ? fakeMotorRpms[id] : 0xFFFFu;
}
#endif

/* ---- Helpers ---- */
static void putU16Le(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void putI16Le(uint8_t *p, int16_t v)
{
  putU16Le(p, (uint16_t)v);
}

static uint16_t getU16Le(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int16_t getI16Le(const uint8_t *p)
{
  return (int16_t)getU16Le(p);
}

static setpoint_t makeHoverSetpoint(void)
{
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

static void sendCmdStream(uint8_t enable, uint8_t axis, uint8_t muteYawKd)
{
  const uint8_t pkt[5] = { SYSID_BSYNC_MAGIC, SYSID_CMD_STREAM, enable, axis, muteYawKd };
  sysidBsyncHandleUplink(pkt, sizeof(pkt));
}

static void sendCmdStop(void)
{
  const uint8_t pkt[2] = { SYSID_BSYNC_MAGIC, SYSID_CMD_STOP };
  sysidBsyncHandleUplink(pkt, sizeof(pkt));
}

static void sendCmdHeartbeat(uint8_t segId, uint8_t streamEn)
{
  const uint8_t pkt[4] = { SYSID_BSYNC_MAGIC, SYSID_CMD_HEARTBEAT, segId, streamEn };
  sysidBsyncHandleUplink(pkt, sizeof(pkt));
}

static void sendCmdLoadOneTone(uint8_t loadId, uint8_t idx, uint16_t freqChz, int16_t phaseMrad, uint16_t ampCdegs)
{
  uint8_t pkt[11];
  pkt[0] = SYSID_BSYNC_MAGIC;
  pkt[1] = SYSID_CMD_LOAD_TONES;
  pkt[2] = loadId;
  pkt[3] = idx;
  pkt[4] = 1u;
  putU16Le(&pkt[5], freqChz);
  putI16Le(&pkt[7], phaseMrad);
  putU16Le(&pkt[9], ampCdegs);
  sysidBsyncHandleUplink(pkt, sizeof(pkt));
}

static void sendCmdStart(uint8_t segId, uint8_t axis, uint8_t waveType, uint8_t loadId,
                         uint8_t numTones, uint8_t muteYawKd, uint16_t ampCdegs,
                         uint16_t durationMs, uint16_t rampOrPulseMs)
{
  uint8_t pkt[14];
  pkt[0] = SYSID_BSYNC_MAGIC;
  pkt[1] = SYSID_CMD_START;
  pkt[2] = segId;
  pkt[3] = axis;
  pkt[4] = waveType;
  pkt[5] = loadId;
  pkt[6] = numTones;
  pkt[7] = muteYawKd;
  putU16Le(&pkt[8], ampCdegs);
  putU16Le(&pkt[10], durationMs);
  putU16Le(&pkt[12], rampOrPulseMs);
  sysidBsyncHandleUplink(pkt, sizeof(pkt));
}

static void drainOneIdleTick(stabilizerStep_t step, const setpoint_t *sp)
{
  sysidBsyncOnStabilizerTick(step, sp, false, false);
}

void setUp(void)
{
  fakeTickMs = 1000u;
  fakeConnected = true;
  fakeFreeTxSlots = 100;
  fakeSendReturn = pdTRUE;
  fakeCanFly = true;
  fakeIsFlying = true;
  fakeIsArmed = true;
  fakeSupInfo = 0x041Bu; /* lower 8 bits = 0x1B */
  fakeMotorRatios[0] = 20000u;
  fakeMotorRatios[1] = 21000u;
  fakeMotorRatios[2] = 22000u;
  fakeMotorRatios[3] = 23000u;
  fakeMotorRpms[0] = 11000u;
  fakeMotorRpms[1] = 11500u;
  fakeMotorRpms[2] = 12000u;
  fakeMotorRpms[3] = 12500u;
  capturedTxCount = 0u;
  memset(capturedTxPkts, 0, sizeof(capturedTxPkts));

  sysidBsyncResetForTest();
  sysidBsyncInit();
}

void tearDown(void)
{
  // Empty
}

/* ---- 1. Frame size, byte packing, and FLU sign conventions ---- */
void testFrameSizeAndBytePackingFluSigns(void)
{
  TEST_ASSERT_EQUAL_UINT32(30u, (uint32_t)sizeof(sysid_bsync_frame_t));

  setpoint_t sp = makeHoverSetpoint();
  sensorData_t sensors;
  state_t state;
  control_t ctrl;
  memset(&sensors, 0, sizeof(sensors));
  memset(&state, 0, sizeof(state));
  memset(&ctrl, 0, sizeof(ctrl));

  sensors.gyro.x = 12.5f;   /* +FLU roll rate */
  sensors.gyro.y = -8.2f;   /* +FLU pitch rate */
  sensors.gyro.z = 25.0f;   /* +FLU yaw rate */
  ctrl.roll = 1234;
  ctrl.pitch = -2345;       /* FLU torque = -ctrl.pitch = +2345 */
  ctrl.yaw = -3456;         /* FLU torque = -ctrl.yaw = +3456 */
  ctrl.thrust = 32768.4f;

  /* Test Roll (axis 1): u_inj = +20 deg/s doublet */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 2000u, 40u, 20u);
  drainOneIdleTick(99u, &sp);

  attitude_t rateDes = { .roll = 5.0f, .pitch = 10.0f, .yaw = -3.0f };
  (void)sysidBsyncShouldMuteYawKd();
  sysidBsyncStepAndInject(100u, &sp, &sensors, &state, &rateDes);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 25.0f, rateDes.roll);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, rateDes.pitch);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -3.0f, rateDes.yaw);
  sysidBsyncCaptureControl(&ctrl);
  sysidBsyncOnStabilizerTick(100u, &sp, true, false);

  TEST_ASSERT_EQUAL_UINT32(1u, capturedTxCount);
  TEST_ASSERT_EQUAL_UINT8(30u, capturedTxPkts[0].size);
  TEST_ASSERT_EQUAL_UINT8(CRTP_PORT_PLATFORM, capturedTxPkts[0].port);
  TEST_ASSERT_EQUAL_UINT8(0x02u, capturedTxPkts[0].channel);
  const uint8_t *b = capturedTxPkts[0].data;
  TEST_ASSERT_EQUAL_UINT16(100u, getU16Le(&b[0]));
  TEST_ASSERT_EQUAL_INT16(1000, getI16Le(&b[2]));      /* +20.00 * 50 */
  TEST_ASSERT_EQUAL_INT16(1250, getI16Le(&b[4]));      /* +25.00 * 50 */
  TEST_ASSERT_EQUAL_INT16(625, getI16Le(&b[6]));       /* +12.50 * 50 */
  TEST_ASSERT_EQUAL_INT16(1234, getI16Le(&b[8]));      /* +ctrl.roll */
  TEST_ASSERT_EQUAL_UINT16(32768u, getU16Le(&b[10]));
  TEST_ASSERT_EQUAL_UINT16(20000u, getU16Le(&b[12]));
  TEST_ASSERT_EQUAL_UINT16(23000u, getU16Le(&b[18]));
#ifdef CONFIG_MOTORS_ESC_PROTOCOL_DSHOT_BIDIRECTIONAL
  TEST_ASSERT_EQUAL_UINT16(11000u, getU16Le(&b[20]));
  TEST_ASSERT_EQUAL_UINT16(12500u, getU16Le(&b[26]));
#else
  TEST_ASSERT_EQUAL_UINT16(0xFFFFu, getU16Le(&b[20]));
#endif
  const uint16_t flagsR = getU16Le(&b[28]);
  TEST_ASSERT_EQUAL_UINT16(SYSID_AXIS_ROLL, flagsR & SYSID_FLAG_AXIS_MASK);
  TEST_ASSERT_TRUE((flagsR & SYSID_FLAG_EXCITER_ACTIVE) != 0u);
  TEST_ASSERT_FALSE((flagsR & SYSID_FLAG_YAW_KD_MUTED) != 0u);
  TEST_ASSERT_TRUE((flagsR & SYSID_FLAG_IS_CAPPED) != 0u);
  TEST_ASSERT_FALSE((flagsR & SYSID_FLAG_HIT_IDLE) != 0u);
  TEST_ASSERT_EQUAL_UINT16(0x1Bu, (flagsR >> 8) & 0xFFu);

  /* Test Pitch (axis 2): FLU +20 deg/s must SUBTRACT from legacy rateDesired.pitch! */
  sendCmdStop();
  drainOneIdleTick(101u, &sp);
  sendCmdStart(2u, SYSID_AXIS_PITCH, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 2000u, 40u, 20u);
  drainOneIdleTick(103u, &sp);
  rateDes.roll = 5.0f;
  rateDes.pitch = 10.0f; /* legacy +10 => FLU -10 */
  rateDes.yaw = -3.0f;
  sysidBsyncStepAndInject(104u, &sp, &sensors, &state, &rateDes);
  /* Legacy pitch becomes 10 - 20 = -10 => FLU rate_ref = -(-10) = +10 deg/s */
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -10.0f, rateDes.pitch);
  sysidBsyncCaptureControl(&ctrl);
  sysidBsyncOnStabilizerTick(104u, &sp, false, true);

  const uint8_t *bp = capturedTxPkts[capturedTxCount - 1u].data;
  TEST_ASSERT_EQUAL_INT16(1000, getI16Le(&bp[2]));     /* u_inj FLU = +20 */
  TEST_ASSERT_EQUAL_INT16(500, getI16Le(&bp[4]));      /* rate_ref FLU = +10 */
  TEST_ASSERT_EQUAL_INT16(-410, getI16Le(&bp[6]));     /* rate_meas FLU = +gyro.y = -8.2 */
  TEST_ASSERT_EQUAL_INT16(2345, getI16Le(&bp[8]));     /* cmd_torque FLU = -ctrl.pitch */
  TEST_ASSERT_EQUAL_UINT16(SYSID_AXIS_PITCH, getU16Le(&bp[28]) & SYSID_FLAG_AXIS_MASK);
  TEST_ASSERT_TRUE((getU16Le(&bp[28]) & SYSID_FLAG_HIT_IDLE) != 0u);

  /* Test Yaw (axis 3): FLU +30 deg/s adds to rateDesired.yaw; cmd_torque = -ctrl.yaw */
  sendCmdStop();
  drainOneIdleTick(105u, &sp);
  sendCmdStart(3u, SYSID_AXIS_YAW, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 1u, 3000u, 40u, 20u);
  drainOneIdleTick(107u, &sp);
  rateDes.yaw = -3.0f;
  TEST_ASSERT_TRUE(sysidBsyncShouldMuteYawKd());
  sysidBsyncStepAndInject(108u, &sp, &sensors, &state, &rateDes);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 27.0f, rateDes.yaw);
  sysidBsyncCaptureControl(&ctrl);
  sysidBsyncOnStabilizerTick(108u, &sp, false, false);

  const uint8_t *by = capturedTxPkts[capturedTxCount - 1u].data;
  TEST_ASSERT_EQUAL_INT16(1500, getI16Le(&by[2]));     /* +30 * 50 */
  TEST_ASSERT_EQUAL_INT16(1350, getI16Le(&by[4]));     /* +27 * 50 */
  TEST_ASSERT_EQUAL_INT16(1250, getI16Le(&by[6]));     /* +25 * 50 */
  TEST_ASSERT_EQUAL_INT16(3456, getI16Le(&by[8]));     /* -ctrl.yaw */
  TEST_ASSERT_EQUAL_UINT16(SYSID_AXIS_YAW, getU16Le(&by[28]) & SYSID_FLAG_AXIS_MASK);
  TEST_ASSERT_TRUE((getU16Le(&by[28]) & SYSID_FLAG_YAW_KD_MUTED) != 0u);
}

/* ---- 2. CMD_LOAD_TONES validation and partial-load rejection ---- */
void testLoadTonesValidationAndPartialLoadRejection(void)
{
  setpoint_t sp = makeHoverSetpoint();

  /* Load tone 0 for load_id=7, missing tone 1 */
  sendCmdLoadOneTone(7u, 0u, 100u, 0, 500u);
  drainOneIdleTick(1u, &sp);

  /* Partial load: asking for 2 tones must be rejected */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 7u, 2u, 0u, 2000u, 1000u, 100u);
  drainOneIdleTick(2u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* Wrong load_id: rejected */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 8u, 1u, 0u, 2000u, 1000u, 100u);
  drainOneIdleTick(3u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* Invalid tones: freq=0, freq=5001, amp=10001, count=0, count=5, start+count>32, bad len */
  sendCmdLoadOneTone(7u, 1u, 0u, 0, 500u);
  sendCmdLoadOneTone(7u, 1u, 5001u, 0, 500u);
  sendCmdLoadOneTone(7u, 1u, 500u, 0, 10001u);
  {
    const uint8_t badCount0[5] = { SYSID_BSYNC_MAGIC, SYSID_CMD_LOAD_TONES, 7u, 1u, 0u };
    const uint8_t badCount5[5] = { SYSID_BSYNC_MAGIC, SYSID_CMD_LOAD_TONES, 7u, 1u, 5u };
    const uint8_t badOob[11] = { SYSID_BSYNC_MAGIC, SYSID_CMD_LOAD_TONES, 7u, 32u, 1u, 100u, 0u, 0u, 0u, 100u, 0u };
    const uint8_t badLen[10] = { SYSID_BSYNC_MAGIC, SYSID_CMD_LOAD_TONES, 7u, 1u, 1u, 100u, 0u, 0u, 0u, 100u };
    sysidBsyncHandleUplink(badCount0, sizeof(badCount0));
    sysidBsyncHandleUplink(badCount5, sizeof(badCount5));
    sysidBsyncHandleUplink(badOob, sizeof(badOob));
    sysidBsyncHandleUplink(badLen, sizeof(badLen));
  }
  drainOneIdleTick(4u, &sp);

  /* Tone 1 still must not be loaded */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 7u, 2u, 0u, 2000u, 1000u, 100u);
  drainOneIdleTick(5u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* Now load tone 1 cleanly -> start with 2 tones succeeds */
  sendCmdLoadOneTone(7u, 1u, 250u, 500, 500u);
  drainOneIdleTick(6u, &sp);
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 7u, 2u, 0u, 2000u, 1000u, 100u);
  drainOneIdleTick(7u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  /* Loading tones while exciter is active must be rejected (must not corrupt loadedLoadId) */
  sendCmdLoadOneTone(99u, 0u, 100u, 0, 500u);
  drainOneIdleTick(8u, &sp);
  sendCmdStop();
  drainOneIdleTick(9u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* load_id=7 still intact -> seg_id=2 starts cleanly */
  sendCmdStart(2u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 7u, 2u, 0u, 2000u, 1000u, 100u);
  drainOneIdleTick(10u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  sendCmdStop();
  drainOneIdleTick(11u, &sp);

  /* Test full 32-tone mask (no shift-by-32 UB) */
  for (uint8_t base = 0u; base < 32u; base = (uint8_t)(base + 4u)) {
    uint8_t pkt[29];
    pkt[0] = SYSID_BSYNC_MAGIC;
    pkt[1] = SYSID_CMD_LOAD_TONES;
    pkt[2] = 42u;
    pkt[3] = base;
    pkt[4] = 4u;
    for (uint8_t j = 0u; j < 4u; j++) {
      putU16Le(&pkt[5u + j * 6u], (uint16_t)(100u + (base + j) * 25u));
      putI16Le(&pkt[7u + j * 6u], (int16_t)((base + j) * 100));
      putU16Le(&pkt[9u + j * 6u], 100u);
    }
    sysidBsyncHandleUplink(pkt, sizeof(pkt));
    drainOneIdleTick((stabilizerStep_t)(20u + base), &sp);
  }
  sendCmdStart(3u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 42u, 32u, 0u, 5000u, 1000u, 100u);
  drainOneIdleTick(60u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
}

/* ---- 3. Coupled-form oscillator accuracy over 15.5 s (7,750 ticks) ---- */
void testCoupledFormOscillatorAccuracyOver15p5s(void)
{
  setpoint_t sp = makeHoverSetpoint();
  sensorData_t sensors;
  state_t state;
  memset(&sensors, 0, sizeof(sensors));
  memset(&state, 0, sizeof(state));

  /* 3 representative frequencies: 0.50 Hz, 3.25 Hz, 12.00 Hz; amp = 1.00 deg/s each */
  const uint16_t freqs[3] = { 50u, 325u, 1200u };
  const int16_t phases[3] = { 0, 1234, -2100 };
  const uint16_t amps[3] = { 100u, 100u, 100u }; /* 1.00 deg/s each */

  uint8_t pkt[5u + 3u * 6u];
  pkt[0] = SYSID_BSYNC_MAGIC;
  pkt[1] = SYSID_CMD_LOAD_TONES;
  pkt[2] = 11u;
  pkt[3] = 0u;
  pkt[4] = 3u;
  for (uint8_t k = 0u; k < 3u; k++) {
    putU16Le(&pkt[5u + k * 6u], freqs[k]);
    putI16Le(&pkt[7u + k * 6u], phases[k]);
    putU16Le(&pkt[9u + k * 6u], amps[k]);
  }
  sysidBsyncHandleUplink(pkt, sizeof(pkt));
  drainOneIdleTick(1u, &sp);

  /* 15,500 ms = 7,750 ticks @ 500 Hz, ramp = 0 ms so we directly inspect raw oscillator sum */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 11u, 3u, 0u, 8000u, 15500u, 0u);
  drainOneIdleTick(2u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  float maxAbsErr = 0.0f;
  const float twoPi = 6.28318530717958647692f;
  for (uint32_t t = 0u; t < 7750u; t++) {
    if ((t % 50u) == 0u) {
      sendCmdHeartbeat(1u, 1u);
      drainOneIdleTick((stabilizerStep_t)(4u + t * 2u - 1u), &sp);
    }
    attitude_t rateDes = { 0 };
    sysidBsyncStepAndInject((stabilizerStep_t)(4u + t * 2u), &sp, &sensors, &state, &rateDes);

    double ref = 0.0;
    for (uint8_t k = 0u; k < 3u; k++) {
      const float omega = (twoPi * (float)freqs[k]) / 50000.0f;
      const float phi = (float)phases[k] * 0.001f;
      ref += sin((double)phi + (double)omega * (double)t);
    }
    const float err = fabsf(rateDes.roll - (float)ref);
    if (err > maxAbsErr) {
      maxAbsErr = err;
    }
    fakeTickMs += 2u;
  }

  /* Combined error of 3 unit-amplitude tones must remain < 1e-4 over 15.5 s */
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, maxAbsErr);
  /* Segment completed cleanly with soft_aborted == 0 */
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  capturedTxCount = 0u;
  sysidBsyncOnStabilizerTick(15600u, &sp, false, false);
  TEST_ASSERT_EQUAL_UINT32(1u, capturedTxCount);
  TEST_ASSERT_FALSE((getU16Le(&capturedTxPkts[0].data[28]) & SYSID_FLAG_SOFT_ABORTED) != 0u);
}

/* ---- 4. Cosine fade boundaries and peak amplitude clamping ---- */
void testCosineFadeBoundariesAndAmplitudeCap(void)
{
  setpoint_t sp = makeHoverSetpoint();
  sensorData_t sensors;
  state_t state;
  memset(&sensors, 0, sizeof(sensors));
  memset(&state, 0, sizeof(state));

  /* Phase = pi/2 (1571 mrad), very low freq 0.01 Hz => sin ~= +1.0 throughout 20 ms (10 ticks) */
  sendCmdLoadOneTone(5u, 0u, 1u, 1571, 9500u); /* 95 deg/s > 80 deg/s Roll hard cap */
  drainOneIdleTick(1u, &sp);

  /* duration=20 ms (10 ticks), ramp=6 ms (3 ticks): fade-in [0,3), plateau [3,7), fade-out [7,10) */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_MULTISINE, 5u, 1u, 0u, 9500u, 20u, 6u);
  drainOneIdleTick(2u, &sp);

  float u[10];
  for (uint32_t t = 0u; t < 10u; t++) {
    attitude_t rd = { 0 };
    sysidBsyncStepAndInject((stabilizerStep_t)(4u + 2u * t), &sp, &sensors, &state, &rd);
    u[t] = rd.roll;
  }

  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, u[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 95.0f * 0.25f, u[1]);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 95.0f * 0.75f, u[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 80.0f, u[3]); /* hard-capped at 80 deg/s on Roll */
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 80.0f, u[6]);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 95.0f * 0.75f, u[7]);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 95.0f * 0.25f, u[8]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, u[9]);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* Yaw hard cap is 100 deg/s (requesting 150 deg/s clamps to 100 deg/s) */
  sendCmdStart(2u, SYSID_AXIS_YAW, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 15000u, 40u, 20u);
  drainOneIdleTick(30u, &sp);
  attitude_t rdYaw = { 0 };
  sysidBsyncStepAndInject(32u, &sp, &sensors, &state, &rdYaw);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.0f, rdYaw.yaw);
}

/* ---- 5. Doublet 4 ms edge alignment and validation ---- */
void testDoubletAlignmentAndValidation(void)
{
  setpoint_t sp = makeHoverSetpoint();
  sensorData_t sensors;
  state_t state;
  memset(&sensors, 0, sizeof(sensors));
  memset(&state, 0, sizeof(state));

  /* Reject non-4ms-multiple pulse, mismatched duration, non-zero num_tones */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 44u, 22u);
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 50u, 20u);
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 1u, 0u, 1000u, 40u, 20u);
  drainOneIdleTick(1u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* Accept DOUBLET_NEG: 20 ms pulse (10 ticks @ 500 Hz), 40 ms total */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_NEG, 0u, 0u, 0u, 1500u, 40u, 20u);
  drainOneIdleTick(1u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  /* First 500 Hz tick at step=2 (2 % 4 != 0) must wait with u_inj = 0 */
  attitude_t rd = { 0 };
  sysidBsyncStepAndInject(2u, &sp, &sensors, &state, &rd);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, rd.roll);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  /* Aligned start at step=4: 10 ticks of -15.0, then 10 ticks of +15.0 */
  for (uint32_t k = 0u; k < 20u; k++) {
    const stabilizerStep_t step = (stabilizerStep_t)(4u + 2u * k);
    rd.roll = 0.0f;
    sysidBsyncStepAndInject(step, &sp, &sensors, &state, &rd);
    const float expected = (k < 10u) ? -15.0f : 15.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, expected, rd.roll);
    if (k == 10u) {
      /* Sign flip lands on step % 4 == 0 */
      TEST_ASSERT_EQUAL_UINT32(0u, step % 4u);
    }
  }
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
}

/* ---- 6. 250 ms Heartbeat WDT Soft Abort ---- */
void testHeartbeatWdtSoftAbort(void)
{
  setpoint_t sp = makeHoverSetpoint();
  sensorData_t sensors;
  state_t state;
  memset(&sensors, 0, sizeof(sensors));
  memset(&state, 0, sizeof(state));

  sendCmdStart(5u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 2000u, 1000u);
  drainOneIdleTick(3u, &sp); /* lastHbTick = 1000 */
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  /* At +200 ms: wrong seg_id heartbeat must NOT refresh WDT */
  fakeTickMs = 1200u;
  sendCmdHeartbeat(6u, 1u);
  drainOneIdleTick(5u, &sp);

  /* At +250 ms (exact boundary): still active */
  fakeTickMs = 1250u;
  attitude_t rd = { 0 };
  sysidBsyncStepAndInject(8u, &sp, &sensors, &state, &rd);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, rd.roll);

  /* Refresh with matching seg_id=5 at 1250 ms -> still alive at 1450 ms */
  sendCmdHeartbeat(5u, 1u);
  drainOneIdleTick(9u, &sp);
  fakeTickMs = 1450u;
  rd.roll = 0.0f;
  sysidBsyncStepAndInject(12u, &sp, &sensors, &state, &rd);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  /* At 1502 ms (252 ms since last matching HB): WDT trips Soft Abort */
  fakeTickMs = 1502u;
  rd.roll = 0.0f;
  sysidBsyncStepAndInject(16u, &sp, &sensors, &state, &rd);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, rd.roll);

  capturedTxCount = 0u;
  sysidBsyncOnStabilizerTick(16u, &sp, false, false);
  TEST_ASSERT_EQUAL_UINT32(1u, capturedTxCount);
  const uint16_t flags = getU16Le(&capturedTxPkts[0].data[28]);
  TEST_ASSERT_TRUE((flags & SYSID_FLAG_SOFT_ABORTED) != 0u);
  TEST_ASSERT_FALSE((flags & SYSID_FLAG_EXCITER_ACTIVE) != 0u);
}

/* ---- 7. 35 deg tilt, 300 deg/s x 16 ms gyro, and 100 ms saturation Soft Aborts ---- */
void testTiltGyroAndSaturationSoftAborts(void)
{
  setpoint_t sp = makeHoverSetpoint();
  sensorData_t sensors;
  state_t state;
  memset(&sensors, 0, sizeof(sensors));
  memset(&state, 0, sizeof(state));

  /* 7a. Tilt > 35 deg */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 2000u, 1000u);
  drainOneIdleTick(1u, &sp);

  state.attitude.roll = 24.0f;
  state.attitude.pitch = 24.0f; /* hypot = 33.94 <= 35 -> OK */
  attitude_t rd = { 0 };
  sysidBsyncStepAndInject(4u, &sp, &sensors, &state, &rd);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  state.attitude.roll = 25.0f;
  state.attitude.pitch = 25.0f; /* hypot = 35.36 > 35 -> Soft Abort */
  rd.roll = 0.0f;
  sysidBsyncStepAndInject(6u, &sp, &sensors, &state, &rd);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, rd.roll);

  /* 7b. Gyro > 300 deg/s for 8 consecutive 500 Hz ticks (16 ms) */
  state.attitude.roll = 0.0f;
  state.attitude.pitch = 0.0f;
  sendCmdStart(2u, SYSID_AXIS_PITCH, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 2000u, 1000u);
  drainOneIdleTick(7u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  /* 7 consecutive high ticks, then 1 clean tick -> must NOT abort and must reset debounce */
  sensors.gyro.y = -305.0f;
  for (uint32_t i = 0u; i < 7u; i++) {
    sysidBsyncStepAndInject((stabilizerStep_t)(8u + 2u * i), &sp, &sensors, &state, &rd);
    TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  }
  sensors.gyro.y = 10.0f;
  sysidBsyncStepAndInject(22u, &sp, &sensors, &state, &rd);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  /* Now 8 consecutive high ticks -> trips on 8th tick */
  sensors.gyro.z = 301.0f;
  for (uint32_t i = 0u; i < 7u; i++) {
    sysidBsyncStepAndInject((stabilizerStep_t)(24u + 2u * i), &sp, &sensors, &state, &rd);
    TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  }
  rd.pitch = 0.0f;
  sysidBsyncStepAndInject(38u, &sp, &sensors, &state, &rd);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, rd.pitch);

  /* 7c. Sustained saturation (isCapped || hitIdle) for 50 consecutive 500 Hz ticks (100 ms) */
  sensors.gyro.z = 0.0f;
  sendCmdStart(3u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 2000u, 1000u);
  drainOneIdleTick(39u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  /* 49 saturated 500 Hz ticks, then 1 clean tick -> resets */
  for (uint32_t i = 0u; i < 49u; i++) {
    sysidBsyncOnStabilizerTick((stabilizerStep_t)(40u + 2u * i), &sp, (i % 2u) == 0u, (i % 2u) == 1u);
    TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  }
  sysidBsyncOnStabilizerTick(138u, &sp, false, false);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  /* 50 consecutive saturated 500 Hz ticks -> trips on 50th */
  for (uint32_t i = 0u; i < 49u; i++) {
    sysidBsyncOnStabilizerTick((stabilizerStep_t)(140u + 2u * i), &sp, false, true);
    TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  }
  capturedTxCount = 0u;
  sysidBsyncOnStabilizerTick(238u, &sp, true, false);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  sysidBsyncOnStabilizerTick(240u, &sp, false, false);
  TEST_ASSERT_TRUE((getU16Le(&capturedTxPkts[capturedTxCount - 1u].data[28]) & SYSID_FLAG_SOFT_ABORTED) != 0u);
}

/* ---- 8. WarningLevelOut rejection and live Soft Abort ---- */
void testWarningLevelOutRejectionAndSoftAbort(void)
{
  setpoint_t levelOut = makeHoverSetpoint();
  levelOut.mode.x = modeDisable;
  levelOut.mode.y = modeDisable;
  levelOut.mode.roll = modeAbs;
  levelOut.mode.pitch = modeAbs;

  /* CMD_START must be rejected during WarningLevelOut even though canFly & isFlying are true */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 1000u, 500u);
  drainOneIdleTick(1u, &levelOut);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* Start in valid hover, then enter WarningLevelOut -> immediate 0-latency Soft Abort */
  setpoint_t hover = makeHoverSetpoint();
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 1000u, 500u);
  drainOneIdleTick(2u, &hover);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  sensorData_t sensors;
  state_t state;
  attitude_t rd = { 0 };
  memset(&sensors, 0, sizeof(sensors));
  memset(&state, 0, sizeof(state));
  sysidBsyncStepAndInject(4u, &levelOut, &sensors, &state, &rd);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, rd.roll);

  capturedTxCount = 0u;
  sysidBsyncOnStabilizerTick(4u, &levelOut, false, false);
  TEST_ASSERT_TRUE((getU16Le(&capturedTxPkts[0].data[28]) & SYSID_FLAG_SOFT_ABORTED) != 0u);
}

/* ---- 9. seg_id deduplication and disconnect/disarm reset ---- */
void testSegIdDedupAndReconnectDisarmReset(void)
{
  setpoint_t sp = makeHoverSetpoint();

  /* Establish connected & armed baseline */
  drainOneIdleTick(1u, &sp);

  /* seg_id == 0 is invalid */
  sendCmdStart(0u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 40u, 20u);
  drainOneIdleTick(2u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* seg_id == 9 accepted */
  sendCmdStart(9u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 40u, 20u);
  drainOneIdleTick(3u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  sendCmdStop();
  drainOneIdleTick(4u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* Duplicate seg_id == 9 rejected */
  sendCmdStart(9u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 40u, 20u);
  drainOneIdleTick(5u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* Radio disconnect falling edge resets last_seg_id, streamEnabled, muteYawKdStream */
  fakeConnected = false;
  drainOneIdleTick(6u, &sp);
  fakeConnected = true;
  drainOneIdleTick(7u, &sp);

  /* After reconnect, seg_id == 9 is accepted again! */
  sendCmdStart(9u, SYSID_AXIS_YAW, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 1u, 1000u, 40u, 20u);
  drainOneIdleTick(8u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_TRUE(sysidBsyncShouldMuteYawKd());

  /* Disarm falling edge clears exciter, stream, mute, last_seg_id */
  fakeIsArmed = false;
  drainOneIdleTick(9u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_FALSE(sysidBsyncShouldMuteYawKd());

  /* Re-arm: seg_id == 9 accepted again */
  fakeIsArmed = true;
  drainOneIdleTick(10u, &sp);
  sendCmdStart(9u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 40u, 20u);
  drainOneIdleTick(11u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
}

/* ---- 10. yaw_kd_muted consistency, bench disarmed streaming, and pidYaw.kd restoration ---- */
void testYawKdMuteConsistencyAndPidRestoration(void)
{
  setpoint_t sp = makeHoverSetpoint();

  /* Disarmed bench streaming works, but yaw_kd_muted stays false while disarmed */
  fakeIsArmed = false;
  sendCmdStream(1u, SYSID_AXIS_YAW, 1u);
  drainOneIdleTick(1u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncShouldMuteYawKd());
  capturedTxCount = 0u;
  sysidBsyncOnStabilizerTick(4u, &sp, false, false);
  TEST_ASSERT_EQUAL_UINT32(1u, capturedTxCount);
  TEST_ASSERT_FALSE((getU16Le(&capturedTxPkts[0].data[28]) & SYSID_FLAG_YAW_KD_MUTED) != 0u);

  /* Once armed & connected on Yaw baseline stream -> yaw_kd_muted becomes true */
  fakeIsArmed = true;
  TEST_ASSERT_TRUE(sysidBsyncShouldMuteYawKd());

#ifdef CONFIG_SYSID_BSYNC
  /* Verify attitudeControllerCorrectAttitudePID locally zeroes pidYaw.kd and restores it */
  attitudeControllerInit(0.002f);
  pidYaw.kp = 6.0f;
  pidYaw.ki = 0.0f;
  pidYaw.kd = 0.35f;
  pidYaw.prevMeasured = 0.0f;

  float rRate = 0.0f, pRate = 0.0f, yRateMuted = 0.0f, yRateUnmuted = 0.0f;
  attitudeControllerCorrectAttitudePID(0.0f, 0.0f, 2.0f, 0.0f, 0.0f, 0.0f, &rRate, &pRate, &yRateMuted);
  /* pidYaw.kd MUST be restored to 0.35f immediately after pidUpdate */
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.35f, pidYaw.kd);
  /* With kd muted, outD == 0 so yawRateDesired == kp * (0 - 2) == -12 deg/s, and prevMeasured updated to 2.0 */
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -12.0f, yRateMuted);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f, pidYaw.prevMeasured);

  /* Disable mute -> pidYaw.kd contributes derivative term cleanly on next step */
  sendCmdStream(1u, SYSID_AXIS_YAW, 0u);
  drainOneIdleTick(5u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncShouldMuteYawKd());
  attitudeControllerCorrectAttitudePID(0.0f, 0.0f, 4.0f, 0.0f, 0.0f, 0.0f, &rRate, &pRate, &yRateUnmuted);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.35f, pidYaw.kd);
  /* With kd=0.35 active, derivative kick on +2 deg step makes yRateUnmuted strictly more negative than -24 */
  TEST_ASSERT_TRUE(yRateUnmuted < -24.5f);
#endif

  /* CMD_STREAM(0) stops stream and clears mute */
  sendCmdStream(0u, 0u, 0u);
  drainOneIdleTick(6u, &sp);
  capturedTxCount = 0u;
  sysidBsyncOnStabilizerTick(8u, &sp, false, false);
  TEST_ASSERT_EQUAL_UINT32(0u, capturedTxCount);
}

/* ---- 11. TX backpressure (>= 32 free slots) and CMD_STOP even when FIFO is full ---- */
void testTxBackpressureAndCmdStopOnFullFifo(void)
{
  setpoint_t sp = makeHoverSetpoint();
  sensorData_t sensors;
  state_t state;
  memset(&sensors, 0, sizeof(sensors));
  memset(&state, 0, sizeof(state));

  sendCmdStream(1u, SYSID_AXIS_ROLL, 0u);
  drainOneIdleTick(1u, &sp);

  /* < 32 free slots -> drop frame, increment txDropCnt, set tx_drop_prev on next sent frame */
  fakeFreeTxSlots = 31;
  capturedTxCount = 0u;
  sysidBsyncOnStabilizerTick(4u, &sp, false, false);
  TEST_ASSERT_EQUAL_UINT32(0u, capturedTxCount);
  TEST_ASSERT_EQUAL_UINT32(1u, sysidBsyncGetTxDropCountForTest());

  /* >= 32 free slots -> sends frame with TX_DROP_PREV=1, then clears it on following frame */
  fakeFreeTxSlots = 32;
  sysidBsyncOnStabilizerTick(8u, &sp, false, false);
  TEST_ASSERT_EQUAL_UINT32(1u, capturedTxCount);
  TEST_ASSERT_TRUE((getU16Le(&capturedTxPkts[0].data[28]) & SYSID_FLAG_TX_DROP_PREV) != 0u);

  sysidBsyncOnStabilizerTick(12u, &sp, false, false);
  TEST_ASSERT_EQUAL_UINT32(2u, capturedTxCount);
  TEST_ASSERT_FALSE((getU16Le(&capturedTxPkts[1].data[28]) & SYSID_FLAG_TX_DROP_PREV) != 0u);

  /* Start exciter, fill all 8 FIFO slots with heartbeats, THEN send CMD_STOP (overflows FIFO!) */
  sendCmdStart(1u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 2000u, 2000u, 1000u);
  drainOneIdleTick(13u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());

  for (uint8_t i = 0u; i < 8u; i++) {
    sendCmdHeartbeat(1u, 1u);
  }
  sendCmdStop(); /* FIFO full, but atomic sysidStopRequested + sysidStopOverflow MUST still stop! */

  attitude_t rd = { 0 };
  sysidBsyncStepAndInject(16u, &sp, &sensors, &state, &rd);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, rd.roll);

  /* Drain full FIFO + overflow latch -> stays stopped, soft_aborted stays 0, stream stays enabled */
  capturedTxCount = 0u;
  sysidBsyncOnStabilizerTick(16u, &sp, false, false);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_EQUAL_UINT32(1u, capturedTxCount);
  TEST_ASSERT_FALSE((getU16Le(&capturedTxPkts[0].data[28]) & SYSID_FLAG_SOFT_ABORTED) != 0u);
}

/* ---- 12. Send failure drop accounting, queue STOP/START ordering, NaN safety, INT16_MIN clamp ---- */
void testEdgeCasesSendFailStopOrderNanAndClamp(void)
{
  setpoint_t sp = makeHoverSetpoint();
  sensorData_t sensors;
  state_t state;
  control_t ctrl;
  memset(&sensors, 0, sizeof(sensors));
  memset(&state, 0, sizeof(state));
  memset(&ctrl, 0, sizeof(ctrl));

  /* Send failure (platformserviceSendAppchannelPacket returns pdFALSE) increments txDropCnt & sets tx_drop_prev */
  sendCmdStream(1u, SYSID_AXIS_PITCH, 0u);
  drainOneIdleTick(1u, &sp);
  fakeSendReturn = pdFALSE;
  capturedTxCount = 0u;
  sysidBsyncOnStabilizerTick(4u, &sp, false, false);
  TEST_ASSERT_EQUAL_UINT32(0u, capturedTxCount);
  TEST_ASSERT_EQUAL_UINT32(1u, sysidBsyncGetTxDropCountForTest());

  fakeSendReturn = pdTRUE;
  /* INT16_MIN negation clamp on pitch torque (-(-32768) -> +32767) & negative thrust clamp (-> 0) */
  attitude_t rd = { 0 };
  sysidBsyncStepAndInject(8u, &sp, &sensors, &state, &rd);
  ctrl.pitch = INT16_MIN;
  ctrl.thrust = -50.0f;
  sysidBsyncCaptureControl(&ctrl);
  sysidBsyncOnStabilizerTick(8u, &sp, false, false);
  TEST_ASSERT_EQUAL_UINT32(1u, capturedTxCount);
  TEST_ASSERT_EQUAL_INT16(32767, getI16Le(&capturedTxPkts[0].data[8]));
  TEST_ASSERT_EQUAL_UINT16(0u, getU16Le(&capturedTxPkts[0].data[10]));
  TEST_ASSERT_TRUE((getU16Le(&capturedTxPkts[0].data[28]) & SYSID_FLAG_TX_DROP_PREV) != 0u);

  /* [CMD_STOP, CMD_START] in same drain cycle -> STOP clears flag, START succeeds */
  sendCmdStop();
  sendCmdStart(10u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 40u, 20u);
  drainOneIdleTick(9u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  rd.roll = 0.0f;
  sysidBsyncStepAndInject(12u, &sp, &sensors, &state, &rd);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, rd.roll);

  /* [CMD_START, CMD_STOP] in same drain cycle -> STOP overrides START */
  sendCmdStop();
  drainOneIdleTick(13u, &sp);
  sendCmdStart(11u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 40u, 20u);
  sendCmdStop();
  drainOneIdleTick(14u, &sp);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());

  /* NaN tilt must trigger FW Soft Abort, and CMD_STREAM(0) clears soft_aborted latch */
  sendCmdStart(12u, SYSID_AXIS_ROLL, SYSID_WAVE_DOUBLET_POS, 0u, 0u, 0u, 1000u, 400u, 200u);
  drainOneIdleTick(15u, &sp);
  TEST_ASSERT_TRUE(sysidBsyncIsActiveForTest());
  state.attitude.roll = NAN;
  rd.roll = 0.0f;
  sysidBsyncStepAndInject(16u, &sp, &sensors, &state, &rd);
  TEST_ASSERT_FALSE(sysidBsyncIsActiveForTest());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, rd.roll);

  capturedTxCount = 0u;
  sysidBsyncOnStabilizerTick(16u, &sp, false, false);
  TEST_ASSERT_TRUE((getU16Le(&capturedTxPkts[0].data[28]) & SYSID_FLAG_SOFT_ABORTED) != 0u);

  sendCmdStream(0u, 0u, 0u);
  drainOneIdleTick(17u, &sp);
  sendCmdStream(1u, SYSID_AXIS_ROLL, 0u);
  drainOneIdleTick(18u, &sp);
  capturedTxCount = 0u;
  sysidBsyncOnStabilizerTick(20u, &sp, false, false);
  TEST_ASSERT_EQUAL_UINT32(1u, capturedTxCount);
  TEST_ASSERT_FALSE((getU16Le(&capturedTxPkts[0].data[28]) & SYSID_FLAG_SOFT_ABORTED) != 0u);
}
