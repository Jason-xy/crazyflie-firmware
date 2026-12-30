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
 * sysid_bsync.h - Wireless 250 Hz B-Sync-RF SysID exciter and telemetry
 */

#ifndef __SYSID_BSYNC_H__
#define __SYSID_BSYNC_H__

#include <stdbool.h>
#include <stdint.h>

#include "stabilizer_types.h"

#define SYSID_BSYNC_MAGIC         0x53u

#define SYSID_CMD_STOP            0x00u
#define SYSID_CMD_STREAM          0x01u
#define SYSID_CMD_LOAD_TONES      0x02u
#define SYSID_CMD_START           0x03u
#define SYSID_CMD_HEARTBEAT       0x04u

#define SYSID_AXIS_NONE           0u
#define SYSID_AXIS_ROLL           1u
#define SYSID_AXIS_PITCH          2u
#define SYSID_AXIS_YAW            3u

#define SYSID_WAVE_MULTISINE      1u
#define SYSID_WAVE_DOUBLET_POS    2u
#define SYSID_WAVE_DOUBLET_NEG    3u

#define SYSID_MAX_TONES           32u
#define SYSID_MAX_TONES_PER_PKT   4u

/* Downlink B-Sync flags bitfield layout */
#define SYSID_FLAG_AXIS_MASK      0x0003u
#define SYSID_FLAG_EXCITER_ACTIVE (1u << 2)
#define SYSID_FLAG_YAW_KD_MUTED   (1u << 3)
#define SYSID_FLAG_IS_CAPPED      (1u << 4)
#define SYSID_FLAG_HIT_IDLE       (1u << 5)
#define SYSID_FLAG_TX_DROP_PREV   (1u << 6)
/*
 * Latched on any firmware-initiated safety/WDT Soft Abort (WDT > 250 ms,
 * hover gate loss, tilt > 35 deg, gyro > 300 deg/s for 16 ms, or motor
 * saturation for 100 ms). Cleared on next accepted CMD_START, CMD_STREAM(0),
 * disarm, or radio disconnect. Normal segment completion and host CMD_STOP
 * leave soft_aborted at 0 so the host can distinguish FW safety trips.
 */
#define SYSID_FLAG_SOFT_ABORTED   (1u << 7)
#define SYSID_FLAG_SUP_INFO_SHIFT 8u

typedef struct __attribute__((packed)) {
  uint16_t step16;
  int16_t  u_inj;
  int16_t  rate_ref;
  int16_t  rate_meas;
  int16_t  cmd_torque;
  uint16_t actuator_thrust;
  uint16_t m[4];
  uint16_t rpm[4];
  uint16_t flags;
} sysid_bsync_frame_t;

_Static_assert(sizeof(sysid_bsync_frame_t) == 30, "sysid_bsync_frame_t must be 30 bytes");

void sysidBsyncInit(void);
void sysidBsyncHandleUplink(const uint8_t *data, uint8_t size);
bool sysidBsyncShouldMuteYawKd(void);
void sysidBsyncStepAndInject(stabilizerStep_t stabilizerStep,
                             const setpoint_t *setpoint,
                             const sensorData_t *sensors,
                             const state_t *state,
                             attitude_t *rateDesired);
void sysidBsyncCaptureControl(const control_t *control);
void sysidBsyncOnStabilizerTick(stabilizerStep_t stabilizerStep,
                                const setpoint_t *setpoint,
                                bool isCapped,
                                bool hitIdle);

#ifdef UNIT_TEST_MODE
void sysidBsyncResetForTest(void);
uint32_t sysidBsyncGetTxDropCountForTest(void);
bool sysidBsyncIsActiveForTest(void);
#endif

#endif /* __SYSID_BSYNC_H__ */
