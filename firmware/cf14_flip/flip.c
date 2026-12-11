// SPDX-License-Identifier: GPL-3.0-or-later
#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "app.h"
#include "app_channel.h"
#include "autoconf.h"
#include "controller.h"
#include "controller_pid.h"
#include "crtp_supervisor.h"
#include "math3d.h"
#include "platform_defaults.h"
#include "power_distribution.h"
#include "supervisor.h"
#include "attitude_controller.h"
#include "position_controller.h"

// Coordinates are in Vicon meters. Requests and replies use little-endian CRTP payloads.
enum { HELLO = 1, START = 2, POLL = 3 };
enum { UNKNOWN, READY, QUEUED, ACTIVE, COMPLETE, REFUSED, ABORTED, CONTROLLER_INACTIVE };
static const uint8_t magic[4] = {'C', 'F', 'F', 2};
enum { HEADER_SIZE = 9 };

typedef struct {
  float mass;
  float netZ;
  float ceilingZ;
} Limits;

static struct {
  uint32_t id;
  uint8_t status;
  TickType_t heartbeat;
  Limits limits;
} link;

static const struct vec inertia = {.x = 1.4e-5f, .y = 1.4e-5f, .z = 2.17e-5f};
static const float gravity = 9.81f;
static const float bodyRadius = 0.07f;
static const float climbSeconds = 0.24f;
static const float flipSeconds = 0.68f;
static const float recoverySeconds = 2.5f;

static struct {
  bool active;
  uint32_t startStep;
  struct vec hoverTarget;
  struct mat33 heading;
  Limits limits;
  float pitch;
} flight;

void appMain(void) {
  uint8_t packet[APPCHANNEL_MTU];
  while (true) {
    const size_t size = appchannelReceiveDataPacket(packet, sizeof(packet), APPCHANNEL_WAIT_FOREVER);
    if (size < HEADER_SIZE || memcmp(packet, magic, sizeof(magic)) != 0) {
      continue;
    }
    uint32_t id;
    memcpy(&id, &packet[5], sizeof(id));
    const uint8_t command = packet[4];
    uint8_t status = UNKNOWN;
    if (command == HELLO && size == HEADER_SIZE) {
      status = controllerGetType() == ControllerTypeOot ? READY : CONTROLLER_INACTIVE;
    } else if (command == START && size == HEADER_SIZE + sizeof(Limits) && id != 0) {
      taskENTER_CRITICAL();
      if (id != link.id && link.status != QUEUED && link.status != ACTIVE) {
        memcpy(&link.limits, &packet[HEADER_SIZE], sizeof(link.limits));
        link.id = id;
        link.heartbeat = xTaskGetTickCount();
        link.status = QUEUED;
      }
      status = id == link.id ? link.status : REFUSED;
      taskEXIT_CRITICAL();
    } else if (command == POLL && size == HEADER_SIZE) {
      taskENTER_CRITICAL();
      if (id == link.id) {
        link.heartbeat = xTaskGetTickCount();
        status = link.status;
      }
      taskEXIT_CRITICAL();
    } else {
      continue;
    }
    packet[4] = status;
    appchannelSendDataPacket(packet, HEADER_SIZE);
  }
}

void controllerOutOfTreeInit(void) {
  flight.active = false;
  taskENTER_CRITICAL();
  link.status = UNKNOWN;
  taskEXIT_CRITICAL();
  controllerPidInit();
}

bool controllerOutOfTreeTest(void) {
  return controllerPidTest();
}

static void finish(uint8_t status) {
  flight.active = false;
  taskENTER_CRITICAL();
  link.status = status;
  taskEXIT_CRITICAL();
}

static bool canStart(const Limits *limits, struct vec position, struct vec velocity,
                     struct vec rate, struct mat33 attitude, const setpoint_t *setpoint) {
  return supervisorIsFlying() && supervisorAreMotorsAllowedToRun()
      && isfinite(limits->mass) && limits->mass > 0.0f
      && 1.4f * limits->mass * gravity < powerDistributionGetMaxThrust()
      && isfinite(limits->netZ) && position.z - limits->netZ >= 0.50f
      && isfinite(limits->ceilingZ) && limits->ceilingZ - position.z >= 0.50f
      && setpoint->mode.x == modeAbs && setpoint->mode.y == modeAbs && setpoint->mode.z == modeAbs
      && vdist(position, mkvec(setpoint->position.x, setpoint->position.y, setpoint->position.z)) < 0.07f
      && vmag(velocity) < 0.12f && vmag(rate) < radians(15.0f) && attitude.m[2][2] > 0.99f;
}

static void outputMotors(control_t *control, float thrust, struct vec torque) {
  const float arm = ARM_LENGTH * 0.707106781f;
  const float roll = torque.x / (4.0f * arm);
  const float pitch = torque.y / (4.0f * arm);
  const float yaw = torque.z / (4.0f * THRUST2TORQUE);
  const float maximum = powerDistributionGetMaxThrust() / 4.0f;
  const float diff[4] = {-roll - pitch - yaw, -roll + pitch + yaw,
                          roll + pitch - yaw,  roll - pitch + yaw};
  float low = diff[0];
  float high = diff[0];
  for (int i = 1; i < 4; i++) {
    low = fminf(low, diff[i]);
    high = fmaxf(high, diff[i]);
  }
  const float scale = high - low > maximum ? maximum / (high - low) : 1.0f;
  const float collective = fminf(maximum - high * scale, fmaxf(-low * scale, thrust / 4.0f));
  control->controlMode = controlModeForce;
  for (int i = 0; i < 4; i++) {
    control->normalizedForces[i] = (collective + scale * diff[i]) / maximum;
  }
}

static void maneuver(control_t *control, float elapsed, struct vec position,
                     struct vec velocity, struct mat33 attitude, struct vec rate) {
  const struct vec up = mkvec(0.0f, 0.0f, 1.0f);
  struct mat33 desired = flight.heading;
  struct vec angularRate = vzero();
  struct vec angularAcceleration = vzero();
  float thrust;
  if (elapsed < climbSeconds) {
    thrust = flight.limits.mass * (gravity + 3.25f);
  } else if (elapsed < climbSeconds + flipSeconds) {
    const float s = (elapsed - climbSeconds) / flipSeconds;
    const float turn = 2.0f * (float)M_PI;
    const float angle = turn * s * s * s * (10.0f - 15.0f * s + 6.0f * s * s);
    desired = mmul(flight.heading, mroty(angle));
    angularRate.y = turn * 30.0f * s * s * (1.0f - s) * (1.0f - s) / flipSeconds;
    angularAcceleration.y = turn * 60.0f * s * (1.0f - s) * (1.0f - 2.0f * s) / (flipSeconds * flipSeconds);
    thrust = flight.limits.mass * (gravity + 4.0f) * fmaxf(0.0f, attitude.m[2][2]);
  } else {
    struct vec accel = vadd3(vscl(6.0f, vsub(flight.hoverTarget, position)),
                            vscl(-4.5f, velocity), vscl(gravity, up));
    accel.z = fmaxf(2.0f, accel.z);
    const struct vec horizontal = vclampnorm(mkvec(accel.x, accel.y, 0.0f), accel.z * 0.57735027f);
    accel.x = horizontal.x;
    accel.y = horizontal.y;
    const struct vec z = vnormalize(accel);
    const struct vec y = vnormalize(vcross(z, mcolumn(flight.heading, 0)));
    desired = mcolumns(vcross(y, z), y, z);
    thrust = flight.limits.mass * vdot(accel, mcolumn(attitude, 2));
  }

  // Same geometric attitude error and feedforward terms as cf14_flip_sim.py.
  const struct mat33 transform = mmul(mtranspose(attitude), desired);
  const struct vec error = vscl(0.5f, mkvec(transform.m[1][2] - transform.m[2][1],
                                          transform.m[2][0] - transform.m[0][2],
                                          transform.m[0][1] - transform.m[1][0]));
  const struct vec desiredRate = mvmul(transform, angularRate);
  const struct vec feedforward = vsub(mvmul(transform, angularAcceleration), vcross(rate, desiredRate));
  const struct vec alpha = vadd3(feedforward, vscl(-500.0f, error), vscl(35.0f, vsub(desiredRate, rate)));
  const struct vec torque = vadd(veltmul(inertia, alpha), vcross(rate, veltmul(inertia, rate)));
  outputMotors(control, thrust, torque);
}

void controllerOutOfTree(control_t *control, const setpoint_t *setpoint, const sensorData_t *sensors,
                         const state_t *state, const stabilizerStep_t step) {
  const struct vec position = mkvec(state->position.x, state->position.y, state->position.z);
  const struct vec velocity = mkvec(state->velocity.x, state->velocity.y, state->velocity.z);
  const struct vec rate = mkvec(radians(sensors->gyro.x), radians(sensors->gyro.y), radians(sensors->gyro.z));
  const quaternion_t q = state->attitudeQuaternion;
  const struct quat rotation = mkquat(q.x, q.y, q.z, q.w);
  const struct mat33 attitude = quat2rotmat(rotation);
  taskENTER_CRITICAL();
  const uint8_t status = link.status;
  const TickType_t age = xTaskGetTickCount() - link.heartbeat;
  if (status == QUEUED) {
    flight.limits = link.limits;
  }
  taskEXIT_CRITICAL();

  if (crtpSupervisorIsEmergencyStopRequested()) {
    if (flight.active || status == QUEUED) {
      finish(ABORTED);
    }
    *control = (control_t){.controlMode = controlModeForce};
    return;
  }

  if (status == QUEUED) {
    if (age > M2T(120) || !canStart(&flight.limits, position, velocity, rate, attitude, setpoint)) {
      finish(REFUSED);
    } else {
      flight.active = true;
      flight.startStep = step;
      flight.hoverTarget = mkvec(setpoint->position.x, setpoint->position.y, setpoint->position.z);
      flight.heading = mrotz(atan2f(attitude.m[1][0], attitude.m[0][0]));
      flight.pitch = 0.0f;
      taskENTER_CRITICAL();
      link.status = ACTIVE;
      taskEXIT_CRITICAL();
    }
  }
  if (!flight.active) {
    controllerPid(control, setpoint, sensors, state, step);
    return;
  }

  const float elapsed = (float)(step - flight.startStep) / RATE_MAIN_LOOP;
  if (!supervisorAreMotorsAllowedToRun()
      || age > M2T(250) || !isfinite(vmag2(rate)) || !isfinite(vmag2(velocity)) || !isfinite(vmag2(position))
      || !isfinite(attitude.m[2][2]) || fabsf(qdot(rotation, rotation) - 1.0f) > 0.1f
      || !(position.z - bodyRadius > flight.limits.netZ && position.z + bodyRadius < flight.limits.ceilingZ)
      || elapsed > climbSeconds + flipSeconds + recoverySeconds) {
    crtpSupervisorSetEmergencyStop();
    *control = (control_t){.controlMode = controlModeForce};
    finish(ABORTED);
    return;
  }

  flight.pitch += rate.y / RATE_MAIN_LOOP;
  if (elapsed > climbSeconds + flipSeconds && fabsf(flight.pitch - 2.0f * (float)M_PI) < radians(20.0f)
      && attitude.m[2][2] > 0.99f && vmag(rate) < radians(15.0f)
      && vmag(velocity) < 0.12f && vdist(position, flight.hoverTarget) < 0.08f) {
    positionControllerResetAllPID(position.x, position.y, position.z);
    positionControllerResetAllfilters();
    attitudeControllerResetAllPID(state->attitude.roll, state->attitude.pitch, state->attitude.yaw);
    finish(COMPLETE);
    controllerPid(control, setpoint, sensors, state, step);
    return;
  }
  maneuver(control, elapsed, position, velocity, attitude, rate);
}
