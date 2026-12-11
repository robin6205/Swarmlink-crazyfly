"""Simulate one forward pitch flip from hover with a Crazyflie 2.1 rigid-body model."""

import argparse
from dataclasses import dataclass
import math

import numpy as np


# Antal et al., IEEE TCST (2024), doi:10.1109/TCST.2023.3297744, Table I and Sec. VI.
# The motor response and linear damping below are simulation assumptions.
MASS = 0.028
INERTIA = np.array([1.4e-5, 1.4e-5, 2.17e-5])
ARM = 0.046 / math.sqrt(2)
YAW_TORQUE_PER_NEWTON = 7.24e-10 / 2.88e-8
MAX_TOTAL_THRUST = 0.64
# Rotor center radius plus the propeller radius, rounded up for the clearance check.
AIRFRAME_RADIUS = 0.07
GRAVITY = 9.81
DT = 0.002
CLIMB_SECONDS = 0.24
FLIP_SECONDS = 0.68
RECOVERY_SECONDS = 2.0
UP = np.array([0.0, 0.0, 1.0])
FORWARD = np.array([1.0, 0.0, 0.0])
PITCH_AXIS = np.array([0.0, 1.0, 0.0])
MIXER = np.array([
    [1.0, 1.0, 1.0, 1.0],
    [ARM, ARM, -ARM, -ARM],
    [-ARM, ARM, ARM, -ARM],
    [YAW_TORQUE_PER_NEWTON, -YAW_TORQUE_PER_NEWTON,
     YAW_TORQUE_PER_NEWTON, -YAW_TORQUE_PER_NEWTON],
])
TORQUE_TO_MOTORS = np.linalg.inv(MIXER)[:, 1:]


@dataclass
class State:
    position: np.ndarray
    velocity: np.ndarray
    attitude: np.ndarray
    body_rate: np.ndarray
    motor_thrust: np.ndarray


@dataclass
class Result:
    min_height: float
    max_height: float
    peak_radius: float
    pitch_degrees: float
    position_error: float
    speed: float
    attitude_error_degrees: float
    body_rate_degrees: float

    def recovered(self):
        return (
            abs(self.pitch_degrees - 360.0) <= 10.0
            and self.position_error <= 0.05
            and self.speed <= 0.10
            and self.attitude_error_degrees <= 5.0
            and self.body_rate_degrees <= 15.0
        )


def rotation(axis, angle):
    """Return the body-to-world rotation increment around a unit axis."""
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * (skew @ skew)


def recovery_attitude(acceleration):
    body_z = acceleration / np.linalg.norm(acceleration)
    body_y = np.cross(body_z, FORWARD)
    body_y /= np.linalg.norm(body_y)
    body_x = np.cross(body_y, body_z)
    return np.column_stack((body_x, body_y, body_z))


def control(state, target, elapsed, hover_thrust):
    hover_mass = hover_thrust / GRAVITY
    rate = np.zeros(3)
    rate_derivative = np.zeros(3)
    if elapsed < CLIMB_SECONDS:
        attitude = np.eye(3)
        thrust = hover_mass * (GRAVITY + 3.25)
    elif elapsed < CLIMB_SECONDS + FLIP_SECONDS:
        progress = (elapsed - CLIMB_SECONDS) / FLIP_SECONDS
        fraction = progress**3 * (10 - 15 * progress + 6 * progress**2)
        fraction_derivative = 30 * progress**2 * (1 - progress)**2
        fraction_second = 60 * progress * (1 - progress) * (1 - 2 * progress)
        attitude = rotation(PITCH_AXIS, math.tau * fraction)
        rate = PITCH_AXIS * (math.tau * fraction_derivative / FLIP_SECONDS)
        rate_derivative = PITCH_AXIS * (math.tau * fraction_second / FLIP_SECONDS**2)
        # Collective thrust along the body z-axis cannot lift the vehicle while inverted.
        thrust = hover_mass * (GRAVITY + 4.0) * max(0.0, state.attitude[2, 2])
    else:
        acceleration = 6.0 * (target - state.position) - 4.5 * state.velocity + GRAVITY * UP
        acceleration[2] = max(2.0, acceleration[2])
        horizontal = np.linalg.norm(acceleration[:2])
        max_horizontal = acceleration[2] * math.tan(math.radians(30))
        if horizontal > max_horizontal:
            acceleration[:2] *= max_horizontal / horizontal
        attitude = recovery_attitude(acceleration)
        thrust = hover_mass * np.dot(acceleration, state.attitude[:, 2])

    # Attitude error on SO(3) stays continuous through the Euler pitch singularity.
    error_matrix = attitude.T @ state.attitude - state.attitude.T @ attitude
    error = 0.5 * np.array([error_matrix[2, 1], error_matrix[0, 2], error_matrix[1, 0]])
    desired_to_body = state.attitude.T @ attitude
    desired_rate = desired_to_body @ rate
    rate_error = desired_rate - state.body_rate
    feedforward = desired_to_body @ rate_derivative - np.cross(state.body_rate, desired_rate)
    angular_acceleration = feedforward - 500.0 * error + 35.0 * rate_error
    torque = INERTIA * angular_acceleration + np.cross(state.body_rate, INERTIA * state.body_rate)
    return thrust, torque


def motor_targets(thrust, torque, max_motor_thrust):
    # Preserve torque when feasible by adjusting the collective before clipping motors.
    differential = TORQUE_TO_MOTORS @ torque
    span = float(np.ptp(differential))
    if span > max_motor_thrust:
        differential *= max_motor_thrust / span
    collective = np.clip(thrust / 4, -min(differential), max_motor_thrust - max(differential))
    return np.clip(collective + differential, 0.0, max_motor_thrust)


def advance(state, targets, mass, motor_response):
    state.motor_thrust += motor_response * (targets - state.motor_thrust)
    wrench = MIXER @ state.motor_thrust
    acceleration = wrench[0] / mass * state.attitude[:, 2] - GRAVITY * UP - 0.12 * state.velocity
    angular_acceleration = (wrench[1:] - np.cross(state.body_rate, INERTIA * state.body_rate)) / INERTIA
    state.velocity += acceleration * DT
    state.position += state.velocity * DT
    state.body_rate += angular_acceleration * DT
    speed = np.linalg.norm(state.body_rate)
    if speed > 0.0:
        state.attitude = state.attitude @ rotation(state.body_rate / speed, speed * DT)


def simulate(height, mass=MASS, thrust_limit=MAX_TOTAL_THRUST, motor_lag=0.025):
    target = np.array([0.0, 0.0, height])
    max_motor_thrust = thrust_limit / 4
    # Use the thrust at simulated steady hover as the baseline for this vehicle mass.
    hover_thrust = min(mass * GRAVITY, thrust_limit)
    state = State(
        position=target.copy(),
        velocity=np.zeros(3),
        attitude=np.eye(3),
        body_rate=np.zeros(3),
        motor_thrust=np.full(4, hover_thrust / 4),
    )
    motor_response = -math.expm1(-DT / motor_lag)
    min_height = max_height = height
    peak_radius = pitch = 0.0

    steps = round((CLIMB_SECONDS + FLIP_SECONDS + RECOVERY_SECONDS) / DT)
    for step in range(steps):
        if state.position[2] <= AIRFRAME_RADIUS:
            break
        thrust, torque = control(state, target, step * DT, hover_thrust)
        advance(state, motor_targets(thrust, torque, max_motor_thrust), mass, motor_response)
        min_height = min(min_height, state.position[2])
        max_height = max(max_height, state.position[2])
        peak_radius = max(peak_radius, np.linalg.norm(state.position[:2]))
        pitch += state.body_rate[1] * DT

    return Result(
        min_height=min_height,
        max_height=max_height,
        peak_radius=peak_radius,
        pitch_degrees=math.degrees(pitch),
        position_error=np.linalg.norm(state.position - target),
        speed=np.linalg.norm(state.velocity),
        attitude_error_degrees=math.degrees(math.acos(np.clip((np.trace(state.attitude) - 1) / 2, -1, 1))),
        body_rate_degrees=math.degrees(np.linalg.norm(state.body_rate)),
    )


def positive_number(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise argparse.ArgumentTypeError('expected a positive, finite number')
    return number


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--height', type=positive_number, default=1.0, help='initial center height above the net, in meters'
    )
    parser.add_argument('--ceiling', type=positive_number, help='top of the tracked space, in meters above the net')
    parser.add_argument('--mass-g', type=positive_number, default=MASS * 1000, help='simulated mass, in grams')
    parser.add_argument('--thrust-scale', type=positive_number, default=1.0, help='scale the nominal motor thrust limit')
    parser.add_argument('--motor-lag-ms', type=positive_number, default=25.0, help='motor response time constant')
    args = parser.parse_args()
    if args.ceiling is not None and args.ceiling <= args.height:
        parser.error('--ceiling must be above --height')

    result = simulate(args.height, args.mass_g / 1000, MAX_TOTAL_THRUST * args.thrust_scale, args.motor_lag_ms / 1000)
    print(f'Simulated front flip: {result.pitch_degrees:.1f}° pitch rotation')
    print(f'Center height above net: {result.min_height:.3f}–{result.max_height:.3f} m')
    print(f'Peak horizontal travel of center: {result.peak_radius:.3f} m')
    print(f'Final hover error: {result.position_error:.3f} m, {result.speed:.3f} m/s, '
          f'{result.attitude_error_degrees:.1f}° attitude, {result.body_rate_degrees:.1f}°/s body rate')

    if result.min_height <= AIRFRAME_RADIUS:
        print('Failed: the airframe envelope reached the net plane.')
    elif args.ceiling is not None and result.max_height + AIRFRAME_RADIUS >= args.ceiling:
        print('Failed: exceeded the tracked height.')
    elif not result.recovered():
        print('Failed: the model did not complete the flip and recover to hover.')
    else:
        print('Recovered to hover in simulation.')
        return 0
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
