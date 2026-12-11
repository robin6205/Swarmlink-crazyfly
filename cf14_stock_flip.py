"""Experimental offboard front flip using the stock Crazyflie PID and cflib."""

from collections import deque
from dataclasses import dataclass, field
from itertools import combinations
import math
from threading import Lock
import time
from typing import Callable

import numpy as np
from cflib.crazyflie.log import LogConfig
from cflib.utils.encoding import decompress_quaternion

from cf14_flip_sim import GRAVITY, PITCH_AXIS, UP, rotation


CONTROL_PERIOD = 0.01
CALIBRATION_TIME = 0.15
CALIBRATION_COMMAND = 1.23
CLIMB_TIME = 0.25
TURN_TIME = 0.72
HANDOFF_TIME = 0.15
RECOVERY_TIMEOUT = 2.7
RETURN_TIME = 1.5
MIN_FLIP_HEIGHT = 0.98
FLIP_PREP_HEIGHT = 1.03
MIN_PAIR_SEPARATION = 0.58
PAIR_ABORT_SEPARATION = 0.50
PAIR_HEADING_TOLERANCE = math.radians(8)
MAX_FLIP_POSE_AGE = 0.25
POST_FLIP_TRACKING_GRACE = 0.75
MIN_THRUST = 10001
MAX_THRUST = 60000


class EmergencyStop(Exception):
    pass


@dataclass
class FlipTarget:
    controller: 'StockFlip'
    vicon_position: Callable[[float], tuple[float, float, float]]
    ground_z: float
    target: np.ndarray
    name: str = 'CF14'
    heading_offset: Callable[[], float | None] | None = None


@dataclass
class FlipAttempt:
    plan: FlipTarget
    heading: np.ndarray
    hover: float
    ceiling: float
    pitch: float = 0.0
    last_pitch: float = 0.0
    exponent: float | None = None
    climb_samples: list = field(default_factory=list)
    return_position: np.ndarray | None = field(default=None, init=False)
    return_at: float | None = field(default=None, init=False)

    def sample(self, position=None, position_age=0.0):
        stamp, thrust, command_thrust, velocity, rates, attitude = self.plan.controller.sample()
        position = np.array(self.plan.vicon_position(0.12) if position is None else position, dtype=float)
        position += velocity * position_age
        if not self.plan.ground_z + 0.20 < position[2] < self.ceiling:
            raise RuntimeError('Stock flip crossed its launch-relative altitude limits.')
        if self.return_at is None:
            relative = self.heading.T @ attitude
            pitch = math.atan2(-relative[2, 0], relative[0, 0])
            self.pitch += math.remainder(pitch - self.last_pitch, math.tau)
            self.last_pitch = pitch
        return stamp, thrust, command_thrust, velocity, rates, attitude, position

    def calibrate(self, sample, elapsed, start):
        stamp, thrust, command_thrust, velocity, *_ = sample
        if thrust < MIN_THRUST - 500 or (command_thrust is not None and command_thrust < MIN_THRUST - 500):
            raise RuntimeError('Crazyflie did not sustain stock manual thrust.')
        if self.exponent is not None:
            return
        sample_elapsed = stamp - start - HANDOFF_TIME
        if 0.055 <= sample_elapsed <= CALIBRATION_TIME and (
            not self.climb_samples or stamp > self.climb_samples[-1][0]
        ):
            self.climb_samples.append((stamp, velocity[2]))
        if elapsed >= CALIBRATION_TIME:
            if command_thrust is None and abs(thrust - self.hover * CALIBRATION_COMMAND) > 0.08 * self.hover:
                raise RuntimeError('Reported thrust did not follow the upright calibration command.')
            self.exponent = thrust_exponent(self.climb_samples)

    def send(self, sample, elapsed, now):
        stamp, _, _, velocity, rates, attitude, position = sample
        if elapsed < 0.0:
            self.plan.controller.cf.commander.send_setpoint(0.0, 0.0, 0.0, round(self.hover))
            return
        speed = np.linalg.norm(rates)
        if speed > 0.0:
            attitude = attitude @ rotation(rates / speed, speed * min(now - stamp + 0.008, 0.035))
        rate, thrust = flip_setpoint(elapsed, position, velocity, attitude, self.heading,
                                    self.return_position, self.hover, self.exponent)
        roll, pitch, _ = np.degrees(rate)
        self.plan.controller.cf.commander.send_setpoint(float(roll), float(pitch), 0.0, thrust)

    def hold(self, target, *, current_position=None, duration=1.0):
        yaw = math.atan2(self.heading[1, 0], self.heading[0, 0])
        self.plan.controller.hold_position(target, yaw, current_position=current_position, duration=duration)


def attitude_matrix(quaternion):
    x, y, z, w = quaternion
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def thrust_exponent(samples):
    """Estimate the local raw-command exponent from the initial upright climb."""
    if len(samples) < 2:
        raise RuntimeError('Too few climb samples to verify the stock thrust response.')
    (t0, vz0), (t1, vz1) = samples[0], samples[-1]
    if t1 - t0 < 0.055:
        raise RuntimeError('Climb telemetry arrived too slowly to verify the stock thrust response.')
    # The observed acceleration still includes motor and radio response at the start of the window.
    acceleration = (vz1 - vz0) / (t1 - t0) / 0.86
    ratio = 1.0 + acceleration / GRAVITY
    if not 1.10 <= ratio <= 1.85:
        raise RuntimeError('Unexpected thrust response during the upright climb.')
    return math.log(ratio) / math.log(CALIBRATION_COMMAND)


def flip_setpoint(elapsed, position, velocity, attitude, heading, target, hover_thrust, exponent):
    """Return body rates in radians/s and legacy thrust units for the stock PID."""
    desired = heading
    rate = np.zeros(3)
    if elapsed < CLIMB_TIME:
        thrust_ratio = float(np.clip(1.23 + 0.45 * (0.95 - velocity[2]), 0.95, 1.55))
    elif elapsed < CLIMB_TIME + TURN_TIME:
        progress = (elapsed - CLIMB_TIME) / TURN_TIME
        fraction = progress**3 * (10 - 15 * progress + 6 * progress**2)
        slope = 30 * progress**2 * (1 - progress)**2
        curvature = 60 * progress * (1 - progress) * (1 - 2 * progress)
        desired = heading @ rotation(PITCH_AXIS, math.tau * fraction)
        rate = PITCH_AXIS * math.tau * (slope / TURN_TIME + 0.018 * curvature / TURN_TIME**2)
        alignment = max(0.0, attitude[2, 2])
        braking = np.clip(0.30 * (-0.5 - velocity[2]), 0.0, 0.55) * alignment**2
        thrust_ratio = (1.49 * alignment)**0.75 + braking
    else:
        acceleration = 6.0 * (target - position) - 4.5 * velocity + GRAVITY * UP
        acceleration[2] = max(2.0, acceleration[2])
        horizontal = np.linalg.norm(acceleration[:2])
        max_horizontal = 0.58 * acceleration[2]
        if horizontal > max_horizontal:
            acceleration[:2] *= max_horizontal / horizontal
        z = acceleration / np.linalg.norm(acceleration)
        y = np.cross(z, heading[:, 0])
        y /= np.linalg.norm(y)
        desired = np.column_stack((np.cross(y, z), y, z))
        thrust_ratio = max(0.0, float(acceleration @ attitude[:, 2]) / GRAVITY)

    transform = attitude.T @ desired
    skew = transform - transform.T
    error = 0.5 * np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
    rates = transform @ rate + 11.0 * error
    # Yaw rate stabilization stays onboard. Near inversion the Euler yaw angle is ambiguous.
    rates = np.clip(rates, np.radians([-330, -1150, 0]), np.radians([330, 1150, 0]))
    if elapsed < CALIBRATION_TIME:
        thrust = round(hover_thrust * CALIBRATION_COMMAND)
    else:
        if velocity[2] > 0.0:
            height_headroom = target[2] + 0.25 - position[2] - 0.14 * velocity[2]
            thrust_ratio = min(thrust_ratio, max(0.30, 0.93 + 3.4 * height_headroom))
        thrust = round(hover_thrust * thrust_ratio**(1.0 / exponent))
    return rates, min(MAX_THRUST, max(MIN_THRUST, thrust))


class StockFlip:
    MODE = {f'flightmode.{name}': '0' for name in (
        'stabModeRoll', 'stabModePitch', 'stabModeYaw', 'althold', 'poshold', 'posSet',
    )}
    YAW = tuple(f'pid_attitude.yaw_{gain}' for gain in ('kp', 'ki', 'kd'))
    VELOCITY = tuple(f'stateEstimate.v{axis}' for axis in 'xyz')
    RATES = tuple(f'gyro.{axis}' for axis in 'xyz')
    QUATERNION = 'stateEstimateZ.quat'
    THRUST = 'stabilizer.thrust'
    COMMAND_THRUST = 'ctrltarget.thrust'

    def __init__(self, scf, read_keys, cut_motors):
        self.scf = scf
        self.cf = scf.cf
        self.read_keys = read_keys
        self.cut_motors = cut_motors
        self.log = None
        self.original = {}
        self.samples = deque(maxlen=64)
        self.lock = Lock()

    def __enter__(self):
        param = self.cf.param
        mode = {**self.MODE, 'flightmode.yawMode': '2'}
        yaw = list(self.YAW)
        if param.toc.get_element_by_complete_name('pid_attitude.yaw_kff') is not None:
            yaw.append('pid_attitude.yaw_kff')
        try:
            self.original = {name: param.get_value(name, timeout=3) for name in (*mode, *yaw)}
            self.flip_params = {**mode, **{name: '0' for name in yaw}}
            self.set_params(mode)
            # Clear the legacy manual thrust interlock on the ground, then release priority for takeoff.
            self.cf.commander.send_setpoint(0.0, 0.0, 0.0, 0)
            self.cf.commander.send_notify_setpoint_stop()
            self.set_params({name: self.original[name] for name in mode})

            config = LogConfig('Stock flip', 10)
            config.add_variable(self.QUATERNION, 'uint32_t')
            config.add_variable(self.THRUST, 'float')
            for name in (*self.VELOCITY, *self.RATES):
                config.add_variable(name, 'FP16')
            if self.cf.log.toc.get_element('ctrltarget', 'thrust') is not None:
                config.add_variable(self.COMMAND_THRUST, 'FP16')
            config.data_received_cb.add_callback(self.record)
            self.cf.log.add_config(config)
            self.log = config
            # Register and test the log on the ground so starting it in flight only enables sampling.
            self.log.start()
            self.wait_for_log(True)
            self.log.stop()
            self.wait_for_log(False)
        except (KeyError, AttributeError, ValueError) as exc:
            self.__exit__()
            raise RuntimeError(f'CF14 firmware lacks a required stock flip parameter or log variable. {exc}') from exc
        except BaseException:
            self.__exit__()
            raise
        return self

    def __exit__(self, *_):
        if self.scf.is_link_open():
            if self.log is not None:
                self.log.delete()
            for name, value in self.original.items():
                self.cf.param.set_value(name, value)
            self.verify_params(self.original)

    def set_params(self, values):
        for name, value in values.items():
            self.cf.param.set_value(name, value)
        self.verify_params(values)

    def verify_params(self, values):
        deadline = time.monotonic() + 0.8
        while self.scf.is_link_open() and time.monotonic() < deadline:
            if all(float(self.cf.param.get_value(name)) == float(value) for name, value in values.items()):
                return
            time.sleep(0.02)
        raise RuntimeError('CF14 did not confirm the stock flip parameter updates.')

    def wait_for_log(self, started):
        deadline = time.monotonic() + 1.0
        while self.scf.is_link_open() and time.monotonic() < deadline:
            if self.log.started == started:
                return
            time.sleep(0.02)
        action = 'start' if started else 'stop'
        raise RuntimeError(f'CF14 did not confirm the stock flip log {action}.')

    def record(self, timestamp, data, config):
        with self.lock:
            self.samples.append((time.monotonic(), data))

    def sample(self):
        with self.lock:
            latest = self.samples[-1] if self.samples else None
        if latest is None or time.monotonic() - latest[0] > 0.06:
            raise RuntimeError('Stock flip telemetry is stale.')
        stamp, data = latest
        thrust = data[self.THRUST]
        command_thrust = data.get(self.COMMAND_THRUST)
        velocity = np.array([data[key] for key in self.VELOCITY])
        rates = np.radians([data[key] for key in self.RATES])
        attitude = attitude_matrix(decompress_quaternion(data[self.QUATERNION]))
        if not all(np.all(np.isfinite(value)) for value in (thrust, velocity, rates, attitude)) or (
            command_thrust is not None and not math.isfinite(command_thrust)
        ):
            raise RuntimeError('Stock flip telemetry is invalid.')
        return stamp, thrust, command_thrust, velocity, rates, attitude

    def hover_thrust(self):
        now = time.monotonic()
        with self.lock:
            recent = [data for stamp, data in self.samples if now - stamp < 0.45]
        thrusts = [data[self.THRUST] for data in recent]
        if len(thrusts) < 12 or not np.all(np.isfinite(thrusts)):
            raise RuntimeError('Waiting for steady hover thrust telemetry.')
        if any(np.linalg.norm([data[key] for key in self.VELOCITY]) > 0.22 for data in recent):
            raise RuntimeError('CF14 moved during the hover check.')
        hover = float(np.median(thrusts))
        if not 18000 <= hover <= 39000 or np.std(thrusts) > 0.06 * hover:
            raise RuntimeError('Hover thrust is unstable or leaves too little control authority.')
        return hover

    def run(self, scf, vicon_position, terminal, ground_z, hover_target, *, flight_log=None):
        plan = FlipTarget(self, vicon_position, ground_z, np.array(hover_target))
        return run_stock_flips((plan,), terminal, flight_log=flight_log)

    def level_attitude(self, vicon_position, ground_z, target):
        position = np.array(vicon_position(0.12))
        _, _, _, velocity, rates, attitude = self.sample()
        if (position[2] - ground_z < MIN_FLIP_HEIGHT
                or np.linalg.norm(position - target) > 0.10 or np.linalg.norm(velocity) > 0.16
                or np.linalg.norm(rates) > math.radians(20) or attitude[2, 2] < 0.99):
            raise RuntimeError('Wait for a steady, level hover above the minimum height before tapping p.')
        return attitude

    def execute(self, scf, vicon_position, terminal, ground_z, target, heading, hover):
        plan = FlipTarget(self, vicon_position, ground_z, np.array(target))
        ceiling = max(ground_z + 1.50, vicon_position(0.12)[2] + 0.45)
        return execute_stock_flips((FlipAttempt(plan, heading, hover, ceiling),), terminal)

    def hold_position(self, target, yaw=0.0, *, current_position=None, duration=1.0):
        # Queue yaw restoration without blocking the other aircraft's rate loop.
        for name, value in self.original.items():
            if name.startswith('pid_attitude.yaw_'):
                self.cf.param.set_value(name, value)
        commander = self.cf.commander
        current_position = target if current_position is None else current_position
        commander.send_position_setpoint(*map(float, current_position), math.degrees(yaw))
        commander.send_notify_setpoint_stop()
        self.cf.high_level_commander.go_to(*map(float, target), yaw, duration)


def stop_motors(plans):
    for plan in plans:
        if plan.controller.scf.is_link_open():
            try:
                plan.controller.cut_motors(plan.controller.scf)
            except EmergencyStop:
                pass
            except Exception as exc:
                print(f'Could not deliver a motor stop to {plan.controller.cf.link_uri}. {exc}', flush=True)


def cut_all(plans):
    stop_motors(plans)
    raise EmergencyStop


def closest_horizontal_pair(positions):
    return min((math.dist(positions[i][:2], positions[j][:2]), i, j)
               for i, j in combinations(range(len(positions)), 2))


def checked_vicon_yaw(measured, estimated, offset):
    if offset is not None and abs(math.remainder(measured - estimated, math.tau)) > PAIR_HEADING_TOLERANCE:
        corrected_error = math.remainder(measured - offset - estimated, math.tau)
        if abs(corrected_error) <= PAIR_HEADING_TOLERANCE:
            return estimated
    return measured


def check_flip_formation(attempts, positions, check_vicon_yaw):
    estimated_yaws = [math.atan2(attempt.heading[1, 0], attempt.heading[0, 0]) for attempt in attempts]
    pairs = tuple(combinations(range(len(attempts)), 2))
    heading_notes = []
    if check_vicon_yaw:
        measured_yaws = [attempt.plan.vicon_position.yaw() for attempt in attempts]
        yaws = measured_yaws.copy()
        for i, attempt in enumerate(attempts):
            lookup = attempt.plan.heading_offset
            yaws[i] = checked_vicon_yaw(measured_yaws[i], estimated_yaws[i], lookup() if lookup is not None else None)
            if yaws[i] != measured_yaws[i]:
                heading_notes.append(f'{attempt.plan.name} is using onboard heading {math.degrees(yaws[i]):+.1f}° '
                                     f'after a Vicon heading jump to {math.degrees(measured_yaws[i]):+.1f}°.')
        difference = max(abs(math.remainder(yaws[i] - yaws[j], math.tau)) for i, j in pairs)
        error = max(abs(math.remainder(yaw - estimated, math.tau)) for yaw, estimated in zip(yaws, estimated_yaws))
        if max(difference, error) > PAIR_HEADING_TOLERANCE:
            headings = ', '.join(f'{attempt.plan.name} Vicon {math.degrees(measured):+.1f}° '
                                 f'/ onboard {math.degrees(estimated):+.1f}°'
                                 for attempt, measured, estimated in zip(attempts, measured_yaws, estimated_yaws))
            raise RuntimeError(f'Formation headings are not aligned within 8°. {headings}.')

    forward, left = attempts[0].heading[:, :2].T
    positions = np.asarray(positions)
    for i, j in pairs:
        delta = positions[j] - positions[i]
        yaw_difference = abs(math.remainder(estimated_yaws[i] - estimated_yaws[j], math.tau))
        if (abs(delta @ left) < MIN_PAIR_SEPARATION or abs(delta[2]) > 0.12
                or yaw_difference > PAIR_HEADING_TOLERANCE or (i == 0 and abs(delta @ forward) > 0.25)):
            raise RuntimeError(f'{attempts[i].plan.name} and {attempts[j].plan.name} must have matching headings, '
                               f'level altitudes and at least {MIN_PAIR_SEPARATION:.2f} m of side spacing.')
    return heading_notes


def run_stock_flips(plans, terminal, group_positions=None, *, recent_positions=None, recovery_positions=None,
                    flight_log=None):
    lead = plans[0].controller
    logging = []
    configured = []
    executing = False
    if flight_log is not None:
        flight_log.event('Stock flip hover checks started')
    try:
        for plan in plans:
            height = plan.vicon_position(0.12)[2] - plan.ground_z
            if height < MIN_FLIP_HEIGHT:
                raise RuntimeError(f'Vicon reads {plan.name} at {height:.2f} m above launch. Set the flip height and settle first.')
        for plan in plans:
            stock = plan.controller
            with stock.lock:
                stock.samples.clear()
            stock.log.start()
            logging.append(stock)

        deadline = time.monotonic() + 0.55
        while (remaining := deadline - time.monotonic()) > 0.0:
            if not all(plan.controller.scf.is_link_open() for plan in plans):
                raise RuntimeError('A radio link closed during the hover check.')
            keys = lead.read_keys(lead.scf, terminal, min(remaining, 0.04))
            if keys == b'' or b'l' in (keys or b''):
                if flight_log is not None:
                    flight_log.event('Landing requested during stock flip hover checks')
                return True
            if any(np.linalg.norm(np.array(plan.vicon_position(0.12)) - plan.target) > 0.10 for plan in plans):
                raise RuntimeError('A Crazyflie moved during the hover check.')

        hovers = [plan.controller.hover_thrust() for plan in plans]
        for plan in plans:
            plan.controller.level_attitude(plan.vicon_position, plan.ground_z, plan.target)
        for plan in plans:
            stock = plan.controller
            configured.append(stock)
            stock.set_params(stock.flip_params)
        keys = lead.read_keys(lead.scf, terminal, 0.0)
        if keys == b'' or b'l' in (keys or b''):
            return True

        attempts = []
        for plan, hover in zip(plans, hovers):
            attitude = plan.controller.level_attitude(plan.vicon_position, plan.ground_z, plan.target)
            yaw = math.atan2(attitude[1, 0], attitude[0, 0])
            ceiling = max(plan.ground_z + 1.50, plan.vicon_position(0.12)[2] + 0.45)
            attempts.append(FlipAttempt(plan, rotation(UP, yaw), hover, ceiling))
        if len(attempts) > 1:
            positions = group_positions(0.10) if group_positions is not None else [plan.vicon_position(0.12) for plan in plans]
            for note in check_flip_formation(attempts, positions, group_positions is not None):
                print(note, flush=True)
                if flight_log is not None:
                    flight_log.event(note)
        executing = True
        return execute_stock_flips(attempts, terminal, group_positions,
                                   recent_positions=recent_positions, recovery_positions=recovery_positions,
                                   flight_log=flight_log)
    except EmergencyStop:
        if flight_log is not None and not executing:
            flight_log.event('Emergency motor stop during stock flip hover checks')
        if len(plans) > 1 and not executing:
            cut_all(plans)
        raise
    except RuntimeError as exc:
        print(f'Stock flip refused. {exc}', flush=True)
        if flight_log is not None:
            flight_log.event(f'Stock flip refused. {exc}')
        return False
    finally:
        for stock in configured:
            if stock.scf.is_link_open():
                try:
                    stock.set_params(stock.original)
                except RuntimeError:
                    print(f'{stock.cf.link_uri} did not confirm parameter restoration.', flush=True)
        for stock in logging:
            if stock.scf.is_link_open():
                stock.log.stop()


def settled_after_flip(sample):
    return sample[5][2, 2] > 0.985 and np.linalg.norm(sample[4]) < math.radians(35) and np.linalg.norm(sample[3]) < 0.26


def ready_for_position_hold(sample):
    return sample[5][2, 2] > math.cos(math.radians(30)) and np.linalg.norm(sample[4]) < math.radians(60)


def execute_stock_flips(attempts, terminal, group_positions=None, *, recent_positions=None, recovery_positions=None,
                        flight_log=None):
    plans = tuple(attempt.plan for attempt in attempts)
    lead = plans[0].controller
    land_requested = turn_started = False
    bridging_tracking = False
    recovery_tracking_lost_at = None
    start = next_command = time.monotonic()
    closest = math.inf

    def report(message):
        print(message, flush=True)
        if flight_log is not None:
            flight_log.event(message)

    report(f'Stock flip starting for {len(attempts)} Crazyflie(s). k cuts the motors.')
    try:
        while all(plan.controller.scf.is_link_open() for plan in plans):
            timeout = max(0.0, next_command - time.monotonic())
            try:
                if terminal is None:
                    time.sleep(timeout)
                else:
                    keys = lead.read_keys(lead.scf, terminal, timeout)
                    if keys == b'':
                        terminal = None
                        land_requested = True
                    elif b'l' in (keys or b''):
                        land_requested = True
                now = time.monotonic()
                if now < next_command:
                    continue
                all_returning = all(attempt.return_at is not None for attempt in attempts)
                if now - next_command > 0.06 and not all_returning:
                    raise RuntimeError('Stock flip command timing stalled.')
                next_command = now + CONTROL_PERIOD
                elapsed = now - start - HANDOFF_TIME
                if group_positions is None:
                    samples = [attempt.sample() for attempt in attempts]
                else:
                    try:
                        frame = group_positions(0.10)
                    except RuntimeError:
                        if all_returning and recovery_positions is not None:
                            try:
                                frame = recovery_positions()
                            except RuntimeError as exc:
                                if not all(ready_for_position_hold(plan.controller.sample()) for plan in plans):
                                    raise
                                report(f'{exc} Landing from upright recovery.')
                                return True
                            samples = [attempt.sample(position) for attempt, position in zip(attempts, frame, strict=True)]
                            if recovery_tracking_lost_at is None:
                                recovery_tracking_lost_at = now
                                report('Vicon gap during onboard return. Monitoring with onboard position estimates.')
                        elif not turn_started or recent_positions is None:
                            raise
                        else:
                            poses = recent_positions(MAX_FLIP_POSE_AGE)
                            samples = [attempt.sample(position, max(0.0, now - pose_time))
                                       for attempt, (pose_time, position) in zip(attempts, poses, strict=True)]
                            if not bridging_tracking:
                                report('Bridging a short Vicon pose gap with onboard velocity.')
                            bridging_tracking = True
                    else:
                        samples = [attempt.sample(position) for attempt, position in zip(attempts, frame, strict=True)]
                        if bridging_tracking or recovery_tracking_lost_at is not None:
                            report('Vicon formation tracking restored.')
                        bridging_tracking = False
                        recovery_tracking_lost_at = None
                active = [(attempt, sample) for attempt, sample in zip(attempts, samples) if attempt.return_at is None]
                positions = [sample[-1] for sample in samples]
                if attempts[0].return_position is None:
                    for attempt, position in zip(attempts, positions):
                        attempt.return_position = position
                if len(samples) > 1:
                    spacing, first, second = closest_horizontal_pair(positions)
                    closest = min(closest, spacing)
                    if spacing < PAIR_ABORT_SEPARATION:
                        offsets = []
                        for index in (first, second):
                            delta = positions[index] - attempts[index].return_position
                            offset = ', '.join(f'{value:+.2f}' for value in delta)
                            offsets.append(f'{plans[index].name} ({offset}) m')
                        phase = 'climb' if not turn_started else 'rotation' if elapsed <= CLIMB_TIME + TURN_TIME else 'recovery'
                        report(f'Pair spacing {spacing:.2f} m in {phase}, {now - start:.2f} s after start. '
                               f'XYZ displacement from start: {", ".join(offsets)}.')
                        if (spacing >= 0.28 and phase != 'rotation'
                                and all(settled_after_flip(sample) for sample in samples)):
                            for attempt, position in zip(attempts, positions):
                                attempt.hold(position)
                            report('All Crazyflies are upright. Landing at their current positions.')
                            return True
                        raise RuntimeError('Crazyflies crossed the pair flip separation limit.')

                if land_requested and not turn_started:
                    for attempt in attempts:
                        attempt.hold(attempt.return_position)
                    return True
                if elapsed >= 0.0:
                    try:
                        for attempt, sample in active:
                            attempt.calibrate(sample, elapsed, start)
                    except RuntimeError as exc:
                        if turn_started or any(sample[5][2, 2] < 0.94 for sample in samples):
                            raise
                        for attempt in attempts:
                            attempt.hold(attempt.return_position)
                        report(f'Stock flip canceled during the upright climb. {exc}')
                        return land_requested

                if elapsed >= CLIMB_TIME and not turn_started:
                    if any(attempt.exponent is None for attempt in attempts):
                        raise RuntimeError('The stock flip calibration did not complete.')
                    turn_started = True
                    if flight_log is not None:
                        flight_log.event('Stock flip rotation started')
                if elapsed > CLIMB_TIME + TURN_TIME:
                    for attempt, sample in active:
                        if ready_for_position_hold(sample):
                            attempt.hold(attempt.return_position, current_position=sample[-1], duration=RETURN_TIME)
                            attempt.return_at = now + RETURN_TIME
                            if flight_log is not None:
                                flight_log.record('flip_return', attempt.plan.name.lower(), attempt.return_position)
                    if all(attempt.return_at is not None for attempt in attempts):
                        if land_requested:
                            return True
                        if recovery_tracking_lost_at is not None:
                            if now - recovery_tracking_lost_at >= POST_FLIP_TRACKING_GRACE:
                                if all(ready_for_position_hold(sample) for sample in samples):
                                    report('Vicon did not recover during the onboard return. Landing from upright recovery.')
                                    return True
                                raise RuntimeError('Vicon did not recover and the aircraft could not land upright.')
                        elif not bridging_tracking and now >= max(attempt.return_at for attempt in attempts) + 0.25:
                            error = max(np.linalg.norm(position - attempt.return_position)
                                        for attempt, position in zip(attempts, positions))
                            spacing = f' Closest pair spacing {closest:.2f} m.' if len(attempts) > 1 else ''
                            rotation_complete = all(abs(attempt.pitch - math.tau) < math.radians(25) for attempt in attempts)
                            outcome = 'Stock front flip complete.' if rotation_complete else 'Stock flip recovered with incomplete rotation.'
                            report(f'{outcome} Onboard position hold active. '
                                   f'Maximum error from pre-flip positions {error:.2f} m.{spacing}')
                            return False
                    elif elapsed > CLIMB_TIME + TURN_TIME + RECOVERY_TIMEOUT:
                        unrecovered = [attempt.plan for attempt in attempts if attempt.return_at is None]
                        for attempt, sample in active:
                            if attempt.return_at is None:
                                tilt = math.degrees(math.acos(float(np.clip(sample[5][2, 2], -1.0, 1.0))))
                                rate = math.degrees(np.linalg.norm(sample[4]))
                                report(f'{attempt.plan.name} recovery timed out. '
                                       f'Tilt {tilt:.0f}°, rotation rate {rate:.0f}°/s.')
                        if len(unrecovered) == len(attempts):
                            raise RuntimeError('Stock flip failed to regain an upright attitude with a low rotation rate.')
                        report('Stopping unrecovered aircraft and landing those that regained upright control.')
                        stop_motors(unrecovered)
                        return True

                for attempt, sample in active:
                    if attempt.return_at is None:
                        attempt.send(sample, elapsed, now)
            except KeyboardInterrupt:
                land_requested = True
        raise RuntimeError('A radio link closed during the stock flip.')
    except EmergencyStop:
        if flight_log is not None:
            flight_log.event('Emergency motor stop during stock flip')
        if len(plans) > 1:
            cut_all(plans)
        raise
    except (Exception, KeyboardInterrupt) as exc:
        report(str(exc) or 'Stock flip interrupted.')
        cut_all(plans)
