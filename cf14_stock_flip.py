"""Experimental offboard front flip using the stock Crazyflie PID and cflib."""

from collections import deque
from dataclasses import dataclass, field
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
MIN_FLIP_HEIGHT = 0.98
FLIP_PREP_HEIGHT = 1.03
MIN_PAIR_SEPARATION = 0.85
PAIR_ABORT_SEPARATION = 0.50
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

    def sample(self):
        stamp, thrust, command_thrust, velocity, rates, attitude = self.plan.controller.sample()
        position = np.array(self.plan.vicon_position(0.12))
        if not self.plan.ground_z + 0.20 < position[2] < self.ceiling:
            raise RuntimeError('Stock flip crossed its launch-relative altitude limits.')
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
                                    self.plan.target, self.hover, self.exponent)
        roll, pitch, _ = np.degrees(rate)
        self.plan.controller.cf.commander.send_setpoint(float(roll), float(pitch), 0.0, thrust)

    def hold(self, target):
        yaw = math.atan2(self.heading[1, 0], self.heading[0, 0])
        self.plan.controller.hold_position(target, yaw)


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

    def run(self, scf, vicon_position, terminal, ground_z, hover_target):
        plan = FlipTarget(self, vicon_position, ground_z, np.array(hover_target))
        return run_stock_flips((plan,), terminal)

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

    def hold_position(self, target, yaw=0.0):
        commander = self.cf.commander
        commander.send_position_setpoint(*map(float, target), math.degrees(yaw))
        commander.send_notify_setpoint_stop()
        self.cf.high_level_commander.go_to(*map(float, target), yaw, 1.0)


def cut_all(plans):
    for plan in plans:
        if plan.controller.scf.is_link_open():
            try:
                plan.controller.cut_motors(plan.controller.scf)
            except EmergencyStop:
                pass
            except Exception as exc:
                print(f'Could not deliver a motor stop to {plan.controller.cf.link_uri}. {exc}', flush=True)
    raise EmergencyStop


def run_stock_flips(plans, terminal):
    lead = plans[0].controller
    logging = []
    configured = []
    executing = False
    try:
        for plan in plans:
            height = plan.vicon_position(0.12)[2] - plan.ground_z
            if height < MIN_FLIP_HEIGHT:
                raise RuntimeError(f'Vicon reads {height:.2f} m above launch. Set the flip height and settle first.')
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
        if len(attempts) == 2:
            first, second = attempts
            left = np.array(second.plan.vicon_position(0.12)) - np.array(first.plan.vicon_position(0.12))
            if (left @ first.heading[:, 1] < MIN_PAIR_SEPARATION or abs(left @ first.heading[:, 0]) > 0.25
                    or abs(left[2]) > 0.12 or first.heading[:, 0] @ second.heading[:, 0] < math.cos(math.radians(15))):
                raise RuntimeError('Pair must be level, facing the same way, and separated side by side.')
        executing = True
        return execute_stock_flips(attempts, terminal)
    except EmergencyStop:
        if len(plans) > 1 and not executing:
            cut_all(plans)
        raise
    except RuntimeError as exc:
        print(f'Stock flip refused. {exc}', flush=True)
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


def execute_stock_flips(attempts, terminal):
    plans = tuple(attempt.plan for attempt in attempts)
    lead = plans[0].controller
    land_requested = turn_started = False
    start = next_command = time.monotonic()
    print(f'Stock flip starting for {len(attempts)} Crazyflie(s). k cuts the motors.', flush=True)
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
                if now - next_command > 0.06:
                    raise RuntimeError('Stock flip command timing stalled.')
                next_command = now + CONTROL_PERIOD
                elapsed = now - start - HANDOFF_TIME
                samples = [attempt.sample() for attempt in attempts]
                if len(samples) == 2 and np.linalg.norm(samples[0][-1][:2] - samples[1][-1][:2]) < PAIR_ABORT_SEPARATION:
                    raise RuntimeError('Crazyflies crossed the pair flip separation limit.')

                if land_requested and not turn_started:
                    for attempt in attempts:
                        attempt.hold(attempt.plan.target)
                    return True
                if elapsed >= 0.0:
                    try:
                        for attempt, sample in zip(attempts, samples):
                            attempt.calibrate(sample, elapsed, start)
                    except RuntimeError as exc:
                        if turn_started or any(sample[5][2, 2] < 0.94 for sample in samples):
                            raise
                        for attempt in attempts:
                            attempt.hold(attempt.plan.target)
                        print(f'Stock flip canceled during the upright climb. {exc}', flush=True)
                        return land_requested

                if elapsed >= CLIMB_TIME:
                    if any(attempt.exponent is None for attempt in attempts):
                        raise RuntimeError('The stock flip calibration did not complete.')
                    turn_started = True
                if elapsed > CLIMB_TIME + TURN_TIME:
                    settled = all(
                        sample[5][2, 2] > 0.985 and np.linalg.norm(sample[4]) < math.radians(35)
                        and np.linalg.norm(sample[3]) < 0.26
                        for sample in samples
                    )
                    if settled and all(
                        abs(attempt.pitch - math.tau) < math.radians(25)
                        and np.linalg.norm(sample[-1] - attempt.plan.target) < 0.15
                        for attempt, sample in zip(attempts, samples)
                    ):
                        for attempt in attempts:
                            attempt.hold(attempt.plan.target)
                        print('Stock front flip complete. Hovering.', flush=True)
                        return land_requested
                    if elapsed > CLIMB_TIME + TURN_TIME + RECOVERY_TIMEOUT:
                        if settled:
                            for attempt, sample in zip(attempts, samples):
                                attempt.hold(sample[-1])
                            print('Stock flip did not fully recover. Landing from upright flight.', flush=True)
                            return True
                        raise RuntimeError('Stock flip failed to return upright and settle.')

                for attempt, sample in zip(attempts, samples):
                    attempt.send(sample, elapsed, now)
            except KeyboardInterrupt:
                land_requested = True
        raise RuntimeError('A radio link closed during the stock flip.')
    except EmergencyStop:
        if len(plans) > 1:
            cut_all(plans)
        raise
    except (Exception, KeyboardInterrupt) as exc:
        print(str(exc) or 'Stock flip interrupted.', flush=True)
        cut_all(plans)
