import argparse
from collections import deque
from contextlib import ExitStack, contextmanager, nullcontext
import math
import os
from queue import Empty, Queue
import secrets
import select
import struct
import sys
import termios
from threading import Event, Thread
import time
import tty

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
import motioncapture

from cf14_flight_log import FlightLog
from cf14_formation import FOLLOWER_SLOTS, LEADER_BODY as BODY, PREP_SEPARATION, Formation
from cf14_stock_flip import FLIP_PREP_HEIGHT, MIN_FLIP_HEIGHT, EmergencyStop, StockFlip


URI = 'radio://0/80/2M/E7E7E7E714'
NAMES_BY_URI = {URI: BODY, **{slot.uri: name for name, slot in FOLLOWER_SLOTS.items()}}
VICON_HOST = '192.168.1.115'
TAKEOFF_HEIGHT = 0.60
TAKEOFF_SECONDS = 4.0
HOME_SECONDS = 3.0
LAND_SECONDS = 4.0
HORIZONTAL_STEP = 0.20
VERTICAL_STEP = 0.15
MOVE_SECONDS = 0.7
MOVE_SETTLE_SECONDS = 0.10
MIN_HEIGHT = 0.25
MAX_HEIGHT = 1.50
TRACKING_TIMEOUT = 0.5
VICON_PACKET_PERIOD = 0.01
VICON_FRAME_TIMEOUT = 0.10
VICON_HEADING_JUMP = math.radians(20)
VICON_HEADING_UPDATE_RATE = math.radians(350)
ESTIMATOR_TIMEOUT = 12.0
MOVES = {
    ord('w'): (1, 0, 0),
    ord('s'): (-1, 0, 0),
    ord('a'): (0, 1, 0),
    ord('d'): (0, -1, 0),
    ord('r'): (0, 0, 1),
    ord('f'): (0, 0, -1),
}
CONTROLS = (
    'w/s move along Vicon +X/-X, a/d along +Y/-Y. r climbs and f descends. '
    'h returns home and hovers. l or Ctrl+C lands. k cuts the motors immediately.'
)


class FlipLink:
    HEADER = struct.Struct('<4sBI')
    MAGIC = b'CFF\x02'
    HELLO, START, POLL = (1, 2, 3)
    UNKNOWN, READY, QUEUED, ACTIVE, COMPLETE, REFUSED, ABORTED, INACTIVE = range(8)
    CONTROLLER = '6'

    def __init__(self, channel, limits=None):
        self.channel = channel
        self.limits = limits
        self.reply = None

    def __enter__(self):
        self.channel.packet_received.add_callback(self.receive)
        return self

    def __exit__(self, *args):
        self.channel.packet_received.remove_callback(self.receive)

    def receive(self, data):
        if len(data) == self.HEADER.size:
            magic, status, sequence = self.HEADER.unpack(data)
            if magic == self.MAGIC:
                self.reply = (sequence, status)

    def send(self, command, sequence, payload=b''):
        self.channel.send_packet(self.HEADER.pack(self.MAGIC, command, sequence) + payload)

    def check_firmware(self, *, active=False):
        sequence = secrets.randbits(32) or 1
        expected = (self.READY,) if active else (self.READY, self.INACTIVE)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            self.send(self.HELLO, sequence)
            time.sleep(0.1)
            if self.reply is not None and self.reply[0] == sequence and self.reply[1] in expected:
                return
        raise RuntimeError('CF14 did not confirm the current flip firmware. See firmware/cf14_flip/README.md.')

    def run(self, scf, vicon_position, terminal, _ground_z, _hover_target):
        try:
            vicon_position(0.15)
        except RuntimeError as exc:
            print(f'Flip refused. {exc}', flush=True)
            return False

        sequence = secrets.randbits(32) or 1
        land_requested = False
        active = False
        try:
            self.send(self.START, sequence, self.limits)
            deadline = time.monotonic() + 4.0
            next_poll = 0.0
            while scf.is_link_open() and time.monotonic() < deadline:
                try:
                    if terminal is None:
                        time.sleep(0.04)
                    else:
                        keys = read_keys(scf, terminal, 0.04)
                        if keys == b'':
                            terminal = None
                            land_requested = True
                        elif b'l' in (keys or b''):
                            land_requested = True
                    reply = self.reply
                    if reply is not None and reply[0] == sequence:
                        if reply[1] == self.ACTIVE and not active:
                            print('CF14 executing the front flip. k cuts the motors.', flush=True)
                            active = True
                        if reply[1] == self.COMPLETE:
                            print('Front flip complete. CF14 is hovering.', flush=True)
                            return land_requested
                        if reply[1] in (self.REFUSED, self.UNKNOWN):
                            print('Flip refused. Check that CF14 is steady and has room above and below.', flush=True)
                            return land_requested
                        if reply[1] == self.ABORTED:
                            print('Onboard flip aborted. CF14 requested emergency motor stop.', flush=True)
                            raise EmergencyStop
                    if time.monotonic() >= next_poll:
                        vicon_position(0.15)
                        self.send(self.POLL, sequence)
                        next_poll = time.monotonic() + 0.025
                except KeyboardInterrupt:
                    land_requested = True
            raise RuntimeError('CF14 did not report the flip outcome.')
        except EmergencyStop:
            raise
        except (Exception, KeyboardInterrupt) as exc:
            print(str(exc) or 'Flip interrupted.', flush=True)
            if scf.is_link_open():
                emergency_stop(scf)
            raise EmergencyStop from exc


class ViconPosition:
    def __init__(self, get_sample, group_positions, recent_positions=None, heading_offset=None):
        self.get_sample = get_sample
        self.group_positions = group_positions
        self.recent_positions = recent_positions
        self.heading_offset = heading_offset

    def __call__(self, max_age=TRACKING_TIMEOUT):
        return self.get_sample(max_age)[1]

    def yaw(self):
        _, _, attitude = self.get_sample(0.2)
        if attitude is None:
            raise RuntimeError('Vicon did not return a usable heading.')
        return quaternion_yaw(attitude)


def quaternion_yaw(attitude):
    x, y, z, w = attitude
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def vicon_position_jump(previous, position, stamp):
    last_stamp, last_position, _ = previous
    elapsed = stamp - last_stamp
    horizontal_limit = min(0.32, 0.08 + 3.0 * elapsed)
    vertical_limit = 0.12 + 7.0 * elapsed
    return (math.dist(position[:2], last_position[:2]) > horizontal_limit
            or abs(position[2] - last_position[2]) > vertical_limit)


def vicon_heading_offset(previous, offset, attitude, stamp):
    if previous is None or previous[2] is None or stamp - previous[0] > 0.08:
        return offset
    previous_attitude = previous[2]
    x, y, _, _ = previous_attitude
    if 1.0 - 2.0 * (x*x + y*y) < math.cos(math.radians(35)):
        return offset  # Euler yaw can jump during pitch and roll.
    jump = math.remainder(quaternion_yaw(attitude) - quaternion_yaw(previous_attitude), math.tau)
    if abs(jump) < max(VICON_HEADING_JUMP, VICON_HEADING_UPDATE_RATE * (stamp - previous[0])):
        return offset
    corrected = math.remainder((offset or 0.0) + jump, math.tau)
    return corrected if abs(corrected) >= VICON_HEADING_JUMP / 2 else None


@contextmanager
def vicon_positions(cf, send_position_only=None, body_name=BODY):
    with vicon_tracks({body_name: cf}, send_position_only) as tracks:
        yield tracks[body_name]


@contextmanager
def vicon_tracks(craft, send_position_only=None, flight_log=None):
    # Capture every aircraft from the same Vicon frame and keep forwarding through landing.
    stop = Event()
    ready = Event()
    latest = {}
    latest_together = {}
    heading_offsets = {}
    visible = ()
    invalid = {}
    last_frame = None
    error = None

    def stream():
        nonlocal latest, latest_together, visible, invalid, last_frame, error
        last_packet = {name: -math.inf for name in craft}
        last_logged = -math.inf
        last_visible = None
        last_position_only = False
        try:
            mocap = motioncapture.connect('vicon', {'hostname': VICON_HOST})
            while not stop.is_set():
                mocap.waitForNextFrame()
                if stop.is_set():
                    return
                stamp = time.monotonic()
                bodies = mocap.rigidBodies
                position_only = send_position_only is not None and send_position_only.is_set()
                samples = {}
                bad = {}
                rejected = {}
                for name in craft:
                    body = bodies.get(name)
                    if body is None:
                        continue
                    position = tuple(body.position)
                    if not all(map(math.isfinite, position)):
                        bad[name] = 'Vicon returned an invalid position'
                        continue
                    quaternion = None
                    rotation = getattr(body, 'rotation', None)
                    if rotation is not None:
                        quat = (rotation.x, rotation.y, rotation.z, rotation.w)
                        norm = math.hypot(*quat)
                        if math.isfinite(norm) and norm >= 1e-6:
                            quaternion = tuple(component / norm for component in quat)
                    if not position_only and quaternion is None:
                        bad[name] = 'Vicon returned an invalid attitude'
                        continue
                    if name in latest and vicon_position_jump(latest[name], position, stamp):
                        bad[name] = 'Vicon position jumped from its last accepted pose'
                        rejected[name] = position
                        continue
                    if position_only and quaternion is not None:
                        prior = heading_offsets.get(name)
                        offset = vicon_heading_offset(latest.get(name), prior, quaternion, stamp)
                        heading_offsets[name] = offset
                        if offset != prior and flight_log is not None:
                            flight_log.event(f'{name.upper()} Vicon heading jumped. '
                                             f'Accumulated heading offset {math.degrees(offset or 0.0):+.1f}°.')
                    samples[name] = (stamp, position, quaternion)

                visible = tuple(sorted(bodies))
                invalid = bad
                last_frame = stamp
                latest = {**latest, **samples}
                if samples.keys() == craft.keys():
                    latest_together = samples
                    ready.set()
                if flight_log is not None and stamp - last_logged >= 0.025:
                    tracked = tuple(samples)
                    if tracked != last_visible:
                        flight_log.event(f'Usable Vicon bodies: {", ".join(tracked) or "none"}')
                        last_visible = tracked
                    for name, (_, position, quaternion) in samples.items():
                        yaw = '' if quaternion is None else math.degrees(quaternion_yaw(quaternion))
                        flight_log.record('vicon', name, position, yaw, stamp=stamp)
                    for name, position in rejected.items():
                        flight_log.record('vicon_rejected', name, position, detail=bad[name], stamp=stamp)
                    last_logged = stamp
                for name, (_, position, quaternion) in samples.items():
                    if (len(craft) > 1 and position_only == last_position_only
                            and stamp - last_packet[name] < VICON_PACKET_PERIOD):
                        continue
                    cf = craft[name]
                    if position_only:
                        cf.extpos.send_extpos(*position)
                    else:
                        cf.extpos.send_extpose(*position, *quaternion)
                    last_packet[name] = stamp
                last_position_only = position_only
        except Exception as exc:
            error = exc
            ready.set()

    def get_sample(body_name, max_age):
        sample = latest.get(body_name)
        if error is not None:
            raise RuntimeError(f'Vicon pose stream failed while tracking {body_name}: {error}.') from error
        now = time.monotonic()
        if sample is None or now - sample[0] > max_age:
            if last_frame is None:
                raise RuntimeError(f'No Vicon frames received from {VICON_HOST}.')
            names = ', '.join(visible) or 'none'
            detail = invalid.get(body_name, 'no usable pose in the latest frame')
            age = 'never seen' if sample is None else f'last usable pose {now - sample[0]:.2f} s ago'
            raise RuntimeError(
                f'Vicon tracking unavailable for {body_name} ({detail}, {age}). '
                f'Latest frame {now - last_frame:.2f} s ago. Visible bodies: {names}.'
            )
        return sample

    def group_positions(max_age):
        frame = latest_together
        now = time.monotonic()
        if error is not None or len(frame) != len(craft) or any(now - sample[0] > max_age for sample in frame.values()):
            raise RuntimeError(f'No fresh Vicon frame contains all active aircraft ({", ".join(craft)}).')
        return tuple(frame[name][1] for name in craft)

    def recent_positions(max_age):
        frame = latest
        now = time.monotonic()
        if error is not None or last_frame is None or now - last_frame > VICON_FRAME_TIMEOUT:
            raise RuntimeError('Vicon frame stream stalled.')
        stale = [name for name in craft if name not in frame or now - frame[name][0] > max_age]
        if stale:
            raise RuntimeError(f'Vicon pose gap exceeded {max_age:.2f} s for {", ".join(stale)}.')
        return tuple(frame[name][:2] for name in craft)

    Thread(target=stream, name='cf14-vicon', daemon=True).start()
    try:
        if not ready.wait(8.0):
            missing = ', '.join(sorted(craft.keys() - latest.keys()))
            names = ', '.join(visible) or 'none'
            if last_frame is None:
                raise RuntimeError(f'No Vicon frames received from {VICON_HOST}.')
            if missing:
                details = ', '.join(f'{name}: {reason}' for name, reason in invalid.items())
                reason = f' {details}.' if details else ''
                raise RuntimeError(f'Vicon never returned a usable pose for {missing}. Visible bodies: {names}.{reason}')
            raise RuntimeError(f'Vicon did not track {", ".join(craft)} together in one frame. Visible bodies: {names}.')
        tracks = {name: ViconPosition(lambda age, name=name: get_sample(name, age), group_positions, recent_positions,
                                      lambda name=name: heading_offsets.get(name))
                  for name in craft}
        for track in tracks.values():
            track()
        yield tracks
    finally:
        stop.set()


def wait_for_estimator(cf, vicon_position, body_name=BODY, initial_yaw=None, max_position_error=0.15):
    initial_yaw_param = 'kalman.initialYaw'
    saved_yaw = None

    variances = ('kalman.varPX', 'kalman.varPY', 'kalman.varPZ')
    coordinates = ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z')
    echo = ('locSrv.x', 'locSrv.y', 'locSrv.z')
    has_echo = all(cf.log.toc.get_element('locSrv', axis) is not None for axis in ('x', 'y', 'z'))
    config = LogConfig(f'{body_name} estimator', 200)
    for name in variances + coordinates:
        config.add_variable(name, 'FP16' if has_echo else 'float')
    if has_echo:
        for name in echo:
            config.add_variable(name, 'float')
    if initial_yaw is not None:
        config.add_variable('stateEstimate.yaw', 'FP16')
    samples = Queue()
    config.data_received_cb.add_callback(lambda timestamp, data, log: samples.put(data))
    cf.log.add_config(config)
    history = deque(maxlen=10)
    last_estimate = None
    last_echo = None
    deviation = None
    heading_error = 0.0
    try:
        if initial_yaw is not None:
            if cf.param.toc.get_element('kalman', 'initialYaw') is None:
                raise RuntimeError(f'{body_name} cannot initialize its heading for position-only tracking.')
            saved_yaw = cf.param.get_value(initial_yaw_param, timeout=3)
            cf.param.set_value(initial_yaw_param, str(initial_yaw))
        cf.param.set_value('kalman.resetEstimation', '1')
        time.sleep(0.1)
        cf.param.set_value('kalman.resetEstimation', '0')
        config.start()
        deadline = time.monotonic() + ESTIMATOR_TIMEOUT
        while time.monotonic() < deadline:
            vicon = vicon_position()
            try:
                data = samples.get(timeout=0.1)
            except Empty:
                continue
            variance = tuple(data[name] for name in variances)
            estimate = tuple(data[name] for name in coordinates)
            if not all(map(math.isfinite, variance + estimate)):
                continue
            last_estimate = estimate
            if has_echo:
                last_echo = tuple(data[name] for name in echo)
            deviation = math.dist(last_estimate, vicon)
            if initial_yaw is not None:
                heading_error = abs(math.remainder(data['stateEstimate.yaw'] - math.degrees(initial_yaw), 360.0))
            history.append(variance)
            if len(history) == history.maxlen and all(
                max(axis) - min(axis) < 0.001 for axis in zip(*history)
            ):
                if deviation < max_position_error and heading_error < 15.0:
                    print(f'{body_name} estimator ready. Position error {deviation:.2f} m.', flush=True)
                    return
        if last_estimate is None:
            raise RuntimeError(f'{body_name} estimator returned no usable position samples.')
        message = (
            f'{body_name} estimator did not settle. Last position error {deviation:.2f} m. '
            f'Estimator XYZ {format_position(last_estimate)}. Vicon XYZ {format_position(vicon_position())}.'
        )
        if last_echo is not None:
            message += f' Pose received by firmware {format_position(last_echo)}.'
        if initial_yaw is not None:
            message += f' Heading error {heading_error:.1f}°.'
        raise RuntimeError(message)
    finally:
        config.delete()
        if saved_yaw is not None and cf.link is not None:
            cf.param.set_value(initial_yaw_param, saved_yaw)


def format_position(position):
    return '(' + ', '.join(f'{value:.2f}' for value in position) + ') m'


@contextmanager
def log_estimator(cf, name, flight_log, estimates=None):
    config = LogConfig('Flight estimator', 100)
    coordinates = ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z')
    for variable in (*coordinates, 'stateEstimate.yaw'):
        config.add_variable(variable, 'float')

    def record(timestamp, data, _):
        point = tuple(data[key] for key in coordinates)
        yaw = data['stateEstimate.yaw']
        if estimates is not None and all(map(math.isfinite, point)):
            estimates[name] = (time.monotonic(), point, math.radians(yaw) if math.isfinite(yaw) else None)
        flight_log.record('estimator', name, point, yaw, f'onboard tick {timestamp}')

    config.data_received_cb.add_callback(record)
    config.error_cb.add_callback(lambda _, error: flight_log.event(f'{name.upper()} estimator log: {error}'))
    try:
        cf.log.add_config(config)
        config.start()
    except (AttributeError, KeyError, ValueError) as exc:
        flight_log.event(f'{name.upper()} estimator logging unavailable: {exc}')
        yield
        return
    try:
        yield
    finally:
        try:
            config.delete()
        except (AttributeError, RuntimeError) as exc:
            flight_log.event(f'{name.upper()} estimator log cleanup: {exc}')


def emergency_stop(scf):
    name = NAMES_BY_URI.get(scf.cf.link_uri, scf.cf.link_uri).upper()
    try:
        scf.cf.loc.send_emergency_stop()
        print(f'Emergency motor stop requested for {name}.', flush=True)
    except Exception as exc:
        print(f'Could not deliver the motor stop to {name}. {exc}', flush=True)
    raise EmergencyStop


def read_keys(scf, terminal, timeout, motor_stop_keys=b'k'):
    readable, _, _ = select.select([terminal], [], [], timeout)
    if not readable:
        return None
    keys = os.read(terminal, 64)
    if any(key in motor_stop_keys for key in keys):
        emergency_stop(scf)
    return keys


def flight_keys(scf, terminal, timeout, formation, flight_log=None, control=None):
    try:
        read = read_keys if control is None else control.read_keys
        keys = read(scf, terminal, timeout)
        if flight_log is not None:
            if keys == b'':
                flight_log.event('Terminal closed')
            else:
                controls = ''.join(chr(key) for key in (keys or b'') if key in b'wasdrfhlp')
                if controls:
                    flight_log.event(f'Keys {controls}')
        return keys
    except EmergencyStop:
        if flight_log is not None:
            flight_log.event('Emergency motor stop requested from keyboard')
        if formation is not None:
            formation.cut_followers()
        raise


def land(scf, ground_z, terminal, formation=None, flight_log=None, control=None):
    print(f'Landing {formation.label if formation else "CF14"}…', flush=True)
    duration = LAND_SECONDS if control is None else control.land_seconds
    if control is not None:
        control.landing()
    if flight_log is not None:
        flight_log.event('Landing requested')
    if scf.is_link_open():
        try:
            scf.cf.high_level_commander.land(ground_z, duration, yaw=None)
        except Exception as exc:
            print(f'Could not deliver the landing command to CF14. {exc}', flush=True)
    if formation is not None:
        formation.land(duration)
    deadline = time.monotonic() + duration + 0.5
    while (scf.is_link_open() or (formation is not None and formation.has_open_link())) and (
        remaining := deadline - time.monotonic()
    ) > 0:
        try:
            timeout = min(remaining, 0.1)
            if terminal is None or flight_keys(scf, terminal, timeout, formation, flight_log, control) == b'':
                terminal = None
                time.sleep(timeout)
        except KeyboardInterrupt:
            continue


def fly(scf, vicon_position, terminal, flip=None, formation=None, flight_log=None, *, control=None):
    cf = scf.cf
    commander = cf.high_level_commander
    takeoff_sent = False
    stopped = False
    yaw = formation.yaw if formation is not None else 0.0
    takeoff_height = TAKEOFF_HEIGHT if control is None else control.takeoff_height
    controls = CONTROLS if control is None else control.description

    def record_waypoint(target, duration):
        if flight_log is not None:
            flight_log.record('waypoint', BODY, target, math.degrees(yaw), f'{duration:.2f} s')

    vicon_position()
    try:
        print(f'Preflight passed. Arming {formation.label if formation else "CF14"}. Press l or Ctrl+C to cancel.',
              flush=True)
        cf.platform.send_arming_request(True)
        if formation is not None:
            formation.arm()
        arm_deadline = time.monotonic() + 1.0
        while scf.is_link_open() and (remaining := arm_deadline - time.monotonic()) > 0:
            keys = flight_keys(scf, terminal, min(remaining, 0.1), formation, flight_log, control)
            if keys == b'' or b'l' in (keys or b''):
                return
        if not scf.is_link_open():
            return
        home_x, home_y, ground_z = vicon_position() if formation is None else formation.launch_position()
        height = takeoff_height
        print(f'Taking off to {height:.2f} m above the start height. {controls}', flush=True)
        takeoff_sent = True
        record_waypoint((home_x, home_y, ground_z + height), TAKEOFF_SECONDS)
        if formation is None:
            commander.takeoff(ground_z + height, TAKEOFF_SECONDS, yaw=yaw)
        else:
            commander.go_to(home_x, home_y, ground_z + height, yaw, TAKEOFF_SECONDS)
            formation.takeoff(ground_z + height, TAKEOFF_SECONDS)
        next_move = time.monotonic() + TAKEOFF_SECONDS + 0.5
        takeoff_check_deadline = next_move + 2.5
        takeoff_settled_since = None
        offset_x = offset_y = 0
        controls_ready = False
        home_requested = False
        at_height_limit = False
        last_flip_key = -math.inf

        while scf.is_link_open():
            timeout = 0.04 if control is not None or (formation is not None and formation.spacing_goals) else 0.1
            keys = flight_keys(scf, terminal, timeout, formation, flight_log, control)
            if keys == b'' or b'l' in (keys or b''):
                return
            if control is not None and control.take_flip_request():
                keys = (keys or b'') + b'p'
                if flight_log is not None:
                    flight_log.event('AVP flip requested')
            if formation is None:
                positions = (vicon_position(),)
            else:
                positions = formation.monitor_spacing(allow_tracking_hold=controls_ready and not formation.spacing_goals)
                if positions is None:
                    continue
            position = positions[0]
            if control is not None:
                control.report(position[2] - ground_z, height, controls_ready)
            if formation is not None and formation.spacing_goals:
                if b'p' in (keys or b''):
                    last_flip_key = time.monotonic()
                formation.advance_flip_spacing(positions)
                continue
            if b'h' in (keys or b''):
                home_requested |= math.hypot(offset_x, offset_y) > 1e-9
                if control is not None:
                    control.pause_motion()
                    home_requested |= not math.isclose(height, takeoff_height)
                if formation is not None:
                    home_requested |= formation.home()
                keys = None
            now = time.monotonic()
            if formation is not None:
                next_move = max(next_move, formation.ready_at)
                if not controls_ready:
                    held = formation.takeoff_held(positions, ground_z + height)
                    if now < next_move or not held:
                        takeoff_settled_since = None
                    elif takeoff_settled_since is None:
                        takeoff_settled_since = now
                    if takeoff_settled_since is None or now - takeoff_settled_since < 0.5:
                        if now >= takeoff_check_deadline:
                            errors = ', '.join(f'{name.upper()} {math.degrees(error):+.1f}°'
                                               for name, error in formation.takeoff_heading_errors().items())
                            raise RuntimeError(
                                'All Crazyflies must settle over their launch pads at the commanded heading. '
                                f'Heading errors are {errors}. Landing.'
                            )
                        continue
            if not controls_ready and now >= next_move:
                print(
                    f'Flight controls ready. Heights {MIN_HEIGHT:g} to {MAX_HEIGHT:g} m above takeoff.',
                    flush=True,
                )
                controls_ready = True
            if b'p' in (keys or b''):
                if flip is not None and control is not None:
                    control.pause_motion()
                fresh_press = now - last_flip_key > 0.35
                last_flip_key = now
                if not fresh_press:
                    continue
                if flip is None:
                    print('Start with --stock-flip to test p on stock firmware.', flush=True)
                elif now < next_move or home_requested:
                    print('Wait for the aircraft to settle before requesting another flip.', flush=True)
                else:
                    target_x = home_x + offset_x
                    target_y = home_y + offset_y
                    measured_height = position[2] - ground_z
                    if formation is None:
                        lowest_clearance = measured_height
                        pad_difference = 0.0
                    else:
                        lowest_clearance = min(point[2] - formation.homes[name][2]
                                               for name, point in zip(formation.names, positions, strict=True))
                        pad_difference = max(0.0, max(home[2] for home in formation.homes.values()) - ground_z)
                    if isinstance(flip, StockFlip) and min(lowest_clearance, height - pad_difference) < MIN_FLIP_HEIGHT:
                        prep_height = max(height, FLIP_PREP_HEIGHT + pad_difference)
                        duration = max(1.4, 3.0 * abs(measured_height - prep_height))
                        print(
                            f'Minimum Vicon clearance above a launch pad is {lowest_clearance:.2f} m. '
                            f'Moving to {prep_height:.2f} m at the current XY target. '
                            'When steady, tap p again to try the flip.',
                            flush=True,
                        )
                        record_waypoint((target_x, target_y, ground_z + prep_height), duration)
                        commander.go_to(target_x, target_y, ground_z + prep_height, yaw, duration)
                        if formation is not None:
                            formation.move((target_x, target_y, ground_z + prep_height), duration)
                        height = prep_height
                        next_move = time.monotonic() + duration + 0.4
                        continue
                    hover_target = (target_x, target_y, ground_z + height)
                    if formation is not None and not formation.prepare_flip(hover_target):
                        continue
                    if formation is not None:
                        landing = formation.run_flip(flip, terminal, ground_z, hover_target)
                    elif isinstance(flip, StockFlip):
                        landing = flip.run(scf, vicon_position, terminal, ground_z, hover_target, flight_log=flight_log)
                    else:
                        landing = flip.run(scf, vicon_position, terminal, ground_z, hover_target)
                    if landing:
                        return
                    last_flip_key = time.monotonic()
                    next_move = last_flip_key + 1.1
                continue
            if now < next_move:
                if control is not None and control.take_interrupt():
                    # A newer command ends this move early. Hold where CF14 is now.
                    home_requested = False
                    offset_x, offset_y = position[0] - home_x, position[1] - home_y
                    height = min(MAX_HEIGHT, max(MIN_HEIGHT, position[2] - ground_z))
                    target = (position[0], position[1], ground_z + height)
                    record_waypoint(target, control.stop_seconds)
                    commander.go_to(*map(float, target), yaw, control.stop_seconds)
                    if formation is not None:
                        formation.move(target, control.stop_seconds)
                    next_move = now + control.stop_seconds + MOVE_SETTLE_SECONDS
                continue
            target_height = height
            if home_requested:
                print('Returning to the takeoff spot…', flush=True)
                x = y = 0
                duration = HOME_SECONDS if control is None else control.home_seconds
                if control is not None:
                    target_height = takeoff_height
                home_requested = False
            else:
                move = next((MOVES[key] for key in reversed(keys or b'') if key in MOVES), None)
                if move is not None:
                    dx, dy, dz = move[0] * HORIZONTAL_STEP, move[1] * HORIZONTAL_STEP, move[2] * VERTICAL_STEP
                    duration = MOVE_SECONDS
                else:
                    step = control.next_step() if control is not None else None
                    if step is None:
                        continue
                    (dx, dy, dz), duration = step
                x, y = offset_x + dx, offset_y + dy
                target_height = min(MAX_HEIGHT, max(MIN_HEIGHT, height + dz))
                if dz and math.isclose(target_height, height):
                    if not at_height_limit:
                        print(f'Height limit reached at {height:g} m above takeoff.', flush=True)
                    at_height_limit = True
                    continue
            target = (
                home_x + x,
                home_y + y,
                ground_z + target_height,
            )
            record_waypoint(target, duration)
            commander.go_to(*target, yaw, duration)
            if formation is not None:
                formation.move(target, duration)
            offset_x, offset_y = x, y
            height = target_height
            at_height_limit = False
            next_move = time.monotonic() + duration + MOVE_SETTLE_SECONDS
    except EmergencyStop:
        stopped = True
    except KeyboardInterrupt:
        if flight_log is not None:
            flight_log.event('Ctrl+C requested landing')
    except Exception as exc:
        if flight_log is not None:
            flight_log.event(str(exc))
        raise
    finally:
        try:
            if takeoff_sent and not stopped:
                land(scf, ground_z, terminal, formation, flight_log, control)
        except EmergencyStop:
            pass
        if formation is not None:
            formation.stop()
        if scf.is_link_open():
            commander.stop()
            cf.platform.send_arming_request(False)
        else:
            raise RuntimeError('Radio link to CF14 was lost. Its final state could not be confirmed.')
        # The radio driver queues commands and discards pending packets when it closes.
        time.sleep(0.15)


def main(argv=None, *, control=None):
    controls = CONTROLS if control is None else control.description
    parser = argparse.ArgumentParser(
        description=f'Fly CF14 with Vicon, optionally with CF2 and CF13 following. Takeoff starts after preflight. {controls}'
    )
    flip_modes = parser.add_mutually_exclusive_group()
    flip_modes.add_argument(
        '--flip', nargs=3, type=float, metavar=('MASS_G', 'NET_Z', 'CEILING_Z'),
        help='enable p for a front flip with the onboard app; net and ceiling are absolute Vicon z coordinates',
    )
    flip_modes.add_argument('--stock-flip', action='store_true', help='enable experimental p front flip with stock firmware')
    checks = parser.add_mutually_exclusive_group()
    checks.add_argument('--check-flip', action='store_true', help='check for the onboard app and exit before flight')
    checks.add_argument('--check-formation', action='store_true', help='check the selected radios, Vicon poses, and estimators on the ground')
    pose_modes = parser.add_mutually_exclusive_group()
    pose_modes.add_argument('--position-only', action='store_true', help='fuse Vicon XYZ after seeding the initial heading')
    pose_modes.add_argument('--full-pose', action='store_true', help='fuse Vicon XYZ and orientation, including in formation')
    for name, slot in FOLLOWER_SLOTS.items():
        parser.add_argument(f'--{name}', action='store_true',
                            help=f'add {name.upper()} as a follower on the measured {slot.clock} o’clock side')
    args = parser.parse_args(argv)
    follower_names = [name for name in FOLLOWER_SLOTS if getattr(args, name)]
    if args.check_formation and not follower_names:
        follower_names = ['cf2']
    if follower_names and args.flip is not None:
        parser.error('use --stock-flip with follower flags for coordinated flips')
    limits = None
    if args.flip is not None:
        mass_g, net_z, ceiling_z = args.flip
        if not all(map(math.isfinite, args.flip)) or mass_g <= 0.0:
            parser.error('--flip expects finite values and a positive Crazyflie mass in grams')
        if ceiling_z - net_z < 1.0:
            parser.error('--flip needs at least 1.0 m between the net and ceiling')
        try:
            limits = struct.pack('<fff', mass_g / 1000.0, net_z, ceiling_z)
        except (OverflowError, struct.error):
            parser.error('--flip values exceed the onboard numeric range')
    if not (args.check_flip or args.check_formation) and not sys.stdin.isatty():
        raise SystemExit('Run cf14_wasd.py from an interactive terminal.')

    cflib.crtp.init_drivers()
    print(f'Connecting to {BODY} at {URI}.', flush=True)
    with ExitStack() as stack:
        flight_log = None
        if not (args.check_flip or args.check_formation):
            flight_log = stack.enter_context(FlightLog())
            flight_log.event(f'Flight arguments: {sys.argv[1:] if argv is None else argv}')
        scf = stack.enter_context(SyncCrazyflie(URI, cf=Crazyflie(rw_cache='./cache')))
        cf = scf.cf
        if args.check_flip:
            with FlipLink(cf.appchannel) as flip:
                flip.check_firmware()
            print('CF14 answered the flip firmware check.', flush=True)
            return
        followers = {}
        stock_flips = {}
        for name in follower_names:
            uri = FOLLOWER_SLOTS[name].uri
            print(f'Connecting to {name} at {uri}.', flush=True)
            followers[name] = stack.enter_context(SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')))
        flip = None
        if limits is not None and not args.check_formation:
            flip = stack.enter_context(FlipLink(cf.appchannel, limits))
            flip.check_firmware()
        elif args.stock_flip and not args.check_formation:
            read = read_keys if control is None else control.read_keys
            flip = stack.enter_context(StockFlip(scf, read, emergency_stop))
            for name, follower in followers.items():
                stock_flips[name] = stack.enter_context(StockFlip(follower, read, emergency_stop))

        xyz_only = args.position_only or (bool(followers) and not args.full_pose)
        send_position_only = Event() if xyz_only else None
        craft = {BODY: cf}
        cf.param.set_value('stabilizer.estimator', '2')
        cf.param.set_value('stabilizer.controller', FlipLink.CONTROLLER if isinstance(flip, FlipLink) else '1')
        for name, follower in followers.items():
            craft[name] = follower.cf
            follower.cf.param.set_value('stabilizer.estimator', '2')
            follower.cf.param.set_value('stabilizer.controller', '1')
        tracks = stack.enter_context(vicon_tracks(craft, send_position_only, flight_log))
        position = tracks[BODY]
        headings = {name: track.yaw() for name, track in tracks.items()}
        for name, track in tracks.items():
            print(f'Vicon {name}: XYZ {format_position(track())}, heading {math.degrees(headings[name]):.1f}°.', flush=True)
        if send_position_only is not None:
            send_position_only.set()
            print('Vicon uses XYZ only. Initial headings come from the captured poses.', flush=True)
        if isinstance(flip, FlipLink):
            flip.check_firmware(active=True)
            print('Flip enabled. Settle into a hover over the net, then tap p once. k cuts the motors.', flush=True)
        failures = []
        for name, craft_cf in craft.items():
            try:
                wait_for_estimator(
                    craft_cf, tracks[name], name, headings[name] if xyz_only else None,
                    max_position_error=0.08 if followers else 0.15,
                )
            except RuntimeError as exc:
                if not args.check_formation:
                    raise
                failures.append(str(exc))
        formation = None
        estimates = {}
        if followers:
            try:
                formation = Formation(followers, tracks, stock_flips, flight_log, estimates=estimates)
            except RuntimeError as exc:
                if not args.check_formation:
                    raise
                failures.append(str(exc))
        if args.check_formation:
            if failures:
                raise RuntimeError('Formation preflight failed. All Crazyflies stayed on the ground.\n' + '\n'.join(failures))
            print('Formation preflight passed. All Crazyflies stayed on the ground.', flush=True)
            return
        for name, craft_cf in craft.items():
            stack.enter_context(log_estimator(craft_cf, name, flight_log, estimates))
        if args.stock_flip:
            flip.verify_params({'stabilizer.controller': '1'})
            for stock in stock_flips.values():
                stock.verify_params({'stabilizer.controller': '1'})
            if formation is not None:
                print(f'Flip setup can move followers to {PREP_SEPARATION:.2f} m from CF14 on their respective sides.', flush=True)
            spacing_hint = ' and widens the formation if needed' if formation is not None else ''
            steering = 'WASD' if control is None else 'the headset'
            print(
                f'Stock flip enabled. Position over the net with {steering}. '
                f'p prepares height if below {MIN_FLIP_HEIGHT:.2f} m{spacing_hint}.',
                flush=True,
            )
        print(f'Preflight complete. Takeoff starts automatically. {controls}', flush=True)
        terminal = sys.stdin.fileno()
        old_settings = termios.tcgetattr(terminal)
        try:
            tty.setcbreak(terminal)
            fly(scf, position, terminal, flip, formation, flight_log, control=control)
        finally:
            termios.tcsetattr(terminal, termios.TCSAFLUSH, old_settings)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit('Cancelled.')
    except (EOFError, RuntimeError) as exc:
        raise SystemExit(str(exc)) from None
