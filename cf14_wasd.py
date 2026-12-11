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

from cf14_formation import CF2_BODY, CF2_URI, Formation
from cf14_stock_flip import FLIP_PREP_HEIGHT, MIN_FLIP_HEIGHT, EmergencyStop, StockFlip


URI = 'radio://0/80/2M/E7E7E7E714'
BODY = 'cf14'
VICON_HOST = '192.168.1.115'
TAKEOFF_HEIGHT = 0.60
TAKEOFF_SECONDS = 4.0
HOME_SECONDS = 3.0
LAND_SECONDS = 4.0
HORIZONTAL_STEP = 0.20
VERTICAL_STEP = 0.15
MOVE_SECONDS = 0.7
MIN_HEIGHT = 0.25
MAX_HEIGHT = 1.50
TRACKING_TIMEOUT = 0.5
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
    def __init__(self, get_sample):
        self.get_sample = get_sample

    def __call__(self, max_age=TRACKING_TIMEOUT):
        return self.get_sample(max_age)[1]

    def yaw(self):
        _, _, (x, y, z, w) = self.get_sample(0.2)
        return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


@contextmanager
def vicon_positions(cf, send_position_only=None, body_name=BODY):
    # Keep forwarding poses during landing and detect stale frames even if Vicon blocks.
    stop = Event()
    ready = Event()
    latest = None
    error = None

    def stream():
        nonlocal latest, error
        quaternion = None
        try:
            mocap = motioncapture.connect('vicon', {'hostname': VICON_HOST})
            while not stop.is_set():
                mocap.waitForNextFrame()
                if stop.is_set():
                    return
                body = mocap.rigidBodies.get(body_name)
                if body is None:
                    continue
                position = tuple(body.position)
                if not all(map(math.isfinite, position)):
                    continue
                if send_position_only is not None and send_position_only.is_set():
                    cf.extpos.send_extpos(*position)
                else:
                    rotation = body.rotation
                    quaternion = (rotation.x, rotation.y, rotation.z, rotation.w)
                    if not all(map(math.isfinite, quaternion)):
                        continue
                    cf.extpos.send_extpose(*position, *quaternion)
                latest = (time.monotonic(), position, quaternion)
                ready.set()
        except Exception as exc:
            error = exc
            ready.set()

    def get_sample(max_age):
        sample = latest
        if error is not None:
            raise RuntimeError(f'Vicon pose stream failed for {body_name}.') from error
        if sample is None or time.monotonic() - sample[0] > max_age:
            raise RuntimeError(f'Vicon tracking is unavailable for {body_name}.')
        return sample

    Thread(target=stream, name='cf14-vicon', daemon=True).start()
    try:
        ready.wait(5.0)
        position = ViconPosition(get_sample)
        position()
        yield position
    finally:
        stop.set()


def wait_for_estimator(cf, vicon_position):
    cf.param.set_value('kalman.resetEstimation', '1')
    time.sleep(0.1)
    cf.param.set_value('kalman.resetEstimation', '0')

    variances = ('kalman.varPX', 'kalman.varPY', 'kalman.varPZ')
    coordinates = ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z')
    config = LogConfig('CF14 estimator', 200)
    for name in variances + coordinates:
        config.add_variable(name, 'float')
    samples = Queue()
    config.data_received_cb.add_callback(lambda timestamp, data, log: samples.put(data))
    cf.log.add_config(config)
    config.start()
    history = deque(maxlen=10)
    deadline = time.monotonic() + 8.0
    try:
        while time.monotonic() < deadline:
            vicon = vicon_position()
            try:
                data = samples.get(timeout=0.1)
            except Empty:
                continue
            variance = tuple(data[name] for name in variances)
            if not all(map(math.isfinite, variance)):
                continue
            history.append(variance)
            if len(history) == history.maxlen and all(
                max(axis) - min(axis) < 0.001 for axis in zip(*history)
            ):
                estimate = tuple(data[name] for name in coordinates)
                if math.dist(estimate, vicon) < 0.15:
                    return
        raise RuntimeError('CF14 estimator did not settle near the Vicon position.')
    finally:
        config.delete()


def emergency_stop(scf):
    scf.cf.loc.send_emergency_stop()
    print('Emergency motor stop requested for CF14.', flush=True)
    raise EmergencyStop


def read_keys(scf, terminal, timeout):
    readable, _, _ = select.select([terminal], [], [], timeout)
    if not readable:
        return None
    keys = os.read(terminal, 64)
    if b'k' in keys:
        emergency_stop(scf)
    return keys


def flight_keys(scf, terminal, timeout, formation):
    try:
        return read_keys(scf, terminal, timeout)
    except EmergencyStop:
        if formation is not None:
            formation.cut_follower()
        raise


def land(scf, ground_z, terminal, formation=None):
    print('Landing CF14 and CF2…' if formation else 'Landing CF14…', flush=True)
    if scf.is_link_open():
        try:
            scf.cf.high_level_commander.land(ground_z, LAND_SECONDS, yaw=None)
        except Exception as exc:
            print(f'Could not deliver the landing command to CF14. {exc}', flush=True)
    if formation is not None:
        try:
            formation.land(LAND_SECONDS)
        except Exception as exc:
            print(f'Could not deliver the landing command to CF2. {exc}', flush=True)
    deadline = time.monotonic() + LAND_SECONDS + 0.5
    while (scf.is_link_open() or (formation is not None and formation.follower.is_link_open())) and (
        remaining := deadline - time.monotonic()
    ) > 0:
        try:
            timeout = min(remaining, 0.1)
            if terminal is None or flight_keys(scf, terminal, timeout, formation) == b'':
                terminal = None
                time.sleep(timeout)
        except KeyboardInterrupt:
            continue


def fly(scf, vicon_position, terminal, flip=None, formation=None):
    cf = scf.cf
    commander = cf.high_level_commander
    takeoff_sent = False
    stopped = False
    yaw = formation.yaw if formation is not None else 0.0
    vicon_position()
    try:
        print('Preflight passed. Arming CF14. Press l or Ctrl+C to cancel.', flush=True)
        cf.platform.send_arming_request(True)
        if formation is not None:
            formation.arm()
        arm_deadline = time.monotonic() + 1.0
        while scf.is_link_open() and (remaining := arm_deadline - time.monotonic()) > 0:
            keys = flight_keys(scf, terminal, min(remaining, 0.1), formation)
            if keys == b'' or b'l' in (keys or b''):
                return
        if not scf.is_link_open():
            return
        home_x, home_y, ground_z = vicon_position()
        height = TAKEOFF_HEIGHT
        print(f'Taking off to {height:.2f} m above the start height. {CONTROLS}', flush=True)
        if formation is not None:
            formation.check_link()
            formation.follower_position(0.2)
        takeoff_sent = True
        commander.takeoff(ground_z + height, TAKEOFF_SECONDS, yaw=yaw)
        if formation is not None:
            formation.takeoff(ground_z + height, TAKEOFF_SECONDS)
        next_move = time.monotonic() + TAKEOFF_SECONDS + 0.5
        offset_x = offset_y = 0
        controls_ready = False
        home_requested = False
        at_height_limit = False
        last_flip_key = -math.inf

        while scf.is_link_open():
            keys = flight_keys(scf, terminal, 0.1, formation)
            if keys == b'' or b'l' in (keys or b''):
                return
            position = vicon_position()
            if b'h' in (keys or b''):
                home_requested = (offset_x, offset_y) != (0, 0)
                if formation is not None:
                    formation.home()
                keys = None
            now = time.monotonic()
            if formation is not None and (controls_ready or now >= next_move):
                formation.follow(position)
            if b'p' in (keys or b''):
                fresh_press = now - last_flip_key > 0.35
                last_flip_key = now
                if not fresh_press:
                    continue
                if flip is None:
                    print('Start with --stock-flip to test p on stock firmware.', flush=True)
                elif now < next_move or home_requested:
                    print('Wait for CF14 to settle before pressing p.', flush=True)
                else:
                    target_x = home_x + offset_x * HORIZONTAL_STEP
                    target_y = home_y + offset_y * HORIZONTAL_STEP
                    measured_height = position[2] - ground_z
                    spacing_ready = formation is None or formation.prepare_flip()
                    follower_ground = formation.ground_z if formation is not None else ground_z
                    minimum = MIN_FLIP_HEIGHT + max(0.0, follower_ground - ground_z)
                    if isinstance(flip, StockFlip) and min(measured_height, height) < minimum:
                        prep_height = FLIP_PREP_HEIGHT + max(0.0, follower_ground - ground_z)
                        duration = max(1.4, 3.0 * abs(measured_height - prep_height))
                        print(
                            f'Vicon reads {measured_height:.2f} m above launch. '
                            f'Moving to {prep_height:.2f} m at the current XY target. '
                            'When steady, tap p again to try the flip.',
                            flush=True,
                        )
                        commander.go_to(target_x, target_y, ground_z + prep_height, yaw, duration)
                        height = prep_height
                        next_move = time.monotonic() + duration + 0.4
                        continue
                    if not spacing_ready:
                        continue
                    hover_target = (target_x, target_y, ground_z + height)
                    landing = (
                        flip.run(scf, vicon_position, terminal, ground_z, hover_target)
                        if formation is None else formation.run_flip(flip, terminal, ground_z, hover_target)
                    )
                    if landing:
                        return
                    last_flip_key = time.monotonic()
                    next_move = last_flip_key + 1.1
                continue
            if now < next_move:
                continue
            if not controls_ready:
                print(
                    f'Flight controls ready. Heights {MIN_HEIGHT:g} to {MAX_HEIGHT:g} m above takeoff.',
                    flush=True,
                )
                controls_ready = True
            target_height = height
            if home_requested:
                print('Returning to the takeoff spot…', flush=True)
                x = y = 0
                duration = HOME_SECONDS
                home_requested = False
            else:
                move = next((MOVES[key] for key in reversed(keys or b'') if key in MOVES), None)
                if move is None:
                    continue
                x, y = offset_x + move[0], offset_y + move[1]
                target_height = min(MAX_HEIGHT, max(MIN_HEIGHT, height + move[2] * VERTICAL_STEP))
                if move[2] and math.isclose(target_height, height):
                    if not at_height_limit:
                        print(f'Height limit reached at {height:g} m above takeoff.', flush=True)
                    at_height_limit = True
                    continue
                duration = MOVE_SECONDS
            commander.go_to(
                home_x + x * HORIZONTAL_STEP,
                home_y + y * HORIZONTAL_STEP,
                ground_z + target_height,
                yaw,
                duration,
            )
            offset_x, offset_y = x, y
            height = target_height
            at_height_limit = False
            next_move = time.monotonic() + duration + 0.1
    except EmergencyStop:
        stopped = True
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if takeoff_sent and not stopped:
                land(scf, ground_z, terminal, formation)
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


def main():
    parser = argparse.ArgumentParser(
        description=f'Fly CF14 with Vicon, optionally with CF2 following. Takeoff starts after preflight. {CONTROLS}'
    )
    flip_modes = parser.add_mutually_exclusive_group()
    flip_modes.add_argument(
        '--flip', nargs=3, type=float, metavar=('MASS_G', 'NET_Z', 'CEILING_Z'),
        help='enable p for a front flip with the onboard app; net and ceiling are absolute Vicon z coordinates',
    )
    flip_modes.add_argument('--stock-flip', action='store_true', help='enable experimental p front flip with stock firmware')
    parser.add_argument('--check-flip', action='store_true', help='check for the onboard app and exit before flight')
    parser.add_argument('--position-only', action='store_true', help='use only Vicon position after heading initializes')
    parser.add_argument('--cf2', action='store_true', help='add CF2 as a follower on the measured 12 o’clock side')
    args = parser.parse_args()
    if args.cf2 and args.flip is not None:
        parser.error('use --cf2 --stock-flip for the coordinated pair flip')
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
    if not args.check_flip and not sys.stdin.isatty():
        raise SystemExit('Run cf14_wasd.py from an interactive terminal.')

    cflib.crtp.init_drivers()
    print(f'Connecting to {BODY} at {URI}.', flush=True)
    with ExitStack() as stack:
        scf = stack.enter_context(SyncCrazyflie(URI, cf=Crazyflie(rw_cache='./cache')))
        cf = scf.cf
        if args.check_flip:
            with FlipLink(cf.appchannel) as flip:
                flip.check_firmware()
            print('CF14 answered the flip firmware check.', flush=True)
            return
        follower = None
        follower_flip = None
        if args.cf2:
            print(f'Connecting to {CF2_BODY} at {CF2_URI}.', flush=True)
            follower = stack.enter_context(SyncCrazyflie(CF2_URI, cf=Crazyflie(rw_cache='./cache')))
        flip = None
        if limits is not None:
            flip = stack.enter_context(FlipLink(cf.appchannel, limits))
            flip.check_firmware()
        elif args.stock_flip:
            flip = stack.enter_context(StockFlip(scf, read_keys, emergency_stop))
            if follower is not None:
                follower_flip = stack.enter_context(StockFlip(follower, read_keys, emergency_stop))

        send_position_only = Event() if args.position_only else None
        position = stack.enter_context(vicon_positions(cf, send_position_only))
        cf.param.set_value('stabilizer.estimator', '2')
        cf.param.set_value('stabilizer.controller', FlipLink.CONTROLLER if limits is not None else '1')
        if follower is not None:
            follower_position = stack.enter_context(vicon_positions(follower.cf, send_position_only, CF2_BODY))
            follower.cf.param.set_value('stabilizer.estimator', '2')
            follower.cf.param.set_value('stabilizer.controller', '1')
        if limits is not None:
            flip.check_firmware(active=True)
            print('Flip enabled. Settle into a hover over the net, then tap p once. k cuts the motors.', flush=True)
        print(f'Takeoff starts automatically after Vicon preflight. {CONTROLS}', flush=True)
        wait_for_estimator(cf, position)
        formation = None
        if follower is not None:
            wait_for_estimator(follower.cf, follower_position)
            formation = Formation(position, follower, follower_position, follower_flip)
        if send_position_only is not None:
            send_position_only.set()
            print('Initial pose acquired. Vicon will send position only during flight.', flush=True)
        if args.stock_flip:
            flip.verify_params({'stabilizer.controller': '1'})
            if follower_flip is not None:
                follower_flip.verify_params({'stabilizer.controller': '1'})
            print(
                f'Stock flip enabled. Position over the net with WASD. '
                f'p prepares height if below {MIN_FLIP_HEIGHT:.2f} m and widens the pair if needed.',
                flush=True,
            )
        terminal = sys.stdin.fileno()
        old_settings = termios.tcgetattr(terminal)
        try:
            tty.setcbreak(terminal)
            fly(scf, position, terminal, flip, formation)
        finally:
            termios.tcsetattr(terminal, termios.TCSAFLUSH, old_settings)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit('Cancelled.')
    except (EOFError, RuntimeError) as exc:
        raise SystemExit(str(exc)) from None
