"""avp_swarm_v2.py, flown by the Flight tab of Swarm LINK Lab on the Apple Vision Pro.

The headset POSTs {"gesture": ...} to port 5050 while a gesture is held:
    thumbs up      Up           thumbs down    Down
    index pinch    RollLeft     middle pinch   RollRight
    point forward  Forward      peace sign     Backward
    anything else  Hover
    both hands, index tips and thumb tips together for 1 s    Flip (once)

Home, Land and anything you ask LINK by voice arrive as commands. They run one after another:
    {"type": "voice_command", "id": 1, "command": "move", "direction": "left", "distance": 0.2}
    directions: left right forward back up down, in meters, optionally with "speed" in m/s
    other commands: home, land, flip, hover (drops whatever is running), stop_motors (THE DRONES FALL), status
    with "now": true a command replaces whatever is running instead of waiting for it
A hand gesture takes over from a running move or home.

    python avp_swarm_v3.py --listen-test    only print what the headset sends; no radio, no Vicon, nothing flies
    python avp_swarm_v3.py                  fly the drones
    python avp_swarm_v3.py --flip           fly the drones, and let the headset flip CF14

Without --flip, gestures fly like in v2. A flip is the stock-firmware front flip
from cf14_stock_flip.py. The followers move out to flip_spread on each side and wait there until CF14 is done. It needs
the free space and net described in firmware/cf14_flip/README.md. That flip has been tried in simulation only.
"""
import argparse
import logging
import math
import os
import socket
import time
import select
import sys
import termios
import tty
from contextlib import ExitStack
from collections import deque
from threading import Lock, Thread

import motioncapture
from hyunlabutils.mocap_thread import MocapThread
from flask import jsonify, request
from hyunlabutils.avp import AVP

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.syncLogger import SyncLogger
from cflib.crazyflie.swarm import CachedCfFactory
from cflib.crazyflie.swarm import Swarm
from cflib.crazyflie.log import LogConfig

mocap_system_type = 'vicon'
host_name = '192.168.1.115'

parser = argparse.ArgumentParser()
parser.add_argument('--voice', action='store_true', help='Enable voice_command HTTP overrides such as land.')
parser.add_argument('--listen-test', action='store_true',
                    help='Print the commands the headset sends, without radio, Vicon or drones.')
parser.add_argument('--flip', action='store_true', help='Let the headset Flip command do a CF14 front flip.')
args = parser.parse_args()


class HeadsetAVP(AVP):
    """v2's receiver, plus Hover and commands. Prints a gesture when it changes, not on every message (about 10 a second)."""

    gestures = {'Up', 'Down', 'RollLeft', 'RollRight', 'Forward', 'Backward'}
    directions = {'left': (-1, 0, 0), 'right': (1, 0, 0), 'forward': (0, 1, 0), 'back': (0, -1, 0), 'up': (0, 0, 1), 'down': (0, 0, -1)}
    max_distance = 3.0     # longer moves are refused: "20" may have been 20 cm
    max_speed = 1.0
    min_height = 0.5       # a "down" command stops here; the followers fly 0.4 m lower
    home_duration = 4.0

    received = None
    sender = None
    flip_requested = False
    flip_allowed = False
    stop_requested = False
    flying = False
    home = None
    last_id = 0
    target = None          # where the commands accepted so far will end
    interrupted = False

    def __init__(self, *arguments, **options):
        self.lock = Lock()
        self.queue = deque()
        super().__init__(*arguments, **options)

    def index(self):
        self.sender = request.remote_addr
        payload = request.get_json(force=True, silent=True)
        if isinstance(payload, dict) and payload.get('type') == 'voice_command' and 'id' in payload:
            with self.lock:
                ok, message = self.command(payload)
                height = round(self.leader_position[2], 2)
            print(f'[{time.strftime("%H:%M:%S")}] Headset: {message}', flush=True)
            return jsonify(ok=ok, message=message, height=height)
        if not isinstance(payload, dict) or not isinstance(payload.get('gesture'), str):
            return super().index()   # voice commands without an id, handled as in v2

        command, now = payload['gesture'], time.time()
        if command != self.received or now - self.last_updated > 2:
            print(f'[{time.strftime("%H:%M:%S")}] Headset: {command}', flush=True)
            # Here, because one flip arrives as several Flip messages in a row.
            self.flip_requested = self.flip_requested or command == 'Flip'
        self.received = command
        self.gesture = command if command in self.gestures else ''   # anything else hovers
        self.last_updated = now
        return 'ok', 200

    def command(self, payload):
        """Accepts or refuses one command. Returns (ok, what to tell the user)."""
        name, now = payload.get('command'), payload.get('now') is True
        # These work at any time, and twice does no harm.
        if name == 'stop_motors':
            self.stop_requested = True
            return True, 'STOP MOTORS'
        if name == 'land' and now:
            self.land_requested = True
            return True, 'land now'
        if name == 'hover':
            self.drop_commands()
            if isinstance(payload['id'], int):
                self.last_id = max(self.last_id, payload['id'])   # a move sent before this but arriving later doesn't start
            return True, 'hover'
        if name == 'status':
            return True, 'flying' if self.flying else 'not flying'

        if name not in ('move', 'home', 'land', 'flip'):
            return False, f'unknown command {name!r}'
        try:
            number = int(payload['id'])
        except (TypeError, ValueError):
            return False, 'the id must be a number'
        if number <= self.last_id:
            return True, f'{name} (already received)'   # sent again because our answer got lost
        if not self.flying or self.land_requested:
            return False, f'{name} refused: not flying'
        if name == 'flip' and not self.flip_allowed:
            return False, 'flip refused: start the script with --flip to allow it'

        if now:
            self.drop_commands()
        message = name
        if name == 'move':
            direction = payload.get('direction')
            try:
                distance, speed = float(payload.get('distance')), float(payload.get('speed') or 0.5)
            except (TypeError, ValueError):
                distance = speed = math.nan
            if direction not in self.directions or not distance > 0 or not speed > 0:
                return False, f'move refused: direction {direction!r}, distance {payload.get("distance")!r}'
            if distance > self.max_distance:
                return False, f'move refused: {distance:g} m is more than {self.max_distance:g} m at once'
            start = self.target or self.leader_position
            x, y, z = (a + distance * b for a, b in zip(start, self.directions[direction]))
            message = f'move {direction} {distance:.2f} m'
            if direction in ('up', 'down'):
                limited = min(max(z, min(start[2], self.min_height)), max(start[2], self.max_height - 0.3))
                if abs(limited - z) > 0.01:
                    message += f', limited to a height of {limited:.2f} m'
                z = limited
            # go_to eases in and out, so this is about the top speed.
            self.target = (x, y, z)
            self.queue.append((self.target, max(1.0, 2 * distance / min(speed, self.max_speed))))
        elif name == 'home':
            self.go_home()
        else:
            self.queue.append((name,))
        self.last_id = number
        return True, message + (' now' if now else '')

    def go_home(self):
        self.target = self.home
        self.queue.append((self.home, self.home_duration))

    def drop_commands(self):
        self.queue.clear()
        self.target = None
        self.interrupted = True

    def next_command(self):
        with self.lock:
            self.interrupted = False
            if self.queue:
                return self.queue.popleft()
            self.target = None
            return None

    def is_steering(self):
        return self.gesture in self.gestures and time.time() - self.last_updated < 0.5


# Flask otherwise prints a line for every message.
logging.getLogger('werkzeug').setLevel(logging.ERROR)


def listen_test():
    """Receive with the same code that flies, and only print."""
    port = int(os.getenv('PORT', '5050'))
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        if probe.connect_ex(('127.0.0.1', port)) == 0:
            raise SystemExit(f'Port {port} is already in use. Close the other script first.')
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
            route.connect((host_name, 9))   # sends nothing; asks which of this PC's addresses faces the lab network
            address = route.getsockname()[0]
    except OSError:
        address = "this PC's IP address"

    receiver = HeadsetAVP(None, max_height=6.0)
    receiver.leader_position = receiver.home = (0.0, 0.0, 1.2)
    receiver.flying = receiver.flip_allowed = True   # only pretending
    print('LISTEN TEST: printing commands only. No radio, no Vicon, nothing will fly.')
    print(f'In the headset: Flight tab, address {address}:{port}, Connect. Ctrl-C quits.', flush=True)
    connected = False
    try:
        while True:
            time.sleep(0.1)
            silent = time.time() - receiver.last_updated > 2
            with receiver.lock:
                receiver.drop_commands()
                receiver.land_requested = False
            if not connected and not silent:
                connected = True
                print(f'Connected: {receiver.sender}', flush=True)
            elif connected and silent:
                connected = False
                print('No messages for 2 s. Waiting for the headset...', flush=True)
    except KeyboardInterrupt:
        print('\nDone.', flush=True)
        os._exit(0)   # the web server thread would keep the script alive


if args.listen_test:
    listen_test()

leader_takeoff_height = 1.2
leader_takeoff_duration = 4.0
landing_height = 0.05
landing_duration = 10.0
avp_max_height = leader_takeoff_height * 5
avp_backward_multiplier = 1.3

L =  'radio://0/80/2M/E7E7E7E714'
F2 = 'radio://0/80/2M/E7E7E7E709'   # c, 12 o'clock
F3 = 'radio://0/80/2M/E7E7E7E709'   # cf2
F4 = 'radio://0/80/2M/E7E7E7E713'   # cf13, 6 o'clock

uris = (
    L,
    # F2,
    F3,
    F4,
)

mocap_threads = {
    L:  [MocapThread(mocap_system_type, host_name, 'cf14')],
    # F2: [MocapThread(mocap_system_type, host_name, 'cf2')],
    F3: [MocapThread(mocap_system_type, host_name, 'cf2')],
    F4: [MocapThread(mocap_system_type, host_name, 'cf13')],
}

formation = {
    L:  [(0.0, 0.0, 0.0)],
    # F2: [(0.0,  0.4, -0.4)],  #  at 12 o'clock
    F3: [(0.0,  0.4, -0.4)],  # cf2 at 12 o'clock
    F4: [(0.0, -0.4, -0.4)],  # cf13 at 6 o'clock
}

# colors = {
#     L:  [0x00007F00],
#     # F1: [0x00000000],
#     F2: [0x007F007F],
#     F3: [0x007F007F],
#     F4: [0x007F007F],
# }

# During a flip the followers wait this far to each side of CF14 (they normally fly 0.4 m away).
flip_spread = 1.0
flip_settle = 1.0

landing = False
flight_started = False
formation_paused = False
stop_everyone = False
landing_reason = ""
latest_leader_position = None
avp = None

cflib.crtp.init_drivers()

def body_name_for_uri(uri):
    return mocap_threads[uri][0].body_name

def wait_for_vicon_bodies(timeout=20.0):
    required_names = {thread[0].body_name for thread in mocap_threads.values()}
    print(f'Checking Vicon for bodies: {sorted(required_names)}')

    mc = motioncapture.connect(mocap_system_type, {'hostname': host_name})
    start = time.time()

    while time.time() - start < timeout:
        mc.waitForNextFrame()
        visible_names = set(mc.rigidBodies.keys())
        missing_names = required_names - visible_names

        if not missing_names:
            print('All Vicon bodies visible.')
            return True

        print(f'Visible Vicon bodies: {sorted(visible_names)}')
        print(f'Missing Vicon bodies: {sorted(missing_names)}')
        time.sleep(0.5)

    return False

def reset_estimator_with_timeout(cf, timeout=8.0):
    cf.param.set_value('kalman.resetEstimation', '1')
    time.sleep(0.1)
    cf.param.set_value('kalman.resetEstimation', '0')

    log_config = LogConfig(name='Kalman Variance', period_in_ms=500)
    log_config.add_variable('kalman.varPX', 'float')
    log_config.add_variable('kalman.varPY', 'float')
    log_config.add_variable('kalman.varPZ', 'float')

    var_x_history = [1000] * 10
    var_y_history = [1000] * 10
    var_z_history = [1000] * 10
    start = time.time()

    with SyncLogger(cf, log_config) as logger:
        for log_entry in logger:
            data = log_entry[1]
            var_x_history.append(data['kalman.varPX'])
            var_x_history.pop(0)
            var_y_history.append(data['kalman.varPY'])
            var_y_history.pop(0)
            var_z_history.append(data['kalman.varPZ'])
            var_z_history.pop(0)

            dx = max(var_x_history) - min(var_x_history)
            dy = max(var_y_history) - min(var_y_history)
            dz = max(var_z_history) - min(var_z_history)

            if dx < 0.001 and dy < 0.001 and dz < 0.001:
                return True

            if time.time() - start > timeout:
                return False

def init(scf: SyncCrazyflie):
    cf = scf.cf
    body_name = body_name_for_uri(cf.link_uri)
    print(f'Initializing {cf.link_uri} / {body_name}...')

    # Set parameters
    cf.param.set_value('stabilizer.estimator', '2')
    cf.param.set_value('stabilizer.controller', '1') # 1: PID, 2: Mellinger, 5: Lee

    if cf.link_uri == L:
        cf.param.set_value('colorLedBot.wrgb8888', 0x007F007F)

    if not reset_estimator_with_timeout(cf):
        raise RuntimeError(f'Estimator did not settle for {cf.link_uri} / {body_name}')

    print(f'Estimator ready for {cf.link_uri} / {body_name}')

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

def get_into_formation(scf: SyncCrazyflie, leader_position: tuple, relative_position: tuple):
    cf = scf.cf

    if cf.link_uri != L:
        cf.commander.send_position_setpoint(
            leader_position[0] + relative_position[0],
            leader_position[1] + relative_position[1],
            leader_position[2] + relative_position[2],
            0.0
        )

class EmergencyStop(Exception):
    pass


if args.flip:
    # Its EmergencyStop replaces the one above, so both scripts mean the same exception.
    from cf14_stock_flip import FLIP_PREP_HEIGHT, MIN_PAIR_SEPARATION, PAIR_ABORT_SEPARATION, EmergencyStop, StockFlip


def read_key(timeout=0.1):
    readable, _, _ = select.select([sys.stdin], [], [], timeout)
    if avp is not None and avp.stop_requested:
        raise EmergencyStop
    if readable:
        key = sys.stdin.read(1)
        if key == 's':
            raise EmergencyStop
        return key
    return None


def wait_with_emergency_stop(duration):
    deadline = time.monotonic() + duration
    while (remaining := deadline - time.monotonic()) > 0:
        read_key(min(0.1, remaining))

class ViconWatch(Thread):
    """Remembers where Vicon last saw each body, for the checks around a flip."""

    def __init__(self):
        super().__init__(daemon=True)
        self.seen = {}
        self.start()

    def run(self):
        mc = motioncapture.connect(mocap_system_type, {'hostname': host_name})
        while True:
            mc.waitForNextFrame()
            now = time.monotonic()
            for name, obj in mc.rigidBodies.items():
                position = tuple(float(value) for value in obj.position)
                if all(map(math.isfinite, position)):
                    self.seen[name] = (now, position)

    def position(self, uri, max_age=0.2):
        name = body_name_for_uri(uri)
        stamp, position = self.seen.get(name, (-math.inf, None))
        if time.monotonic() - stamp > max_age:
            raise RuntimeError(f'Vicon lost {name}.')
        return position


def cut_leader(scf):
    scf.cf.loc.send_emergency_stop()
    raise EmergencyStop


def flip_keys(scf, terminal, timeout):
    """Keyboard during a flip, as cf14_stock_flip expects it: l lands, s (or its own k) stops all motors.
    The headset's land and stop_motors count as those keys."""
    global stop_everyone
    keys = os.read(terminal, 64) if select.select([terminal], [], [], timeout)[0] else None
    if avp.stop_requested or b's' in (keys or b'') or b'k' in (keys or b''):
        stop_everyone = True
        cut_leader(scf)
    return b'l' if avp.land_requested else keys


def wait_or_land(duration):
    """Waits; returns True as soon as l is pressed or the headset says land."""
    deadline = time.monotonic() + duration
    while (remaining := deadline - time.monotonic()) > 0:
        if read_key(min(0.1, remaining)) == 'l' or avp.land_requested:
            return True
    return False


def fly_leader(leader_cf, target, duration):
    """Flies CF14 to a point while the followers keep following. Landing, hover or a new hand gesture ends it early.
    Returns a key pressed meanwhile."""
    avp.paused = True
    time.sleep(0.05)   # lets a velocity command that is just being sent go first
    leader_cf.commander.send_notify_setpoint_stop()
    leader_cf.high_level_commander.go_to(*target, 0.0, duration, relative=False)
    key, steering = None, avp.is_steering()
    deadline = time.monotonic() + duration + 1.0   # the drone trails the plan a little
    while (remaining := deadline - time.monotonic()) > 0 and key is None and not avp.land_requested and not avp.interrupted:
        key = read_key(min(0.05, remaining))
        if avp.is_steering() and not steering:
            print('A hand gesture takes over.', flush=True)
            with avp.lock:
                avp.drop_commands()
        steering = avp.is_steering()
    avp.paused = False
    return key


def flip_leader(swarm, avp, flipper, vicon, ground_z):
    """Clears the space around CF14, flips it, and forms up again. Returns why to land, or None to fly on."""
    global formation_paused
    followers = [uri for uri in formation if uri != L]

    def move(uri, target, duration):
        cf = swarm._cfs[uri].cf
        cf.commander.send_notify_setpoint_stop()
        cf.high_level_commander.go_to(*target, 0.0, duration)

    def spots(center, spread=None):
        """Where each follower belongs around CF14; with `spread`, that far out to its own side."""
        result = {}
        for uri in followers:
            dx, dy, dz = formation[uri][0]
            result[uri] = (center[0] + dx, center[1] + (math.copysign(spread, dy) if spread else dy), max(0.05, center[2] + dz))
        return result

    def leader_position(max_age=0.2):
        """CF14 from Vicon. Raises, which ends the flip, when a follower is too close."""
        position = vicon.position(L, max_age)
        for uri in followers:
            if math.dist(position[:2], vicon.position(uri, 0.5)[:2]) < PAIR_ABORT_SEPARATION:
                raise RuntimeError(f'{body_name_for_uri(uri)} is too close to CF14.')
        return position

    avp.paused = True
    time.sleep(0.05)   # lets a velocity command that is just being sent go first
    try:
        x, y, z = vicon.position(L)
        for uri in followers:
            vicon.position(uri)
    except RuntimeError as exc:
        print(f'Flip refused. {exc}', flush=True)
        avp.paused = False
        return None

    target = (x, y, max(z, ground_z + FLIP_PREP_HEIGHT))
    away = spots(target, flip_spread)
    duration = max(2.5, 3.0 * (target[2] - z))
    print(f'Flip: followers move out to {flip_spread:.1f} m, then CF14 flips. l lands, s stops all motors.', flush=True)
    formation_paused = True
    time.sleep(0.05)
    move(L, target, duration)
    for uri, spot in away.items():
        move(uri, spot, duration)
    if wait_or_land(duration + flip_settle):
        return 'keyboard'

    try:
        center = leader_position()
        for uri, spot in away.items():
            position = vicon.position(uri)
            if math.dist(position, spot) > 0.15 or math.dist(position[:2], center[:2]) < MIN_PAIR_SEPARATION:
                raise RuntimeError(f'{body_name_for_uri(uri)} is not in its waiting spot.')
        if flipper.run(swarm._cfs[L], leader_position, sys.stdin.fileno(), ground_z, target):
            return 'keyboard or unfinished flip'
    except RuntimeError as exc:
        print(f'Flip refused. {exc}', flush=True)
    except EmergencyStop:
        if stop_everyone:
            raise
        # The followers are fine; their formation stays paused so they don't chase CF14 down.
        return 'flip failed, CF14 motors are off'

    print('Forming up again.', flush=True)
    for uri, spot in spots(target).items():
        move(uri, spot, duration)
    if wait_or_land(duration + 0.3):
        return 'keyboard'
    formation_paused = False
    avp.flip_requested = False   # a Flip sent meanwhile doesn't count
    avp.paused = False
    return None


def close_mocap_threads():
    for mocap_thread in mocap_threads.values():
        mocap_thread[0].close()

def check_radio_links():
    print('Checking Crazyradio links...')
    for uri in uris:
        print(f'  {uri} ... ', end='', flush=True)
        try:
            with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')):
                pass
            print('ok')
        except Exception as exc:
            print(f'failed: {exc}')
            return False
    return True

if not check_radio_links():
    close_mocap_threads()
    raise SystemExit('Radio preflight failed. Check the failed URI, drone power, address, channel, and battery.')

if not wait_for_vicon_bodies():
    close_mocap_threads()
    raise SystemExit('Vicon preflight failed. Make sure all required rigid bodies are visible.')

with Swarm(uris, factory=CachedCfFactory(rw_cache='./cache')) as swarm, ExitStack() as flip_setup:
    flipper = None
    if args.flip:
        vicon = ViconWatch()
        try:
            # Also proves, on the ground, that CF14's firmware has what the flip needs.
            flipper = flip_setup.enter_context(StockFlip(swarm._cfs[L], flip_keys, cut_leader))
        except RuntimeError as exc:
            close_mocap_threads()
            raise SystemExit(f'Flip setup failed. {exc} Without --flip everything else still works.')

    # Start sending mocap data to the Crazyflies
    swarm.parallel_safe(lambda scf, mocap_thread: setattr(mocap_thread, 'cf', scf.cf), args_dict=mocap_threads)

    swarm.parallel_safe(init)

    leader_cf: Crazyflie = swarm._cfs[L].cf

    avp = HeadsetAVP(
        leader_cf,
        max_height=avp_max_height,
        backward_multiplier=avp_backward_multiplier,
        enable_voice_commands=args.voice
    )

    # Log leader position
    logconf = LogConfig('', 200)
    logconf.add_variable('stateEstimate.x', 'float')
    logconf.add_variable('stateEstimate.y', 'float')
    logconf.add_variable('stateEstimate.z', 'float')
    leader_cf.log.add_config(logconf)

    def log_cb(timestamp, data, logconf: LogConfig):
        global landing, landing_reason, latest_leader_position
        if flight_started and data['stateEstimate.z'] >= avp_max_height:
            landing_reason = f"height cap reached at z={data['stateEstimate.z']:.2f}"
            landing = True

        leader_position = (data['stateEstimate.x'], data['stateEstimate.y'], data['stateEstimate.z'])
        latest_leader_position = leader_position
        avp.update_leader_position(leader_position)
        for uri, relative_positions in formation.items():
            if uri == L or formation_paused:
                continue

            relative_position = relative_positions[0]
            target_z = max(0.05, leader_position[2] + relative_position[2])
            swarm._cfs[uri].cf.commander.send_position_setpoint(
                leader_position[0] + relative_position[0],
                leader_position[1] + relative_position[1],
                target_z,
                0.0
            )
    logconf.data_received_cb.add_callback(log_cb)
    logconf.start()
    logconf_running = True

    old_terminal_settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        if flipper is not None:
            ground_z = vicon.position(L, 1.0)[2]
        read_key(0)   # a stop sent before take-off
        print(f'Taking off to {leader_takeoff_height:.2f} m. Press s for emergency motor stop.')
        leader_cf.high_level_commander.takeoff(leader_takeoff_height, leader_takeoff_duration)
        wait_with_emergency_stop(leader_takeoff_duration)

        if latest_leader_position is None:
            raise SystemExit('Could not capture leader home position.')

        avp.home = latest_leader_position
        print(f'Home position saved: x={avp.home[0]:.2f}, y={avp.home[1]:.2f}, z={avp.home[2]:.2f}')
        flight_started = True
        avp.flip_allowed = flipper is not None
        avp.flying = True
        avp.flip_requested = False   # only a Flip sent in flight counts
        avp.open()
        print('AVP formation control active. Press h for home, l to land, or s for emergency motor stop.')
        if args.voice:
            print('Voice command override enabled.')

        while not landing:
            if avp.land_requested:
                print('Landing requested from the headset.')
                landing_reason = 'headset'
                landing = True
                continue

            if avp.home_requested:   # sent without an id, with --voice
                avp.home_requested = False
                with avp.lock:
                    avp.drop_commands()
                    avp.go_home()

            if avp.flip_requested:
                avp.flip_requested = False
                if flipper is None:
                    print('Flip ignored. Start the script with --flip to allow it.')
                elif reason := flip_leader(swarm, avp, flipper, vicon, ground_z):
                    landing_reason = reason
                    landing = True
                    continue

            command = avp.next_command()
            if command == ('land',):
                avp.land_requested = True
                continue
            if command == ('flip',):
                avp.flip_requested = True
                continue
            key = fly_leader(leader_cf, *command) if command else read_key()
            if key == 'l':
                print('Landing requested from keyboard.')
                landing_reason = 'keyboard'
                landing = True
            elif key == 'h':
                print('Home requested from keyboard.')
                with avp.lock:
                    avp.drop_commands()
                    avp.go_home()

        avp.flying = False
        avp.close()
        time.sleep(0.1)
        logconf.stop()
        logconf_running = False
        time.sleep(0.1)
        swarm.parallel_safe(lambda scf: scf.cf.commander.send_notify_setpoint_stop())
        time.sleep(0.1)

        if landing_reason:
            print(f'Landing reason: {landing_reason}')
        print('Landing all drones...')
        swarm.parallel_safe(lambda scf: scf.cf.high_level_commander.land(landing_height, landing_duration))
        wait_with_emergency_stop(landing_duration + 2.0)
    
    except EmergencyStop:
        avp.close()
        print('Emergency motor stop requested for all drones.', flush=True)
        swarm.parallel_safe(lambda scf: scf.cf.loc.send_emergency_stop())
    except KeyboardInterrupt:
        avp.close()
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_terminal_settings)
        if logconf_running:
            logconf.stop()
            time.sleep(0.1)

    # Soft stop
    swarm.parallel_safe(lambda scf: scf.cf.commander.send_stop_setpoint())
    time.sleep(0.1)
    swarm.parallel_safe(lambda scf: scf.cf.commander.send_notify_setpoint_stop())
    time.sleep(0.1)
    swarm.parallel_safe(lambda scf: scf.cf.platform.send_arming_request(False))

close_mocap_threads()
