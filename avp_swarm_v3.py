"""avp_swarm_v2.py, flown by the Flight tab of Swarm LINK Lab on the Apple Vision Pro.

The headset POSTs {"gesture": ...} to port 5050 while a gesture is held:
    thumbs up      Up           thumbs down    Down
    index pinch    RollLeft     middle pinch   RollRight
    point forward  Forward      peace sign     Backward
    anything else  Hover

    python avp_swarm_v3.py --listen-test    only print what the headset sends; no radio, no Vicon, nothing flies
    python avp_swarm_v3.py                  fly the drones

The flight code is v2's, unchanged. Only the receiver differs: see HeadsetAVP.
"""
import argparse
import logging
import os
import socket
import time
import select
import sys
import termios
import tty

import motioncapture
from hyunlabutils.mocap_thread import MocapThread
from flask import request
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
args = parser.parse_args()


class HeadsetAVP(AVP):
    """v2's receiver, plus Hover. Prints a command when it changes instead of on every message (about 10 a second)."""

    gestures = {'Up', 'Down', 'RollLeft', 'RollRight', 'Forward', 'Backward'}
    received = None
    sender = None

    def index(self):
        self.sender = request.remote_addr
        payload = request.get_json(force=True, silent=True)
        if not isinstance(payload, dict) or not isinstance(payload.get('gesture'), str):
            return super().index()   # voice commands, handled as in v2

        command, now = payload['gesture'], time.time()
        if command != self.received or now - self.last_updated > 2:
            print(f'[{time.strftime("%H:%M:%S")}] Headset: {command}', flush=True)
        self.received = command
        self.gesture = command if command in self.gestures else ''   # anything else hovers
        self.last_updated = now
        return 'ok', 200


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

    receiver = HeadsetAVP(None)
    print('LISTEN TEST: printing commands only. No radio, no Vicon, nothing will fly.')
    print(f'In the headset: Flight tab, address {address}:{port}, Connect. Ctrl-C quits.', flush=True)
    connected = False
    try:
        while True:
            time.sleep(0.1)
            silent = time.time() - receiver.last_updated > 2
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

landing = False
flight_started = False
landing_reason = ""
latest_leader_position = None
home_position = None
home_duration = 4.0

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


def read_key(timeout=0.1):
    readable, _, _ = select.select([sys.stdin], [], [], timeout)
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

with Swarm(uris, factory=CachedCfFactory(rw_cache='./cache')) as swarm:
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
            if uri == L:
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
        print(f'Taking off to {leader_takeoff_height:.2f} m. Press s for emergency motor stop.')
        leader_cf.high_level_commander.takeoff(leader_takeoff_height, leader_takeoff_duration)
        wait_with_emergency_stop(leader_takeoff_duration)

        if latest_leader_position is None:
            raise SystemExit('Could not capture leader home position.')

        home_position = latest_leader_position
        print(f'Home position saved: x={home_position[0]:.2f}, y={home_position[1]:.2f}, z={home_position[2]:.2f}')
        flight_started = True
        avp.open()
        print('AVP formation control active. Press h for home, l to land, or s for emergency motor stop.')
        if args.voice:
            print('Voice command override enabled.')

        while not landing:
            if args.voice and avp.land_requested:
                print('Landing requested from voice command.')
                landing_reason = 'voice command'
                landing = True
            elif args.voice and avp.home_requested:
                print('Home requested from voice command.')
                avp.home_requested = False
                avp.paused = True
                leader_cf.commander.send_notify_setpoint_stop()
                leader_cf.high_level_commander.go_to(
                    home_position[0],
                    home_position[1],
                    home_position[2],
                    0.0,
                    home_duration,
                    relative=False
                )
                wait_with_emergency_stop(home_duration)
                avp.paused = False

            key = read_key()
            if key == 'l':
                print('Landing requested from keyboard.')
                landing_reason = 'keyboard'
                landing = True
            elif key == 'h':
                print('Home requested from keyboard.')
                avp.home_requested = False
                avp.paused = True
                leader_cf.commander.send_notify_setpoint_stop()
                leader_cf.high_level_commander.go_to(
                    home_position[0],
                    home_position[1],
                    home_position[2],
                    0.0,
                    home_duration,
                    relative=False
                )
                wait_with_emergency_stop(home_duration)
                avp.paused = False
        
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
