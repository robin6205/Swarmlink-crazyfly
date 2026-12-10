import select
import sys
import termios
import time
import tty

import motioncapture
from hyunlabutils.mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.swarm import CachedCfFactory
from cflib.crazyflie.swarm import Swarm
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.syncLogger import SyncLogger


mocap_system_type = 'vicon'
host_name = '192.168.1.115'

leader_takeoff_height = 1.2
leader_takeoff_duration = 4.0
hover_duration = 5.0
landing_height = 0.05
landing_duration = 10.0

L = 'radio://0/80/2M/E7E7E7E711'
F2 = 'radio://0/80/2M/E7E7E7E709'  # cf2, 12 o'clock
F3 = 'radio://0/80/2M/E7E7E7E714'  # cf14, 3 o'clock
F4 = 'radio://0/80/2M/E7E7E7E713'  # cf13, 6 o'clock

uris = (
    L,
    F2,
    F3,
    F4,
)

mocap_threads = {
    L: [MocapThread(mocap_system_type, host_name, 'cf11')],
    F2: [MocapThread(mocap_system_type, host_name, 'cf2')],
    F3: [MocapThread(mocap_system_type, host_name, 'cf14')],
    F4: [MocapThread(mocap_system_type, host_name, 'cf13')],
}

formation = {
    L: [(0.0, 0.0, 0.0)],
    F2: [(0.0, 0.4, -0.4)],
    F3: [(0.4, 0.0, -0.4)],
    F4: [(0.0, -0.4, -0.4)],
}

landing = False
landing_reason = 'timer'


def body_name_for_uri(uri):
    return mocap_threads[uri][0].body_name


def read_key(timeout=0.1):
    readable, _, _ = select.select([sys.stdin], [], [], timeout)
    if readable:
        return sys.stdin.read(1)
    return None


def close_mocap_threads():
    for mocap_thread in mocap_threads.values():
        mocap_thread[0].close()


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


def init(scf):
    cf = scf.cf
    body_name = body_name_for_uri(cf.link_uri)
    print(f'Initializing {cf.link_uri} / {body_name}...')

    cf.param.set_value('stabilizer.estimator', '2')
    cf.param.set_value('stabilizer.controller', '1')

    if cf.link_uri == L:
        cf.param.set_value('colorLedBot.wrgb8888', 0x007F007F)

    if not reset_estimator_with_timeout(cf):
        raise RuntimeError(f'Estimator did not settle for {cf.link_uri} / {body_name}')

    print(f'Estimator ready for {cf.link_uri} / {body_name}')
    cf.platform.send_arming_request(True)
    time.sleep(1)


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


cflib.crtp.init_drivers()

if not check_radio_links():
    close_mocap_threads()
    raise SystemExit('Radio preflight failed.')

if not wait_for_vicon_bodies():
    close_mocap_threads()
    raise SystemExit('Vicon preflight failed.')

with Swarm(uris, factory=CachedCfFactory(rw_cache='./cache')) as swarm:
    swarm.parallel_safe(lambda scf, mocap_thread: setattr(mocap_thread, 'cf', scf.cf), args_dict=mocap_threads)
    swarm.parallel_safe(init)

    leader_cf = swarm._cfs[L].cf

    logconf = LogConfig('Leader Position', 200)
    logconf.add_variable('stateEstimate.x', 'float')
    logconf.add_variable('stateEstimate.y', 'float')
    logconf.add_variable('stateEstimate.z', 'float')
    leader_cf.log.add_config(logconf)

    def log_cb(timestamp, data, logconf):
        leader_position = (data['stateEstimate.x'], data['stateEstimate.y'], data['stateEstimate.z'])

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
        print(f'Taking off leader to {leader_takeoff_height:.2f} m over {leader_takeoff_duration:.1f} s...')
        leader_cf.high_level_commander.takeoff(leader_takeoff_height, leader_takeoff_duration)
        time.sleep(leader_takeoff_duration)

        print(f'Hovering for {hover_duration:.1f} s. Press l to land early.')
        tty.setcbreak(sys.stdin.fileno())
        hover_start = time.time()

        while time.time() - hover_start < hover_duration:
            key = read_key()
            if key == 'l':
                landing_reason = 'keyboard'
                break

        print(f'Landing reason: {landing_reason}')
        logconf.stop()
        logconf_running = False
        time.sleep(0.1)
        swarm.parallel_safe(lambda scf: scf.cf.commander.send_notify_setpoint_stop())
        time.sleep(0.1)

        print('Landing all drones...')
        swarm.parallel_safe(lambda scf: scf.cf.high_level_commander.land(landing_height, landing_duration))
        time.sleep(landing_duration + 2.0)

    except KeyboardInterrupt:
        print('KeyboardInterrupt: landing all drones...')
        if logconf_running:
            logconf.stop()
            logconf_running = False
        swarm.parallel_safe(lambda scf: scf.cf.high_level_commander.land(landing_height, landing_duration))
        time.sleep(landing_duration + 2.0)

    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_terminal_settings)
        if logconf_running:
            logconf.stop()
            time.sleep(0.1)

    swarm.parallel_safe(lambda scf: scf.cf.commander.send_stop_setpoint())
    time.sleep(0.1)
    swarm.parallel_safe(lambda scf: scf.cf.commander.send_notify_setpoint_stop())
    time.sleep(0.1)
    swarm.parallel_safe(lambda scf: scf.cf.platform.send_arming_request(False))

close_mocap_threads()
