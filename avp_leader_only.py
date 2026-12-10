import select
import sys
import termios
import time
import tty

import motioncapture
from hyunlabutils.avp import AVP
from hyunlabutils.mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.syncLogger import SyncLogger


mocap_system_type = 'vicon'
host_name = '192.168.1.115'

uri = 'radio://0/80/2M/E7E7E7E711'
rigid_body_name = 'cf11'

takeoff_height = 0.6
takeoff_duration = 6.0
hover_settle_seconds = 3.0
land_height = 0.05
land_duration = 4.0
avp_speed_multiplier = 0.2
avp_max_height = takeoff_height * 5

landing = False
flight_started = False
last_position_print = 0.0
landing_reason = ""


def read_key(timeout=0.1):
    readable, _, _ = select.select([sys.stdin], [], [], timeout)
    if readable:
        return sys.stdin.read(1)
    return None


def wait_for_vicon_body(timeout=20.0):
    print(f'Checking Vicon for body {rigid_body_name}...')
    mc = motioncapture.connect(mocap_system_type, {'hostname': host_name})
    start = time.time()

    while time.time() - start < timeout:
        mc.waitForNextFrame()
        visible_names = sorted(mc.rigidBodies.keys())

        if rigid_body_name in visible_names:
            obj = mc.rigidBodies[rigid_body_name]
            x, y, z = obj.position
            print(f'Found {rigid_body_name}: x={x:.2f}, y={y:.2f}, z={z:.2f}')
            return True

        print(f'Visible Vicon bodies: {visible_names}')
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

    print('Waiting for estimator to find position...')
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
                print('Estimator ready.')
                return True

            if time.time() - start > timeout:
                return False


cflib.crtp.init_drivers()

if not wait_for_vicon_body():
    raise SystemExit(f'Vicon body {rigid_body_name} is not visible.')

mocap_thread = MocapThread(mocap_system_type, host_name, rigid_body_name)

try:
    print(f'Connecting to {uri} using Vicon body {rigid_body_name}...')
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
        cf = scf.cf
        mocap_thread.cf = cf

        cf.param.set_value('stabilizer.estimator', '2')
        cf.param.set_value('stabilizer.controller', '1')
        cf.param.set_value('colorLedBot.wrgb8888', 0x007F007F)

        if not reset_estimator_with_timeout(cf):
            raise SystemExit('Estimator did not settle. Check Vicon tracking.')

        confirmation = input(f'Type TAKEOFF to fly {uri} using Vicon body {rigid_body_name}: ')
        if confirmation != 'TAKEOFF':
            raise SystemExit('Takeoff cancelled.')

        avp = AVP(
            cf,
            multiplier=avp_speed_multiplier,
            max_height=avp_max_height,
        )

        logconf = LogConfig('Leader Position', 100)
        logconf.add_variable('stateEstimate.x', 'float')
        logconf.add_variable('stateEstimate.y', 'float')
        logconf.add_variable('stateEstimate.z', 'float')
        cf.log.add_config(logconf)

        def log_cb(timestamp, data, logconf):
            global landing, last_position_print, landing_reason
            z = data['stateEstimate.z']
            now = time.time()
            avp.update_leader_position((
                data['stateEstimate.x'],
                data['stateEstimate.y'],
                z,
            ))
            if now - last_position_print > 0.5:
                print(
                    f"Leader position: "
                    f"x={data['stateEstimate.x']:.2f}, "
                    f"y={data['stateEstimate.y']:.2f}, "
                    f"z={z:.2f}",
                    flush=True,
                )
                last_position_print = now
            if flight_started and z >= avp_max_height:
                landing_reason = f'height cap reached at z={z:.2f}'
                print(f'Height cap reached at z={z:.2f}; landing.', flush=True)
                landing = True

        logconf.data_received_cb.add_callback(log_cb)
        logconf.start()

        old_terminal_settings = termios.tcgetattr(sys.stdin)
        try:
            print('Arming...')
            cf.platform.send_arming_request(True)
            time.sleep(1)

            print('Taking off...')
            cf.high_level_commander.takeoff(takeoff_height, takeoff_duration)
            time.sleep(takeoff_duration + hover_settle_seconds)

            flight_started = True
            avp.open()
            print(
                f'AVP control active at {avp_speed_multiplier:.2f} m/s, '
                f'with {avp_max_height:.1f} m height cap. Press l to land.'
            )

            tty.setcbreak(sys.stdin.fileno())
            while not landing:
                key = read_key()
                if key == 'l':
                    print('Landing requested from keyboard.')
                    landing_reason = 'keyboard'
                    landing = True

            avp.close()
            time.sleep(0.1)
            cf.commander.send_notify_setpoint_stop()
            time.sleep(0.1)

            print('Landing...')
            if landing_reason:
                print(f'Landing reason: {landing_reason}')
            cf.high_level_commander.land(land_height, land_duration)
            time.sleep(land_duration + 1.0)

        except KeyboardInterrupt:
            avp.close()
            print('KeyboardInterrupt: landing...')
            cf.high_level_commander.land(land_height, land_duration)
            time.sleep(land_duration + 1.0)

        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_terminal_settings)
            logconf.stop()
            time.sleep(0.1)
            cf.high_level_commander.stop()
            cf.commander.send_stop_setpoint()
            cf.commander.send_notify_setpoint_stop()
            cf.platform.send_arming_request(False)

finally:
    mocap_thread.close()
