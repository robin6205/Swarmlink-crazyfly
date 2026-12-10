import argparse
import time

import motioncapture
from hyunlabutils.mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.syncLogger import SyncLogger


mocap_system_type = 'vicon'
host_name = '192.168.1.115'

parser = argparse.ArgumentParser()
parser.add_argument('--uri', default='radio://0/80/2M/E7E7E7E713')
parser.add_argument('--body', default='cf16')
args = parser.parse_args()

uri = args.uri
rigid_body_name = args.body

takeoff_height = 1.0
takeoff_duration = 3.0
hover_seconds = 10.0
land_height = 0.05
land_duration = 3.0


def wait_for_vicon_body(timeout=5.0):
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

    print('Waiting for estimator to find position...')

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
            print(f'  variance spread: x={dx:.5f}, y={dy:.5f}, z={dz:.5f}')

            if dx < 0.001 and dy < 0.001 and dz < 0.001:
                print('Estimator ready.')
                return True

            if time.time() - start > timeout:
                print('Estimator did not settle before timeout.')
                return False


def print_position(timestamp, data, logconf):
    x = data['stateEstimate.x']
    y = data['stateEstimate.y']
    z = data['stateEstimate.z']
    print(f'Position: x={x:.2f}, y={y:.2f}, z={z:.2f}')


cflib.crtp.init_drivers()

if not wait_for_vicon_body():
    raise SystemExit(f'Vicon body {rigid_body_name} is not visible. Do not take off.')

mocap_thread = MocapThread(mocap_system_type, host_name, rigid_body_name)

try:
    print(f'Connecting to {uri} using Vicon body {rigid_body_name}...')
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
        cf = scf.cf

        mocap_thread.cf = cf

        cf.param.set_value('stabilizer.estimator', '2')
        cf.param.set_value('stabilizer.controller', '1')

        if not reset_estimator_with_timeout(cf):
            raise SystemExit('Estimator reset failed. Check radio/body pairing and Vicon tracking.')

        logconf = LogConfig('Position', 250)
        logconf.add_variable('stateEstimate.x', 'float')
        logconf.add_variable('stateEstimate.y', 'float')
        logconf.add_variable('stateEstimate.z', 'float')
        cf.log.add_config(logconf)
        logconf.data_received_cb.add_callback(print_position)
        log_started = False

        try:
            confirmation = input(f'Type TAKEOFF to fly {uri} using Vicon body {rigid_body_name}: ')
            if confirmation != 'TAKEOFF':
                raise SystemExit('Takeoff cancelled.')

            logconf.start()
            log_started = True

            print('Arming...')
            cf.platform.send_arming_request(True)
            time.sleep(1)

            print('Taking off...')
            cf.high_level_commander.takeoff(takeoff_height, takeoff_duration)
            time.sleep(takeoff_duration + hover_seconds)

            print('Landing...')
            cf.high_level_commander.land(land_height, land_duration)
            time.sleep(land_duration + 1.0)

        except KeyboardInterrupt:
            print('KeyboardInterrupt: landing...')
            cf.high_level_commander.land(land_height, land_duration)
            time.sleep(land_duration + 1.0)

        finally:
            if log_started:
                logconf.stop()
            time.sleep(0.1)
            cf.high_level_commander.stop()
            cf.commander.send_stop_setpoint()
            cf.commander.send_notify_setpoint_stop()
            cf.platform.send_arming_request(False)

finally:
    mocap_thread.close()
