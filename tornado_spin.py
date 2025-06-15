import time
import numpy as np

from mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator

mocap_system_type = 'vicon'
host_name = '192.168.1.115'

uri = 'radio://0/80/2M/E7E7E7E703'
rigid_body_name = 'cf_mocap_1'

cflib.crtp.init_drivers()

mocap_thread = MocapThread(mocap_system_type, host_name, rigid_body_name)

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # Start sending mocap data to the Crazyflie
    mocap_thread.cf = cf

    # Set parameters
    cf.param.set_value('locSrv.extPosStdDev', 0.001)
    cf.param.set_value('locSrv.extQuatStdDev', 0.05)
    
    cf.param.set_value('stabilizer.estimator', '2')
    cf.param.set_value('stabilizer.controller', '2') # 1: PID, 2: Mellinger, 5: Lee

    reset_estimator(cf)

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

    # Take off
    cf.high_level_commander.takeoff(1.0, 2.0)
    print('Taking off...')
    time.sleep(3)

    # Tornado spin
    max_yaw_rate = 1080.0
    delta_yaw = 30.0 # 40 barely works
    yaw_rates = np.concatenate((np.arange(0, max_yaw_rate, delta_yaw), np.array([max_yaw_rate]*50), np.arange(max_yaw_rate, 0, -delta_yaw)))
    for yaw_rate in yaw_rates:
        cf.commander.send_hover_setpoint(0.0, 0.0, yaw_rate, 1.0)
        print(f'Spinning at {yaw_rates} deg/s')
        time.sleep(0.1)

    # Land
    cf.commander.send_notify_setpoint_stop()
    cf.high_level_commander.land(0.0, 2.0)
    print('Landing...')
    time.sleep(2)

    # Turn off motors
    cf.high_level_commander.stop()

mocap_thread.close()