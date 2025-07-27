import time
import numpy as np
import csv

from utils.mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator

from cflib.crazyflie.log import LogConfig

mocap_system_type = 'vicon'
host_name = '192.168.1.115'

uri = 'radio://0/80/2M/E7E7E7E705'
rigid_body_name = 'cf05'

cflib.crtp.init_drivers()

mocap_thread = MocapThread(mocap_system_type, host_name, rigid_body_name)

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # Start sending mocap data to the Crazyflie
    mocap_thread.cf = cf

    # Set parameters
    cf.param.set_value('stabilizer.estimator', '2')
    cf.param.set_value('stabilizer.controller', '5') # 1: PID, 2: Mellinger, 5: Lee

    reset_estimator(cf)

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

    # Logging
    file = open(f'tornado_spin_{rigid_body_name}.csv', 'w', newline='')
    writer = csv.writer(file)
    writer.writerow(['timestamp', 'm1', 'm2', 'm3', 'm4'])
    
    logconf = LogConfig(name='TornadoSpin', period_in_ms=100)
    logconf.add_variable('motor.m1', 'uint8_t')
    logconf.add_variable('motor.m2', 'uint8_t')
    logconf.add_variable('motor.m3', 'uint8_t')
    logconf.add_variable('motor.m4', 'uint8_t')
    cf.log.add_config(logconf)
    logconf.data_received_cb.add_callback(lambda timestamp, data, logconf: writer.writerow([timestamp, data['motor.m1'], data['motor.m2'], data['motor.m3'], data['motor.m4']]))
    logconf.start()

    # Take off
    cf.commander.send_zdistance_setpoint(0.0, 0.0, 0.0, 0.0)
    time.sleep(0.1)
    cf.commander.send_notify_setpoint_stop()
    time.sleep(0.1)
    cf.high_level_commander.takeoff(1.5, 2.0)
    print('Taking off...')
    time.sleep(3)

    # Tornado spin
    max_yaw_rate = 1080.0
    delta_yaw = 30.0 # 40 barely works
    yaw_rates = np.concatenate((np.arange(0, max_yaw_rate, delta_yaw), np.array([max_yaw_rate]*50), np.arange(max_yaw_rate, 0, -delta_yaw)))
    for yaw_rate in yaw_rates:
        cf.commander.send_hover_setpoint(0.0, 0.0, yaw_rate, 1.5)
        # cf.commander.send_zdistance_setpoint(0.0, 0.0, yaw_rate, 1.5)
        print(f'Spinning at {yaw_rate} deg/s')
        time.sleep(0.1)

    # Land
    cf.commander.send_notify_setpoint_stop()
    time.sleep(0.1)
    cf.high_level_commander.land(0.9, 2.0)
    print('Landing...')
    time.sleep(2)

    # Turn off motors
    cf.high_level_commander.stop()

    logconf.stop()
    time.sleep(0.1)
    file.close()

mocap_thread.close()