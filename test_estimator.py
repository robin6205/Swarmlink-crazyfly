import time
import csv

from utils.mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator
from cflib.crazyflie.log import LogConfig

mocap_system_type = 'vicon'
host_name = '192.168.1.115'
uri = 'radio://0/80/2M/E7E7E7E7E7'
rigid_body_name = 'cf01'

cflib.crtp.init_drivers()

mocap_thread = MocapThread(mocap_system_type, host_name, rigid_body_name)

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # Start sending mocap data to the Crazyflie
    mocap_thread.cf = cf

    # Set parameters
    cf.param.set_value('stabilizer.estimator', '2') # 2: Kalman
    cf.param.set_value('stabilizer.controller', '1') # 1: PID, 2: Mellinger, 5: Lee, 6: Custom

    reset_estimator(cf)

    file = open(f'test_estimator_{rigid_body_name}.csv', 'w', newline='')
    writer = csv.writer(file)
    writer.writerow(['time', 'kalman.statePX', 'kalman.statePY', 'ctrltarget.vx', 'ctrltarget.vy'])

    logconf = LogConfig('', 100)
    logconf.add_variable('kalman.statePX', 'float')
    logconf.add_variable('kalman.statePY', 'float')
    logconf.add_variable('ctrltarget.vx', 'float')
    logconf.add_variable('ctrltarget.vy', 'float')
    cf.log.add_config(logconf)
    logconf.data_received_cb.add_callback(lambda timestamp, data, logconf: writer.writerow([timestamp, data['kalman.statePX'], data['kalman.statePY'], data['ctrltarget.vx'], data['ctrltarget.vy']]))
    logconf.start()

    time.sleep(3)

    logconf.stop()
    time.sleep(0.1)
    file.close()

mocap_thread.close()