import time
import numpy as np
import csv

from utils.mocap_thread import MocapThread
from utils.xbox360_controller import Xbox360Controller

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator
from cflib.crazyflie.log import LogConfig

mocap_system_type = 'vicon'

# host name of the mocap computer
# make sure you are connected to the same network (HyunLab-B022C)
host_name = '192.168.1.115'

# change the URI. 
# example: 'radio://0/80/2M/E7E7E7E705'
uri = 'radio://0/80/2M/E7E7E7E711'

# change the rigid body name to match Vicon object
# example: 'cf05'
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

    file = open(f'test_{rigid_body_name}.csv', 'w', newline='')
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

    try:
        # Arm the Crazyflie
        cf.platform.send_arming_request(True)
        time.sleep(1)

        xbox = Xbox360Controller()

        def flight_controls(backward, right, down, yawrate):
            vx = right/2
            vy = -backward/2
            vz = -down/2
            yawrate = 0
            cf.commander.send_velocity_world_setpoint(vx, vy, vz, yawrate)

        xbox.add_flight_controls([1, 0, 4, 3], flight_controls)

        xbox.open()

        while True:
            time.sleep(0.1)

    except KeyboardInterrupt:
        # press Ctrl+C to immediately send an emergency stop signal
        pass

    logconf.stop()
    time.sleep(0.1)
    file.close()

    print('Emergency stop!')
    cf.loc.send_emergency_stop()

mocap_thread.close()
xbox.close()