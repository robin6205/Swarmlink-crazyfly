import time
import numpy as np

from mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator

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
    cf.param.set_value('stabilizer.controller', '5') # 1: PID, 2: Mellinger, 5: Lee, 6: Lee2

    # cf.param.set_value('ctrlLee.Kpos_Ix', 3.6)
    # cf.param.set_value('ctrlLee.Kpos_Iy', 3.6)
    # cf.param.set_value('ctrlLee.Kpos_Iz', 3.6)

    reset_estimator(cf)

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

    # Take off
    cf.high_level_commander.takeoff(1.0, 2.0)
    print('Taking off...')
    time.sleep(3)

    # Land
    cf.high_level_commander.land(0.0, 2.0)
    print('Landing...')
    time.sleep(3)

    # Turn off motors
    cf.high_level_commander.stop()

mocap_thread.close()