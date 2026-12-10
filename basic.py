import time

from hyunlabutils.mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator

mocap_system_type = 'vicon'

# host name of the mocap computer
# make sure you are connected to the same network (HyunLab-B022C)
host_name = '192.168.1.115'

# change the URI. 
# example: 'radio://0/80/2M/E7E7E7E705'
uri = 'radio://0/80/2M/E7E7E7E711'

# change the rigid body name to match Vicon object
# example: 'cf05'
rigid_body_name = 'cf11'

cflib.crtp.init_drivers()

mocap_thread = MocapThread(mocap_system_type, host_name, rigid_body_name)

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # Start sending mocap data to the Crazyflie
    mocap_thread.cf = cf

    # Set parameters
    cf.param.set_value('stabilizer.estimator', '2') # 2: Kalman
    cf.param.set_value('stabilizer.controller', '2') # 1: PID, 2: Mellinger, 5: Lee, 6: Custom

    reset_estimator(cf)
    
    try:
        # Arm the Crazyflie
        cf.platform.send_arming_request(True)
        time.sleep(1)

        # Take off
        cf.high_level_commander.takeoff(1.0, 2.0)
        print('Taking off...')
        time.sleep(3)

        cf.high_level_commander.go_to(1.0, 0.0, 0.0, 0.0, 3.0, relative=True)
        time.sleep(3)

        cf.high_level_commander.go_to(0.0, 0.0, 1.0, 0.0, 3.0, relative=True)
        time.sleep(3)

        cf.high_level_commander.go_to(-1.0, 0.0, 0.0, 0.0, 3.0, relative=True)
        time.sleep(3)

        cf.high_level_commander.go_to(0.0, 0.0, -1.0, 0.0, 3.0, relative=True)
        time.sleep(3)

        # Land
        cf.high_level_commander.land(0.05, 2.0)
        print('Landing...')
        time.sleep(3)

        # Turn off motors
        cf.high_level_commander.stop()
        
    except KeyboardInterrupt:
        # press Ctrl+C to immediately send an emergency stop signal
        print('Emergency stop!')
        cf.loc.send_emergency_stop()
        pass

mocap_thread.close()