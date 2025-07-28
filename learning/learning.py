import time
import csv
import sys

sys.path.append('/home/jonat/crazyflie_scripts_cflib')
from utils.mocap_thread import MocapThread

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
uri = 'radio://0/80/2M/E7E7E7E705'

# change the rigid body name to match Vicon object
# example: 'cf05'
rigid_body_name = 'cf05'

cflib.crtp.init_drivers()

mocap_thread = MocapThread(mocap_system_type, host_name, rigid_body_name)

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # Start sending mocap data to the Crazyflie
    mocap_thread.cf = cf

    # Set parameters
    cf.param.set_value('stabilizer.estimator', '2') # 2: Kalman
    cf.param.set_value('stabilizer.controller', '6') # 1: PID, 2: Mellinger, 5: Lee, 6: Custom
    cf.param.set_value('hamin.use_nominal', '1')

    reset_estimator(cf)
    
    try:
        # Arm the Crazyflie
        cf.platform.send_arming_request(True)
        time.sleep(1)

        # Logging
        file = open(f'learning/log.csv', 'w', newline='')
        writer = csv.writer(file)
        writer.writerow(['timestamp', 'nominal_thrust', 'learned_thrust', 'vbz_plus', 'vbz', 'R33'])

        logconf = LogConfig(name='1', period_in_ms=100)
        logconf.add_variable('hamin.nominal_thrust', 'float')
        logconf.add_variable('hamin.learned_thrust', 'float')
        logconf.add_variable('hamin.vbz_plus', 'float')
        logconf.add_variable('hamin.vbz', 'float')
        logconf.add_variable('hamin.R33', 'float')
        cf.log.add_config(logconf)
        logconf.data_received_cb.add_callback(lambda timestamp, data, logconf: writer.writerow([timestamp, data['hamin.nominal_thrust'], data['hamin.learned_thrust'], data['hamin.vbz_plus'], data['hamin.vbz'], data['hamin.R33']]))
        logconf.start()

        # logconf = LogConfig(name='2', period_in_ms=100)
        # logconf.add_variable('hamin.vx_plus', 'float')
        # logconf.add_variable('hamin.vy_plus', 'float')
        # logconf.add_variable('hamin.vz_plus', 'float')
        # logconf.add_variable('hamin.vx', 'float')
        # logconf.add_variable('hamin.vy', 'float')
        # logconf.add_variable('hamin.vz', 'float')
        # cf.log.add_config(logconf)
        # logconf.data_received_cb.add_callback(lambda timestamp, data, logconf: writer.writerow([timestamp, data['hamin.vx_plus'], data['hamin.vy_plus'], data['hamin.vz_plus'], data['hamin.vx'], data['hamin.vy'], data['hamin.vz']]))
        # logconf.start()

        # Take off
        cf.high_level_commander.takeoff(0.5, 3.0)
        print('Taking off...')
        time.sleep(5)

        cf.param.set_value('hamin.use_nominal', '0')
        time.sleep(0.1)

        cf.high_level_commander.go_to(0.0, 0.0, 1.5, 0.0, 2.0)
        time.sleep(2)

        cf.high_level_commander.go_to(0.0, 0.0, 0.5, 0.0, 2.0)
        time.sleep(2)

        cf.high_level_commander.go_to(0.0, 0.0, 1.5, 0.0, 2.0)
        time.sleep(2)

        # Land
        cf.high_level_commander.land(0.0, 3.0)
        print('Landing...')
        time.sleep(3)

    except KeyboardInterrupt:
        # press Ctrl+C to immediately send an emergency stop signal
        pass
    
    print('Emergency stop!')
    cf.loc.send_emergency_stop()

    logconf.stop()
    time.sleep(0.1)
    file.close()

mocap_thread.close()