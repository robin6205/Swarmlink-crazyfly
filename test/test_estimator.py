import time
import csv
import numpy as np

from hyunlabutils.mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator
from cflib.crazyflie.log import LogConfig

mocap_system_type = 'vicon'
host_name = '192.168.1.115'
uri = 'radio://0/80/2M/E7E7E7E704'
rigid_body_name = 'cf04'

cflib.crtp.init_drivers()

mocap_thread = MocapThread(mocap_system_type, host_name, rigid_body_name, only_position=False)

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # Start sending mocap data to the Crazyflie
    mocap_thread.cf = cf

    # Set parameters
    cf.param.set_value('stabilizer.estimator', '2') # 2: Kalman
    cf.param.set_value('stabilizer.controller', '1') # 1: PID, 2: Mellinger, 5: Lee, 6: Custom

    reset_estimator(cf)

    # test = 'axisangle' # 'saa' or 'axisangle'

    # file1 = open(f'test/{test}_estimator.csv', 'w', newline='')
    # writer1 = csv.writer(file1)
    # writer1.writerow(['time', 'mmPose.q_ekf_x', 'mmPose.q_ekf_y', 'mmPose.q_ekf_z', 'mmPose.q_ekf_w'])

    # logconf1 = LogConfig('', 10)
    # logconf1.add_variable('mmPose.q_ekf_x', 'float')
    # logconf1.add_variable('mmPose.q_ekf_y', 'float')
    # logconf1.add_variable('mmPose.q_ekf_z', 'float')
    # logconf1.add_variable('mmPose.q_ekf_w', 'float')
    # cf.log.add_config(logconf1)
    # logconf1.data_received_cb.add_callback(lambda timestamp, data, logconf: writer1.writerow([timestamp, data['mmPose.q_ekf_x'], data['mmPose.q_ekf_y'], data['mmPose.q_ekf_z'], data['mmPose.q_ekf_w']]))

    # file2 = open(f'test/{test}_mocap.csv', 'w', newline='')
    # writer2 = csv.writer(file2)
    # writer2.writerow(['time', 'mmPose.q_measured_x', 'mmPose.q_measured_y', 'mmPose.q_measured_z', 'mmPose.q_measured_w'])
    
    # logconf2 = LogConfig('', 10)
    # logconf2.add_variable('mmPose.q_measured_x', 'float')
    # logconf2.add_variable('mmPose.q_measured_y', 'float')
    # logconf2.add_variable('mmPose.q_measured_z', 'float')
    # logconf2.add_variable('mmPose.q_measured_w', 'float')
    # cf.log.add_config(logconf2)
    # logconf2.data_received_cb.add_callback(lambda timestamp, data, logconf: writer2.writerow([timestamp, data['mmPose.q_measured_x'], data['mmPose.q_measured_y'], data['mmPose.q_measured_z'], data['mmPose.q_measured_w']]))

    # logconf1.start()
    # logconf2.start()

    try:
        # Arm the Crazyflie
        cf.platform.send_arming_request(True)
        time.sleep(1)

        # Take off
        cf.high_level_commander.takeoff(1.5, 2.0)
        print('Taking off...')
        time.sleep(3)

        for i in range(8):
            cf.high_level_commander.go_to(-0.5, 0.0, 1.5, 0.25*i*np.pi, 2.0)
            time.sleep(2)
            cf.high_level_commander.go_to(-1.5, 0.0, 1.5, 0.25*i*np.pi, 2.0)
            time.sleep(2)

        # Land
        cf.high_level_commander.land(0.850, 2.0)
        print('Landing...')
        time.sleep(3)
        
    except KeyboardInterrupt:
        # press Ctrl+C to immediately send an emergency stop signal
        cf.loc.send_emergency_stop()
        pass

    # Turn off motors
    cf.high_level_commander.stop()

    # logconf1.stop()
    # logconf2.stop()
    # time.sleep(0.1)
    # file1.close()
    # file2.close()

mocap_thread.close()