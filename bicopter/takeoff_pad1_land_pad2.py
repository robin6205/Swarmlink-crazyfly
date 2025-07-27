import time
import numpy as np

import sys
sys.path.append('../')  # Adjust path to import mocap_thread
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
# example: 'radio://0/80/2M/E7E7E7E7B2'
uri = 'radio://0/80/2M/E7E7E7E7B1'

# change the rigid body name to match Vicon object
# example: 'cf05'
rigid_body_name = 'Meloncopter'

cflib.crtp.init_drivers()

mocap_thread = MocapThread(mocap_system_type, host_name, rigid_body_name)

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # Start sending mocap data to the Crazyflie
    mocap_thread.cf = cf

    # Set parameters
    cf.param.set_value('stabilizer.estimator', '2') # 2: Kalman
    cf.param.set_value('stabilizer.controller', '6') # 1: PID, 2: Mellinger, 5: Lee, 6: Custom
    
    left_servo_trim = 32 + 7 # furthest from me, negative to the left
    right_servo_trim = -6 - 7 # closest to me, negative to the right
    cf.param.set_value('bideck.left_servo_trim', str(left_servo_trim))
    cf.param.set_value('bideck.right_servo_trim', str(right_servo_trim))
    
    cf.param.set_value('powerDist.pwmAdjust1', '1.14')  # meloncopter: right motor
    cf.param.set_value('powerDist.pwmAdjust4', '1.00')  # meloncopter: left motor

    reset_estimator(cf)
    
    # Create a log configuration for position
    log_config = LogConfig(name='Position', period_in_ms=100)  # Log every 100 ms
    log_config.add_variable('stateEstimate.x', 'float')
    log_config.add_variable('stateEstimate.y', 'float')
    log_config.add_variable('stateEstimate.z', 'float')

    def log_data(timestamp, data, logconf):
        x = data['stateEstimate.x']
        y = data['stateEstimate.y']
        z = data['stateEstimate.z']
        print(f"[{timestamp}] Position -> x: {x:.2f}, y: {y:.2f}, z: {z:.2f}")

    def log_error(logconf, msg):
        print(f"[ERROR] {logconf.name}: {msg}")

    # Start logging
    cf.log.add_config(log_config)
    log_config.data_received_cb.add_callback(log_data)
    log_config.error_cb.add_callback(log_error)
    log_config.start()
    
    # debug print
    def console_received(text):
        print(f"[CONSOLE] {text}")
    cf.console.receivedChar.add_callback(console_received)
    
    try:
        # Arm the Crazyflie
        cf.platform.send_arming_request(True)
        time.sleep(1)

        # Take off
        cf.high_level_commander.takeoff(2.0, 2.0)
        print('Taking off...')
        time.sleep(2+3)
        
        # go to new position
        cf.high_level_commander.go_to(-1.12, 0.18, 2.0, 0.0, 5.0)  # Move to (-1.12, 0.18, 2.0) in 2 seconds
        time.sleep(5+3)
        
        # Land
        cf.high_level_commander.land(0.880, 5.0)
        print('Landing...')
        time.sleep(5+1)

        # Turn off motors
        cf.high_level_commander.stop()
        
        # disarm the crazyflie
        cf.platform.send_arming_request(False)
        time.sleep(1)
        
    except KeyboardInterrupt:
        # press Ctrl+C to immediately send an emergency stop signal
        print('Emergency stop!')
        cf.loc.send_emergency_stop()
    
mocap_thread.close()