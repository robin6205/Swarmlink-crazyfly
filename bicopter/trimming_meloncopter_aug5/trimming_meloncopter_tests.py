import os
# check that we are currently in the proper directory
cwd = os.getcwd()
correct_dir_path = 'crazyflie_scripts_cflib/bicopter/trimming_meloncopter_aug5'
if not cwd.endswith(correct_dir_path):
    try:
        os.chdir(correct_dir_path)
    except:
        raise Exception(f'Please run this script from the {correct_dir_path} directory')


import time
import numpy as np
import sys
sys.path.append('../../utils')  # Adjust path to import mocap_thread
from mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator
from cflib.crazyflie.log import LogConfig



mocap_system_type = 'vicon'

# host name of the mocap computer
# make sure you are connected to the same WiFi network (HyunLab-B022C)
host_name = '192.168.1.115'

# change the URI. 
# example: 'radio://0/80/2M/E7E7E7E7B2'
uri = 'radio://0/80/2M/E7E7E7E7B1'
# uri = 'radio://0/80/2M/E7E7E7E7B2'

# change the rigid body name to match Vicon object
# example: 'cf05'
rigid_body_name = 'Meloncopter'
# rigid_body_name = 'Redcopter'


# create a new folder to store the log files
i = 1
while True:
    prefix = f'run_{i:02d}'
    if not os.path.exists(prefix):
        break
    i += 1
os.makedirs(prefix, exist_ok=False)

# setup logging
# https://docs.python.org/3/howto/logging-cookbook.html#logging-to-multiple-destinations
# https://docs.python.org/3/library/logging.html#logging.LogRecord
import logging
class EpochFormatter(logging.Formatter):
    def format(self, record):
        # Add epoch time to the record
        record.epoch_time = time.time()
        return super().format(record)
formatter = EpochFormatter('%(epoch_time).6f, %(levelname)s, %(message)s')

# Setup file handler (this is what is written to a file)
file_handler = logging.FileHandler(f'{prefix}/terminal.log', mode='w')
file_handler.setLevel(logging.DEBUG)
file_handler.setFormatter(formatter)

# Setup console handler (this is what is printed to the console)
console_handler = logging.StreamHandler()
console_handler.setLevel(logging.DEBUG)
console_handler.setFormatter(formatter)

# Configure root logger (this will also capture all crazyflie logging)
logging.basicConfig(level=logging.DEBUG, handlers=[file_handler])
logger = logging.getLogger('myapp')
logger.addHandler(console_handler)

cflib.crtp.init_drivers()

mocap_thread = MocapThread(mocap_system_type, host_name, rigid_body_name, log_file_name=prefix+'/mocap.csv')

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # Start sending mocap data to the Crazyflie
    mocap_thread.cf = cf

    # Set parameters
    cf.param.set_value('stabilizer.estimator', '2') # 2: Kalman
    cf.param.set_value('stabilizer.controller', '6') # 1: PID, 2: Mellinger, 5: Lee, 6: Custom
    
    # Meloncopter: left_servo_trim = 32 + ... (positive -> plus x axis)
    # Meloncopter: right_servo_trim = 6 + ... (positive -> plus x axis)
    left_servo_trim = 32 + 16 + 1 + 0 + 0
    right_servo_trim = 6 + 7 + 2 - 1 - 1
    cf.param.set_value('bideck.left_servo_trim', str(left_servo_trim))
    cf.param.set_value('bideck.right_servo_trim', str(right_servo_trim))
    
    leftMotorTrim = 1.00
    rightMotorTrim = 1.00
    cf.param.set_value('powerDist.leftMotorTrim', str(leftMotorTrim))  # meloncopter: left motor
    cf.param.set_value('powerDist.rightMotorTrim', str(rightMotorTrim))  # meloncopter: right motor

    logger.info(f'{left_servo_trim=}')
    logger.info(f'{right_servo_trim=}')
    logger.info(f'{leftMotorTrim=}')
    logger.info(f'{rightMotorTrim=}')
    
    reset_estimator(cf)
    
    # Create a log configuration for translation info
    translation_log_config = LogConfig(name='translation', period_in_ms=20)  # Log every 20 ms
    translation_log_config.add_variable('ctrlLQR.px', 'float')
    translation_log_config.add_variable('ctrlLQR.py', 'float')
    translation_log_config.add_variable('ctrlLQR.pz', 'float')
    translation_log_config.add_variable('ctrlLQR.vx', 'float')
    translation_log_config.add_variable('ctrlLQR.vy', 'float')
    translation_log_config.add_variable('ctrlLQR.vz', 'float')
    
    # create a log configuration for the angle and angular velocity
    angle_log_log_config = LogConfig(name='angle', period_in_ms=20)  # Log every 20 ms
    angle_log_log_config.add_variable('ctrlLQR.roll', 'float')
    angle_log_log_config.add_variable('ctrlLQR.pitch', 'float')
    angle_log_log_config.add_variable('ctrlLQR.yaw', 'float')
    angle_log_log_config.add_variable('ctrlLQR.wx', 'float')
    angle_log_log_config.add_variable('ctrlLQR.wy', 'float')
    angle_log_log_config.add_variable('ctrlLQR.wz', 'float')
    
    # create a log configuration for LQR outputs
    lqr_log_config = LogConfig(name="LQR", period_in_ms=20) # 50 Hz
    lqr_log_config.add_variable('ctrlLQR.leftMotor', 'float')
    lqr_log_config.add_variable('ctrlLQR.rightMotor', 'float')
    lqr_log_config.add_variable('ctrlLQR.leftServo', 'float')
    lqr_log_config.add_variable('ctrlLQR.rightServo', 'float')
    lqr_log_config.add_variable('pm.vbat', 'float')
    
    translation_estimates = []
    angle_estimates = []
    lqr_output = []
        
    def log_error(logconf, msg):
        msg = f"{logconf.name}: {msg}"
        logger.error(msg)
    
    def log_data(timestamp, data, logconf):
        epoch_time = time.time()
        if logconf.name == 'translation':
            x = data['ctrlLQR.px']
            y = data['ctrlLQR.py']
            z = data['ctrlLQR.pz']
            vx = data['ctrlLQR.vx']
            vy = data['ctrlLQR.vy']
            vz = data['ctrlLQR.vz']
            global translation_estimates
            translation_estimates.append([epoch_time, timestamp, x, y, z, vx, vy, vz])

        elif logconf.name == 'angle':
            roll = data['ctrlLQR.roll']
            pitch = data['ctrlLQR.pitch']
            yaw = data['ctrlLQR.yaw']
            wx = data['ctrlLQR.wx']
            wy = data['ctrlLQR.wy']
            wz = data['ctrlLQR.wz']
            global angle_estimates
            angle_estimates.append([epoch_time, timestamp, roll, pitch, yaw, wx, wy, wz])

        elif logconf.name == 'LQR':
            left_motor = data['ctrlLQR.leftMotor']
            right_motor = data['ctrlLQR.rightMotor']
            left_servo = data['ctrlLQR.leftServo']
            right_servo = data['ctrlLQR.rightServo']
            vbat = data['pm.vbat']
            if vbat < 14.8:
                logger.warning(f'Low battery voltage: {vbat}V')
            global lqr_output
            lqr_output.append([epoch_time, timestamp, left_motor, right_motor, left_servo, right_servo, vbat])

    # Start logging
    cf.log.add_config(translation_log_config)
    translation_log_config.data_received_cb.add_callback(log_data)
    translation_log_config.error_cb.add_callback(log_error)
    translation_log_config.start()
    
    cf.log.add_config(angle_log_log_config)
    angle_log_log_config.data_received_cb.add_callback(log_data)
    angle_log_log_config.error_cb.add_callback(log_error)
    angle_log_log_config.start()
    
    cf.log.add_config(lqr_log_config)
    lqr_log_config.data_received_cb.add_callback(log_data)
    lqr_log_config.error_cb.add_callback(log_error)
    lqr_log_config.start()
    
    # debug print
    def console_received(text):
        logger.info(f"[CONSOLE] {text}")
    cf.console.receivedChar.add_callback(console_received)
    
    try:
        # Arm the Crazyflie
        logger.info('Arming...')
        cf.platform.send_arming_request(True)
        logger.info('Arming complete.')
        time.sleep(1)

        # Take off
        logger.info(f'Taking off...')
        cf.high_level_commander.takeoff(2.0, 2.0)
        time.sleep(2.0)
        logger.info('Taking off complete.')
        
        # Go to (-2, 0, 2) 
        logger.info('Go to (-2,0,2)...')
        cf.high_level_commander.go_to(-2, 0, 2, 0, 3.0)
        time.sleep(3.0)
        logger.info('Go to (-2,0,2) complete.')
        
        # give some extra time to get into translation
        time.sleep(15.0)

        # Land (reduce the height to 0.88 meters so the landing over the net is less aggressive
        logger.info('Landing...')
        cf.high_level_commander.land(0.88, 3.0)
        time.sleep(3.0)
        logger.info('Landing complete.')
        
        # extra delay before turning off motors
        time.sleep(1.0)

        # Turn off motors
        logger.info('Stopping Motors...')
        cf.high_level_commander.stop()
        logger.info('Stopping Motors complete.')

        # disarm the crazyflie
        logger.info('Disarming...')
        cf.platform.send_arming_request(False)
        logger.info('Disarming complete.')
        
        raise Exception
        # give user the option to e-stop for 5 seconds
        logger.info('You have 5 seconds remaining E-Stop with Ctrl+C')
        for i in range(4, -1, -1):
            time.sleep(1.0)
            logger.info(f'{i} seconds left')
        
    except:
        # press Ctrl+C to immediately send an emergency stop signal
        # or if there's any other sort of issue this will trigger
        logger.info('Emergency stop...')
        cf.loc.send_emergency_stop()
        logger.info('Emergency stop complete.')
        logger.info(f'The {rigid_body_name} needs to be rebooted.')
        
    else:
        logger.info('Program completed without Ctrl+C Termination.')
        logger.info(f'The {rigid_body_name} is disarmed, but not in E-stop.')
        
    # write the state estimates to the proper file
    with open(prefix + '/translation.csv', 'w') as f:
        f.write('epoch, timestamp, x, y, z, vx, vy, vz\n')
        for dataline in translation_estimates:
            f.write(",".join([str(item) for item in dataline]) + '\n')

    with open(prefix + '/angle.csv', 'w') as f:
        f.write('epoch, timestamp, roll, pitch, yaw, wx, wy, wz\n')
        for dataline in angle_estimates:
            f.write(",".join([str(item) for item in dataline]) + '\n')

    with open(prefix + '/lqr.csv', 'w') as f:
        f.write('epoch, timestamp, leftMotor, rightMotor, leftServo, rightServo, vbat\n')
        for dataline in lqr_output:
            f.write(",".join([str(item) for item in dataline]) + '\n')
    
mocap_thread.close()