import time
import sys
import keyboard
import numpy as np

sys.path.append('/home/jonat/crazyflie-scripts-cflib')
from utils.mocap_thread import MocapThread
from utils.xbox360_controller import Xbox360Controller

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator

# Suppress warning from keyboard module
import warnings
warnings.filterwarnings("ignore", category=DeprecationWarning)

mocap_system_type = 'vicon'

# host name of the mocap computer
# make sure you are connected to the same network (HyunLab-B022C)
host_name = '192.168.1.115'

# change the URI. 
# example: 'radio://0/80/2M/E7E7E7E705'
uri = 'radio://0/80/2M/E7E7E7E707'

# change the rigid body name to match Vicon object
# example: 'cf05'
rigid_body_name = 'cf05'

cflib.crtp.init_drivers()

mocap_thread = MocapThread(mocap_system_type, host_name, rigid_body_name)

running = True

def moveLQR(cf: Crazyflie):
    cf.param.set_value('ILBC.nominal_controller', '2')
    time.sleep(0.1)

    for _ in range(30):
        cf.commander.send_position_setpoint(0.0, 0.0, 1.5, 0)
        time.sleep(0.1)

def movePID(cf: Crazyflie, x, y, z, roll, pitch, yaw):
    cf.param.set_value('ILBC.nominal_controller', '1')
    time.sleep(0.1)

    for _ in range(50):
        cf.commander.send_position_setpoint(x, y, z, np.rad2deg(yaw))
        time.sleep(0.1)
    
    for _ in range(2):
        cf.commander.send_zdistance_setpoint(np.rad2deg(roll), np.rad2deg(pitch), 0.0, z)
        time.sleep(0.1)

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # Start sending mocap data to the Crazyflie
    mocap_thread.cf = cf

    # Set parameters
    cf.param.set_value('stabilizer.estimator', '2') # 2: Kalman
    cf.param.set_value('ILBC.nominal_controller', '1') # 1: PID, 2: LQR
    cf.param.set_value('ILBC.use_nominal', '1') # 0: learned, 1: nominal

    reset_estimator(cf)
    
    try:
        # Arm the Crazyflie
        cf.platform.send_arming_request(True)
        time.sleep(1)

        # Start logging
        cf.param.set_value('usd.logging', '1')

        # Choose automatic or manual control
        print('Press "a" for automatic control, "m" for manual control, or "d" for data collection: ', end='', flush=True)
        control_mode = keyboard.read_key()
        time.sleep(0.1)
        print()

        xbox = None

        # Automatic control
        if control_mode == 'a':
            for i in range(50):
                cf.commander.send_position_setpoint(0, 0, 1.0, 0)
                time.sleep(0.1)

            cf.param.set_value('ILBC.nominal_controller', '2')
            time.sleep(0.1)

            for i in range(50):
                cf.commander.send_position_setpoint(0.0, 0.0, 1.5, 0)
                time.sleep(0.1)

            cf.param.set_value('ILBC.nominal_controller', '1')
            time.sleep(0.1)
            
            for i in range(20):
                cf.commander.send_position_setpoint(-5.0, 1.0, 1.5, 0)
                time.sleep(0.1)

            cf.param.set_value('ILBC.nominal_controller', '2')
            time.sleep(0.1)

            for i in range(50):
                cf.commander.send_position_setpoint(0.0, 0.0, 1.5, 0)
                time.sleep(0.1)
            
            cf.param.set_value('ILBC.nominal_controller', '1')
            time.sleep(0.1)
            
            for i in range(50):
                cf.commander.send_position_setpoint(-2.0, 0, 2.5, -90)
                time.sleep(0.1)
            
            cf.param.set_value('ILBC.nominal_controller', '2')
            time.sleep(0.1)
            
            for i in range(50):
                cf.commander.send_position_setpoint(0.0, 0.0, 1.5, 0)
                time.sleep(0.1)

            cf.param.set_value('ILBC.nominal_controller', '1')
            time.sleep(0.1)

            for i in range(30):
                cf.commander.send_position_setpoint(0.0, 0.0, 0.2, 0)
                time.sleep(0.1)
            
            cf.loc.send_emergency_stop()

        # Data collection
        elif control_mode == 'd':
            movePID(cf, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0)
            # movePID(cf, 1.5, 1.0, 1.22767688, 0.6416852, 0.64189086, -0.83403259)
            movePID(cf, -0.12187308, 0.42457685, 1.28, -0.75167334, 0.02630576, -1.61236867)
            # movePID(cf, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0)
            moveLQR(cf)
            movePID(cf, 0.0, 0.0, 0.2, 0.0, 0.0, 0.0)
            cf.loc.send_emergency_stop()

        # Manual control
        elif control_mode == 'm':
            xbox = Xbox360Controller()

            def flight_controls(backward, right, down, _):
                x = right
                y = -backward
                z = 1 - down
                cf.commander.send_position_setpoint(x, y, z, 0)
            xbox.add_flight_controls([Xbox360Controller.LJ_V,
                                      Xbox360Controller.LJ_H,
                                      Xbox360Controller.RJ_V,
                                      Xbox360Controller.RJ_H], flight_controls)

            def estop():
                global running
                running = False
                cf.loc.send_emergency_stop()
            xbox.add_button_press_callback(Xbox360Controller.B, estop)

            # Switch to PID nominal controller
            xbox.add_button_press_callback(Xbox360Controller.X, lambda: cf.param.set_value('ILBC.nominal_controller', '1'))

            # Switch to LQR nominal controller
            xbox.add_button_press_callback(Xbox360Controller.Y, lambda: cf.param.set_value('ILBC.nominal_controller', '2'))

            xbox.open()
            print('Ready to fly!')

            while running:
                time.sleep(0.1)
        
        else:
            print('Invalid key. Exiting...')
            exit()

    except KeyboardInterrupt:
        # press Ctrl+C to immediately send an emergency stop signal
        print('Emergency stop!')
        cf.loc.send_emergency_stop()

    # Stop logging and close log file
    cf.param.set_value('usd.logging', '0')
    time.sleep(0.1)

    if xbox is not None:
        xbox.close()

mocap_thread.close()