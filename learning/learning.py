import time
import keyboard
import numpy as np

from hyunlabutils.mocap_thread import MocapThread
from hyunlabutils.xbox360_controller import Xbox360Controller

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
rigid_body_name = 'cf07'

cflib.crtp.init_drivers()

mocap_thread = MocapThread(mocap_system_type, host_name, rigid_body_name)

running = True

NOMINAL_CONTROLLER_PID = '1'
NOMINAL_CONTROLLER_LQR = '2'

LEARNING_TYPE_DISABLED = '0'
LEARNING_TYPE_LINEAR_MODEL = '1'
LEARNING_TYPE_NONLINEAR_MODEL = '2'
LEARNING_TYPE_TRAINING = '3'

# Helper functions for moving the Crazyflie
def moveToPoseLQR(cf: Crazyflie, z, time_s):
    cf.param.set_value('ILBC.nominal_controller', NOMINAL_CONTROLLER_LQR)
    time.sleep(0.1)

    moveToPose(cf, (0.0, 0.0, z, 0.0, 0.0, 0.0), time_s)

def moveToPosePID(cf: Crazyflie, pose: tuple, time_s):
    cf.param.set_value('ILBC.nominal_controller', NOMINAL_CONTROLLER_PID)
    time.sleep(0.1)

    moveToPose(cf, pose, time_s)

def moveToPose(cf: Crazyflie, pose: tuple, time_s):
    x, y, z, roll, pitch, yaw = pose

    for _ in range(int(time_s * 10)):
        cf.commander.send_position_setpoint(x, y, z, np.rad2deg(yaw))
        time.sleep(0.1)
    
    if roll != 0.0 or pitch != 0.0:
        for _ in range(2):
            cf.commander.send_zdistance_setpoint(np.rad2deg(roll), np.rad2deg(pitch), 0.0, z)
            time.sleep(0.1)

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # Start sending mocap data to the Crazyflie
    mocap_thread.cf = cf

    # Set parameters
    cf.param.set_value('stabilizer.estimator', '2') # 2: Kalman 3: UKF
    cf.param.set_value('ILBC.nominal_controller', NOMINAL_CONTROLLER_PID)
    cf.param.set_value('ILBC.learning_type', LEARNING_TYPE_DISABLED)

    reset_estimator(cf)
    
    try:
        # Arm the Crazyflie
        cf.platform.send_arming_request(True)
        time.sleep(1)

        # Start logging
        cf.param.set_value('usd.logging', '1')

        # Choose automatic or manual control
        print('Press "a" for automatic control and "m" for manual control: ', end='', flush=True)
        control_mode = keyboard.read_key()
        time.sleep(0.1)
        print()

        # Print console data
        cf.console.receivedChar.add_callback(print)

        # Automatic control
        if control_mode == 'a':
            # Takeoff to 1.5m using PID
            moveToPosePID(cf, (0.0, 0.0, 1.5, 0.0, 0.0, 0.0), 5.0)

            # Move to an initial condition
            # moveToPosePID(cf, (-1.0, -1.0, 1.25, 0.0, 0.0, 3.0), 5.0) # testing
            # moveToPosePID(cf, (-1.84738342, 0.83975638, 1.43840923, 0.0, 0.0, 1.40407312), 5.0) # training
            # moveToPosePID(cf, (-0.28604875, -1.39897739, 1.5326448, 0.0, 0.0, 1.86580041), 5.0) # training
            moveToPosePID(cf, (-1.97925169, 0.00562378, 1.49577329, 0.0, 0.0, -2.30071692), 5.0) # training

            # Go to the equilibrium with LQR
            cf.param.set_value('ILBC.learning_type', LEARNING_TYPE_TRAINING)
            moveToPoseLQR(cf, 2.5, 8.0)

            # Land using PID
            cf.param.set_value('ILBC.learning_type', LEARNING_TYPE_DISABLED)
            moveToPosePID(cf, (-0.1, 0.0, 0.9, 0.0, 0.0, 0.0), 4.0)

            # Soft stop
            cf.commander.send_stop_setpoint()
            time.sleep(0.1)
            cf.commander.send_notify_setpoint_stop()
            time.sleep(0.1)

        # Manual control
        elif control_mode == 'm':
            xbox = Xbox360Controller()

            def flight_controls(backward, right, down, _):
                x = right + 1.5
                y = -backward
                z = 1 - down
                cf.commander.send_position_setpoint(x, y, z, 0)
            xbox.add_flight_controls([Xbox360Controller.LJ_V,
                                      Xbox360Controller.LJ_H,
                                      Xbox360Controller.RJ_V,
                                      Xbox360Controller.RJ_H], flight_controls)

            def stop():
                global running
                running = False
            xbox.add_button_press_callback(Xbox360Controller.A, stop)
            
            def estop():
                global running
                running = False
                cf.loc.send_emergency_stop()
            xbox.add_button_press_callback(Xbox360Controller.B, estop)

            # Switch to PID nominal controller
            xbox.add_button_press_callback(Xbox360Controller.X, lambda: cf.param.set_value('ILBC.nominal_controller', NOMINAL_CONTROLLER_PID))

            # Switch to LQR nominal controller
            xbox.add_button_press_callback(Xbox360Controller.Y, lambda: cf.param.set_value('ILBC.nominal_controller', NOMINAL_CONTROLLER_LQR))

            # Switch between learning types
            xbox.add_button_press_callback(Xbox360Controller.BACK, lambda: cf.param.set_value('ILBC.learning_type', LEARNING_TYPE_DISABLED))
            xbox.add_button_press_callback(Xbox360Controller.START, lambda: cf.param.set_value('ILBC.learning_type', LEARNING_TYPE_LINEAR_MODEL))
            xbox.add_button_press_callback(Xbox360Controller.XBOX, lambda: cf.param.set_value('ILBC.learning_type', LEARNING_TYPE_NONLINEAR_MODEL))

            xbox.open()
            print('Ready to fly!')

            while running:
                time.sleep(0.1)
            
            xbox.close()
            time.sleep(0.1)

            # Soft stop
            cf.commander.send_stop_setpoint()
            time.sleep(0.1)
            cf.commander.send_notify_setpoint_stop()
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

mocap_thread.close()