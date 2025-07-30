import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

import cfclient
from cfclient.utils.input import JoystickReader

# Crazyflie URI
uri = 'radio://0/80/2M/E7E7E7E7E7'

# Mapping configuration to use based on the input device
input_map_name = 'xbox360_mode1' # Options: 'PS4_Mode_2', 'Generic_OS_X', 'PS4_Mode_1', 'xbox360_mode1', 'PS4_shoulder_btns_yaw', 'PS3_Mode_1', 'PS3_Mode_2', 'Joystick', 'PS3_Mode_3'

cflib.crtp.init_drivers()

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache=cfclient.config_path + '/cache')) as scf:
    cf = scf.cf

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

    # Send a new setpoint whenever the joystick is moved
    joystick_reader = JoystickReader()
    joystick_reader.input_updated.add_callback(cf.commander.send_setpoint)

    # Get list of connected devices
    devices_list = joystick_reader.available_devices()

    if len(devices_list) > 0:
        device_name = devices_list[0].name

        # Start getting input data from the device
        joystick_reader.start_input(device_name)

        # Set mapping from the joystick to setpoints from a built-in configuration
        joystick_reader.set_input_map(device_name, input_map_name)

        print('Ready to fly!')

    else:
        print("No joystick devices found. Please connect a joystick and try again.")
        exit()

    # Run until Ctrl+C is pressed
    try:
        while True:
            time.sleep(0.1)
        
    except KeyboardInterrupt:
        pass