from utils.xbox360_controller import Xbox360Controller

import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

# Crazyflie URI
uri = 'radio://0/80/2M/E7E7E7E7E7'

cflib.crtp.init_drivers()

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

    xbox = Xbox360Controller(cf)

    xbox.add_manual_flight_controls()
    xbox.add_button_press_callback(1, lambda: cf.loc.send_emergency_stop())
    xbox.add_axis_callback(2, print)

    xbox.open()
    print('Ready to fly!')

    try:
        while True:
            time.sleep(0.1)

    except KeyboardInterrupt:
        pass

    xbox.close()