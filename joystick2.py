from utils.xbox360_controller import Xbox360Controller

import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

from cfclient.utils.config import Config

# Crazyflie URI
uri = 'radio://0/80/2M/E7E7E7E7E7'

cflib.crtp.init_drivers()

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

    xbox = Xbox360Controller()

    def flight_controls(roll, pitch, yawrate, thrust):
        roll = roll * Config().get("max_rp")
        pitch = -pitch * Config().get("max_rp")
        yawrate = 0 # yawrate * Config().get("max_yaw")
        thrust = int(-thrust * 0xFFFF if -thrust > 0 else 0)
        cf.commander.send_setpoint(roll, pitch, yawrate, thrust)
    
    xbox.add_flight_controls([0, 1, 3, 4], flight_controls)
    xbox.add_button(1, lambda: cf.loc.send_emergency_stop())
    xbox.add_axis(2, print)

    xbox.open()
    print('Ready to fly!')

    try:
        while True:
            time.sleep(0.1)

    except KeyboardInterrupt:
        pass

    xbox.close()