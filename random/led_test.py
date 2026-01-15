import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

uri = 'radio://0/80/2M/E7E7E7E711'

cflib.crtp.init_drivers()

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    cf.param.set_value('led.bitmask', 0b10010100)
    time.sleep(1)

    cf.param.set_value('led.bitmask', 0b10001010)
    time.sleep(1)

    cf.param.set_value('led.bitmask', 0)
    time.sleep(1)