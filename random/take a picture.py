import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

uri = 'radio://0/80/2M/E7E7E7E7E7'

cflib.crtp.init_drivers()

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    cf.param.set_value('led.bitmask', 0b10000000)
    cf.param.set_value('motorPowerSet.enable', 2)
    cf.param.set_value('motorPowerSet.m1', 5000)
    time.sleep(10)

    cf.param.set_value('motorPowerSet.enable', 0)
    time.sleep(0.1)