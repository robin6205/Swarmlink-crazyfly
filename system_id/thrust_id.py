import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.log import LogConfig

uri = 'radio://0/80/2M/E7E7E7E702'

cflib.crtp.init_drivers()

with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # Logging
    logconf = LogConfig('', 100)
    logconf.add_variable('pm.vbat', 'float')
    cf.log.add_config(logconf)
    logconf.data_received_cb.add_callback(lambda timestamp, data, logconf: print(data['pm.vbat']))
    logconf.start()

    # Direct PWM control
    cf.param.set_value('motorPowerSet.enable', 1)
    cf.param.set_value('motorPowerSet.m1', 0xFFFF)
    cf.param.set_value('motorPowerSet.m2', 0xFFFF)
    cf.param.set_value('motorPowerSet.m3', 0xFFFF)
    cf.param.set_value('motorPowerSet.m4', 0xFFFF)

    time.sleep(10)

    # Torque to thrust measurement
    cf.param.set_value('motorPowerSet.m2', 0)
    cf.param.set_value('motorPowerSet.m4', 0)

    time.sleep(10)

    # Turn off motors
    cf.param.set_value('motorPowerSet.enable', 0)
    time.sleep(1)

    logconf.stop()