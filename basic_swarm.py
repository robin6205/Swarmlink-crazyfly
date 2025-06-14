import time
import numpy as np

from mocap_wrapper import MocapWrapper

import cflib.crtp
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils import uri_helper
from cflib.utils.reset_estimator import reset_estimator

from cflib.crazyflie.swarm import CachedCfFactory
from cflib.crazyflie.swarm import Swarm

host_name = '192.168.1.115'
mocap_system_type = 'vicon'


uris = [
    uri_helper.uri_from_env(default='radio://0/80/2M/E7E7E7E704'),
    uri_helper.uri_from_env(default='radio://0/80/2M/E7E7E7E705')
]

rigid_body_names = [
    'cf_mocap_1',
    'cf_mocap_2'
]

cflib.crtp.init_drivers()

mocap_wrappers = [
    MocapWrapper(mocap_system_type, host_name, rigid_body_names[0]),
    MocapWrapper(mocap_system_type, host_name, rigid_body_names[1])
]

def init(scf: SyncCrazyflie):
    cf = scf.cf

    # Set parameters
    cf.param.set_value('locSrv.extPosStdDev', 0.001)
    cf.param.set_value('locSrv.extQuatStdDev', 0.05)
    
    cf.param.set_value('stabilizer.estimator', '2')
    cf.param.set_value('stabilizer.controller', '2') # 1: PID, 2: Mellinger, 5: Lee

    reset_estimator(cf)

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

def flight(scf: SyncCrazyflie):
    cf = scf.cf
    
    # Take off
    cf.high_level_commander.takeoff(1.0, 2.0)
    print('Taking off...')
    time.sleep(3)

    # Land
    cf.commander.send_notify_setpoint_stop()
    cf.high_level_commander.land(0.0, 2.0)
    print('Landing...')
    time.sleep(3)

    # Turn off motors
    cf.high_level_commander.stop()

with Swarm(uris, factory=CachedCfFactory(rw_cache='./cache')) as swarm:
    # Start sending mocap data to the Crazyflies
    mocap_wrappers[0].cf = swarm.cf(uris[0])
    mocap_wrappers[1].cf = swarm.cf(uris[1])

    swarm.reset_estimators()

    swarm.parallel_safe(init)
    swarm.parallel_safe(flight)

mocap_wrappers[0].close()
mocap_wrappers[1].close()