import time
import numpy as np

from utils.mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator

from cflib.crazyflie.swarm import CachedCfFactory
from cflib.crazyflie.swarm import Swarm

mocap_system_type = 'vicon'
host_name = '192.168.1.115'

URI1 = 'radio://0/80/2M/E7E7E7E703'
URI2 = 'radio://0/80/2M/E7E7E7E705'

uris = {
    URI1,
    URI2,
}

mocap_threads = {
    URI1: [MocapThread(mocap_system_type, host_name, 'cf_mocap_1')],
    URI2: [MocapThread(mocap_system_type, host_name, 'cf_mocap_3')],
}

cflib.crtp.init_drivers()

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

    # Go to position
    if cf.link_uri == URI1:
        cf.high_level_commander.go_to(0.0, 0.0, 1.0, 0.0, 2.0)
    elif cf.link_uri == URI2:
        cf.high_level_commander.go_to(1.0, 0.0, 1.0, 0.0, 2.0)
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
    swarm.parallel_safe(lambda scf, mocap_thread: setattr(mocap_thread, 'cf', scf.cf), args_dict=mocap_threads)

    swarm.parallel_safe(init)
    swarm.parallel_safe(flight)

for mocap_thread in mocap_threads.values():
    mocap_thread[0].close()