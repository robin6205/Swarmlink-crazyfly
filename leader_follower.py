import time
import numpy as np

from mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator

from cflib.crazyflie.swarm import CachedCfFactory
from cflib.crazyflie.swarm import Swarm

mocap_system_type = 'vicon'
host_name = '192.168.1.115'

LEADER = 'radio://0/80/2M/E7E7E7E703'
FOLLOWER1 = 'radio://0/80/2M/E7E7E7E704'
FOLLOWER2 = 'radio://0/80/2M/E7E7E7E705'

uris = {
    LEADER,
    FOLLOWER1,
    FOLLOWER2,
}

mocap_threads = {
    LEADER:    [MocapThread(mocap_system_type, host_name, 'cf_mocap_1')],
    FOLLOWER1: [MocapThread(mocap_system_type, host_name, 'cf_mocap_2')],
    FOLLOWER2: [MocapThread(mocap_system_type, host_name, 'cf_mocap_3')],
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

def leader(scf: SyncCrazyflie):
    cf = scf.cf
    
    # Take off
    cf.high_level_commander.takeoff(1.0, 2.5)
    print('Taking off...')
    time.sleep(3)

    # Hold position
    cf.high_level_commander.go_to(0.0, 0.0, 1.0, 0.0, 2.5)
    print('Holding position...')
    time.sleep(3)

    # Land
    cf.commander.send_notify_setpoint_stop()
    cf.high_level_commander.land(0.0, 2.0)
    print('Landing...')
    time.sleep(3)

    # Turn off motors
    cf.high_level_commander.stop()

if __name__ == '__main__':
    with Swarm(uris, factory=CachedCfFactory(rw_cache='./cache')) as swarm:
        # Start sending mocap data to the Crazyflies
        swarm.parallel_safe(lambda scf, mocap_thread: setattr(mocap_thread, 'cf', scf.cf), args_dict=mocap_threads)

        swarm.parallel_safe(init)
        leader(swarm._cfs[LEADER])

    for mocap_thread in mocap_threads.values():
        mocap_thread[0].close()