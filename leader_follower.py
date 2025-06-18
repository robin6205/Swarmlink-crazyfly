import time
import numpy as np
import keyboard
import csv

from mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator

from cflib.crazyflie.swarm import CachedCfFactory
from cflib.crazyflie.swarm import Swarm

from cflib.crazyflie.log import LogConfig

# Suppress warning from keyboard module
import warnings
warnings.filterwarnings("ignore", category=DeprecationWarning)

mocap_system_type = 'vicon'
host_name = '192.168.1.115'

LEADER    = 'radio://0/80/2M/E7E7E7E704'
FOLLOWER1 = 'radio://0/80/2M/E7E7E7E705'
FOLLOWER2 = 'radio://0/80/2M/E7E7E7E706'

uris = {
    LEADER,
    FOLLOWER1,
    FOLLOWER2,
}

mocap_threads = {
    LEADER:    [MocapThread(mocap_system_type, host_name, 'cf04')],
    FOLLOWER1: [MocapThread(mocap_system_type, host_name, 'cf05')],
    FOLLOWER2: [MocapThread(mocap_system_type, host_name, 'cf06')],
}

init_args = { # ctrlLee2.node, ctrlLee2.parent
    LEADER:    [0, 0],
    FOLLOWER1: [1, 0],
    FOLLOWER2: [2, 1],
}

cflib.crtp.init_drivers()

def init(scf: SyncCrazyflie, node: int, parent: int):
    cf = scf.cf

    # Set parameters
    cf.param.set_value('locSrv.extPosStdDev', 0.001)
    cf.param.set_value('locSrv.extQuatStdDev', 0.05)
    
    cf.param.set_value('stabilizer.estimator', '2')
    cf.param.set_value('stabilizer.controller', '6')

    cf.param.set_value('ctrlLee2.node', node)
    cf.param.set_value('ctrlLee2.parent', parent)

    cf.param.set_value('ctrlLee2.m', 0.04)

    reset_estimator(cf)

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

with Swarm(uris, factory=CachedCfFactory(rw_cache='./cache')) as swarm:
    # Start sending mocap data to the Crazyflies
    swarm.parallel_safe(lambda scf, mocap_thread: setattr(mocap_thread, 'cf', scf.cf), args_dict=mocap_threads)

    # Initialize all Crazyflies
    swarm.parallel_safe(init, args_dict=init_args)

    # Initialize logger
    file = open('log.csv', 'w', newline='')
    writer = csv.writer(file)
    writer.writerow(['timestamp', 'length'])

    logconf = LogConfig('Length', 100)
    logconf.add_variable('ctrlLee2.l', 'float')
    swarm._cfs[FOLLOWER1].cf.log.add_config(logconf)
    logconf.data_received_cb.add_callback(lambda timestamp, data, logconf: writer.writerow([timestamp, data['ctrlLee2.l']]))
    logconf.start()

    leader: Crazyflie = swarm._cfs[LEADER].cf

    # Leader take off
    leader.high_level_commander.takeoff(2.0, 3.0)
    print('Taking off...')

    while True:
        key = keyboard.read_key()
        
        # Move leader
        if key == 'up':
            leader.high_level_commander.go_to(0.0, 0.5, 0.0, 0.0, 2.0, relative=True)
        elif key == 'down':
            leader.high_level_commander.go_to(0.0, -0.5, 0.0, 0.0, 2.0, relative=True)
        elif key == 'left':
            leader.high_level_commander.go_to(-0.5, 0.0, 0.0, 0.0, 2.0, relative=True)
        elif key == 'right':
            leader.high_level_commander.go_to(0.5, 0.0, 0.0, 0.0, 2.0, relative=True)
        
        # Change trajectory
        if key in ['0', '1', '2', '3', '4', '5']:
            swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', int(key)))
            # print(f'\nSetting trajectory to {key}')
        
        # Soft landing
        if key == 'l':
            leader.high_level_commander.land(1.0, 2.0)
            # print('\nLanding...')
            time.sleep(3)
            break
        
        # Kill immediately
        if key == 'space':
            # print('\nKILL THEM ALL')
            break
    print()

    # Emergency stop all (only way to kill the followers)
    swarm.parallel_safe(lambda scf: scf.cf.loc.send_emergency_stop())

    logconf.stop()
    file.close()

for mocap_thread in mocap_threads.values():
    mocap_thread[0].close()