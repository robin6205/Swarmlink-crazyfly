import time
import numpy as np

from hyunlabutils.mocap_thread import MocapThread
from hyunlabutils.avp import AVP

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator
from cflib.crazyflie.swarm import CachedCfFactory
from cflib.crazyflie.swarm import Swarm
from cflib.crazyflie.log import LogConfig

mocap_system_type = 'vicon'
host_name = '192.168.1.115'

L =  'radio://0/80/2M/E7E7E7E711'
# F1 = 'radio://0/80/2M/E7E7E7E712'
F2 = 'radio://0/80/2M/E7E7E7E713'
F3 = 'radio://0/80/2M/E7E7E7E714'
F4 = 'radio://0/80/2M/E7E7E7E716'

uris = {
    L,
    # F1,
    F2,
    F3,
    F4,
}

mocap_threads = {
    L:  [MocapThread(mocap_system_type, host_name, 'cf1')],
    # F1: [MocapThread(mocap_system_type, host_name, 'cf12')],
    F2: [MocapThread(mocap_system_type, host_name, 'cf2')],
    F3: [MocapThread(mocap_system_type, host_name, 'cf3')],
    F4: [MocapThread(mocap_system_type, host_name, 'cf4')],
}

formation = {
    L:  [(0.0, 0.0, 0.0)],
    # F1: [(0.4, 0.0, -0.4)],
    F2: [( 0.2, -0.2 * np.sqrt(3), -0.4)],
    F3: [(-0.4,               0.0, -0.4)],
    F4: [( 0.2,  0.2 * np.sqrt(3), -0.4)],
}

# colors = {
#     L:  [0x00007F00],
#     # F1: [0x00000000],
#     F2: [0x007F007F],
#     F3: [0x007F007F],
#     F4: [0x007F007F],
# }

landing = False

cflib.crtp.init_drivers()

def init(scf: SyncCrazyflie):
    cf = scf.cf

    # Set parameters
    cf.param.set_value('stabilizer.estimator', '2')
    cf.param.set_value('stabilizer.controller', '1') # 1: PID, 2: Mellinger, 5: Lee

    if cf.link_uri == L:
        cf.param.set_value('colorLedBot.wrgb8888', 0x007F007F)

    reset_estimator(cf)

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

def get_into_formation(scf: SyncCrazyflie, leader_position: tuple, relative_position: tuple):
    cf = scf.cf

    if cf.link_uri != L:
        cf.commander.send_position_setpoint(
            leader_position[0] + relative_position[0],
            leader_position[1] + relative_position[1],
            leader_position[2] + relative_position[2],
            0.0
        )

with Swarm(uris, factory=CachedCfFactory(rw_cache='./cache')) as swarm:
    # Start sending mocap data to the Crazyflies
    swarm.parallel_safe(lambda scf, mocap_thread: setattr(mocap_thread, 'cf', scf.cf), args_dict=mocap_threads)

    swarm.parallel_safe(init)

    leader_cf: Crazyflie = swarm._cfs[L].cf

    avp = AVP(leader_cf)

    # Log leader position
    logconf = LogConfig('', 100)
    logconf.add_variable('stateEstimate.x', 'float')
    logconf.add_variable('stateEstimate.y', 'float')
    logconf.add_variable('stateEstimate.z', 'float')
    leader_cf.log.add_config(logconf)

    def log_cb(timestamp, data, logconf: LogConfig):
        global landing
        if data['stateEstimate.z'] < 0.75:
            landing = True
        else:
            landing = False

        leader_position = (data['stateEstimate.x'], data['stateEstimate.y'], data['stateEstimate.z'])
        avp.update_leader_position(leader_position)
        swarm.parallel_safe(lambda scf, relative_position: get_into_formation(scf, leader_position, relative_position), args_dict=formation)
    logconf.data_received_cb.add_callback(log_cb)
    logconf.start()

    leader_cf.high_level_commander.takeoff(1.5, 3.0)
    time.sleep(4)

    avp.open()

    try:
        while not landing:
            time.sleep(0.1)
        
        avp.close()
        time.sleep(0.1)
        leader_cf.commander.send_notify_setpoint_stop()
        time.sleep(0.1)

        leader_cf.high_level_commander.land(0.05, 3.0)
        time.sleep(4)
    
    except KeyboardInterrupt:
        avp.close()

    logconf.stop()
    time.sleep(0.1)

    # Soft stop
    swarm.parallel_safe(lambda scf: scf.cf.commander.send_stop_setpoint())
    time.sleep(0.1)
    swarm.parallel_safe(lambda scf: scf.cf.commander.send_notify_setpoint_stop())
    time.sleep(0.1)
    swarm.parallel_safe(lambda scf: scf.cf.platform.send_arming_request(False))

for mocap_thread in mocap_threads.values():
    mocap_thread[0].close()