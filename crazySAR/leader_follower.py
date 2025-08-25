import time
import keyboard
import csv
import numpy as np
import sys

sys.path.append('/home/jonat/crazyflie_scripts_cflib')
from utils.mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator
from cflib.crazyflie.swarm import CachedCfFactory
from cflib.crazyflie.swarm import Swarm
from cflib.crazyflie.log import LogConfig

from cfclient.utils.input import JoystickReader

# Suppress warning from keyboard module
import warnings
warnings.filterwarnings("ignore", category=DeprecationWarning)

mocap_system_type = 'vicon'
host_name = '192.168.1.115'
input_map_name = 'xbox360_mode1'

LEADER    = 'radio://0/80/2M/E7E7E7E702'
FOLLOWER1 = 'radio://0/80/2M/E7E7E7E703'
# FOLLOWER2 = 'radio://0/80/2M/E7E7E7E706'
# FOLLOWER3 = 'radio://0/80/2M/E7E7E7E703'
# FOLLOWER4 = 'radio://0/80/2M/E7E7E7E702'

uris = {
    LEADER,
    FOLLOWER1,
    # FOLLOWER2,
    # FOLLOWER3,
    # FOLLOWER4,
}

mocap_threads = {
    LEADER:    [MocapThread(mocap_system_type, host_name, 'cf02')],
    FOLLOWER1: [MocapThread(mocap_system_type, host_name, 'cf05')],
    # FOLLOWER2: [MocapThread(mocap_system_type, host_name, 'cf06')],
    # FOLLOWER3: [MocapThread(mocap_system_type, host_name, 'cf05')],
    # FOLLOWER4: [MocapThread(mocap_system_type, host_name, 'cf02')],
}

init_args = { # ctrlLee2.node, ctrlLee2.parent
    LEADER:    [0, 0],
    FOLLOWER1: [1, 0],
    # FOLLOWER2: [2, 1],
    # FOLLOWER3: [3, 0],
    # FOLLOWER4: [4, 3],
}

flap_freq = 0.25 # Hz

cflib.crtp.init_drivers()

def init(scf: SyncCrazyflie, node: int, parent: int):
    cf = scf.cf

    # Set parameters
    # cf.param.set_value('locSrv.extPosStdDev', 0.001)
    # cf.param.set_value('locSrv.extQuatStdDev', 0.05)
    
    cf.param.set_value('stabilizer.estimator', '2')
    cf.param.set_value('stabilizer.controller', '6')

    cf.param.set_value('ctrlLee2.node', node)
    cf.param.set_value('ctrlLee2.parent', parent)

    cf.param.set_value('ctrlLee2.kx_rob', 5.0)
    cf.param.set_value('ctrlLee2.kv_rob', 5.0)
    cf.param.set_value('ctrlLee2.ki_rob', 2.0)

    cf.param.set_value('ctrlLee2.kR_geo', 5.0)
    cf.param.set_value('ctrlLee2.kv_geo', 5.0)

    cf.param.set_value('ctrlLee2.flap_freq', 2*np.pi * flap_freq)
    cf.param.set_value('ctrlLee2.flap_amp', np.pi/8)
    cf.param.set_value('ctrlLee2.flap_phase', -0.2)

    cf.param.set_value('ctrlLee2.disable_props', 0)

    reset_estimator(cf)

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

with Swarm(uris, factory=CachedCfFactory(rw_cache='./cache')) as swarm:
    # Start sending mocap data to the Crazyflies
    swarm.parallel_safe(lambda scf, mocap_thread: setattr(mocap_thread, 'cf', scf.cf), args_dict=mocap_threads)

    # Initialize all Crazyflies
    swarm.parallel_safe(init, args_dict=init_args)

    # Initialize loggers
    file = dict()
    writer = dict()
    logconf = dict()

    for uri in uris:
        file[uri] = open(f'crazySAR/log{uri[-2:]}.csv', 'w', newline='')
        writer[uri] = csv.writer(file[uri])
        writer[uri].writerow(['time', 'eR', 'ev1', 'ev2'])
          
        logconf[uri] = LogConfig('', 100)
        logconf[uri].add_variable('ctrlLee2.t', 'float')
        logconf[uri].add_variable('ctrlLee2.eR_geo', 'float')
        logconf[uri].add_variable('ctrlLee2.ev1_geo', 'float')
        logconf[uri].add_variable('ctrlLee2.ev2_geo', 'float')
        swarm._cfs[uri].cf.log.add_config(logconf[uri])
        logconf[uri].data_received_cb.add_callback(lambda timestamp, data, logconf: writer[logconf.cf.link_uri].writerow([data['ctrlLee2.t'], data['ctrlLee2.eR_geo'], data['ctrlLee2.ev1_geo'], data['ctrlLee2.ev2_geo']]))
        logconf[uri].start()

    leader: Crazyflie = swarm._cfs[LEADER].cf

    # Choose automatic or manual control
    print('Press "a" for automatic control or "m" for manual control:', end=' ', flush=True)
    control_mode = keyboard.read_key()
    time.sleep(0.1)
    print()
    
    # Automatic control
    if control_mode == 'a':
        # Leader take off
        leader.high_level_commander.takeoff(2.0, 3.0)
        print('Taking off...')
    
    # Manual control
    elif control_mode == 'm':
        # Send a new setpoint to the leader whenever the joystick is moved
        joystick_reader = JoystickReader()
        joystick_reader.input_updated.add_callback(leader.commander.send_setpoint)

        # Get list of connected devices
        devices_list = joystick_reader.available_devices()

        if len(devices_list) > 0:
            device_name = devices_list[0].name

            # Start getting input data from the device
            joystick_reader.start_input(device_name)

            # Set mapping from the joystick to setpoints from a built-in configuration
            joystick_reader.set_input_map(device_name, input_map_name)

            print('Ready to fly!')

        else:
            print("No joystick devices found. Please connect a joystick and try again.")
            exit()
    
    else:
        print('Invalid key. Exiting...')

    # In-flight keyboard options
    while True:
        key = keyboard.read_key()

        if control_mode == 'a':
            # Move leader
            if key == 'up':
                leader.high_level_commander.go_to(0.0, 0.5, 0.0, 0.0, 2.0, relative=True)
            elif key == 'down':
                leader.high_level_commander.go_to(0.0, -0.5, 0.0, 0.0, 2.0, relative=True)
            elif key == 'left':
                leader.high_level_commander.go_to(-0.5, 0.0, 0.0, 0.0, 2.0, relative=True)
            elif key == 'right':
                leader.high_level_commander.go_to(0.5, 0.0, 0.0, 0.0, 2.0, relative=True)
            
            # Soft landing
            if key == 'l':
                leader.high_level_commander.land(1.0, 2.0)
                time.sleep(3)
                break
        
        # Change trajectory
        if key in ['0', '1', '2', '3', '4', '5']:
            swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', int(key)))
            # print(f'\nSetting trajectory to {key}')

        # Change flapping frequency
        if key == 'f':
            flap_freq += 0.125
            swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.flap_freq', 2*np.pi * flap_freq))
        elif key == 's':
            flap_freq -= 0.125
            swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.flap_freq', 2*np.pi * flap_freq))
        
        # Adjust follower yaw
        if key == 'y':
            while keyboard.is_pressed('y'):
                time.sleep(0.1)
            key2 = keyboard.read_key()
            yaw = float(swarm._cfs[f'radio://0/80/2M/E7E7E7E70{key2}'].cf.param.get_value('ctrlLee2.follower_yaw'))
            swarm._cfs[f'radio://0/80/2M/E7E7E7E70{key2}'].cf.param.set_value('ctrlLee2.follower_yaw', yaw + np.pi/4)
        elif key == 'u':
            while keyboard.is_pressed('u'):
                time.sleep(0.1)
            key2 = keyboard.read_key()
            yaw = float(swarm._cfs[f'radio://0/80/2M/E7E7E7E70{key2}'].cf.param.get_value('ctrlLee2.follower_yaw'))
            swarm._cfs[f'radio://0/80/2M/E7E7E7E70{key2}'].cf.param.set_value('ctrlLee2.follower_yaw', yaw - np.pi/4)
        
        # Kill all immediately
        if key == 'space':
            break
    print()

    # Emergency stop all (only way to kill the followers)
    swarm.parallel_safe(lambda scf: scf.cf.loc.send_emergency_stop())

    for uri in uris:
        logconf[uri].stop()
        time.sleep(0.1)
        file[uri].close()

for mocap_thread in mocap_threads.values():
    mocap_thread[0].close()