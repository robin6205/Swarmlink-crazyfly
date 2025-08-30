import time
import keyboard
import csv
import numpy as np
import sys
import shutil

sys.path.append('/home/jonat/crazyflie_scripts_cflib')
from utils.mocap_thread import MocapThread

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator
from cflib.crazyflie.swarm import CachedCfFactory, Swarm
from cflib.crazyflie.log import LogConfig

import cfclient
from cfclient.utils.input import JoystickReader

# Suppress warning from keyboard module
import warnings
warnings.filterwarnings("ignore", category=DeprecationWarning)

mocap_system_type = 'vicon'
host_name = '192.168.1.115'
input_map_name = 'xbox360_crazySAR'

CF01 = 'radio://0/80/2M/E7E7E7E701'
CF02 = 'radio://0/80/2M/E7E7E7E702'
CF03 = 'radio://0/80/2M/E7E7E7E703'
CF04 = 'radio://0/80/2M/E7E7E7E704'
CF05 = 'radio://0/80/2M/E7E7E7E705'
CF06 = 'radio://0/80/2M/E7E7E7E706'

uris = {
    CF02,
    # CF03,
    CF04,
    # CF06,
}

mocap_threads = {
    # CF01: [MocapThread(mocap_system_type, host_name, 'cf01')],
    CF02: [MocapThread(mocap_system_type, host_name, 'cf02')],
    # CF03: [MocapThread(mocap_system_type, host_name, 'cf05')],
    CF04: [MocapThread(mocap_system_type, host_name, 'cf04')],
    # CF05: [MocapThread(mocap_system_type, host_name, 'cf05')],
    # CF06: [MocapThread(mocap_system_type, host_name, 'cf06')],
}

node_parent_dict = { # ctrlLee2.node, ctrlLee2.parent
    CF02: [0, 0],
    CF03: [1, 0],
    CF04: [3, 0],
    CF06: [2, 1],
}

leader_move_increment = 0.5 # m

cflib.crtp.init_drivers()

def init(scf: SyncCrazyflie):
    cf = scf.cf

    # Set parameters
    # cf.param.set_value('locSrv.extPosStdDev', 0.001)
    # cf.param.set_value('locSrv.extQuatStdDev', 0.05)
    
    cf.param.set_value('stabilizer.estimator', '2')
    cf.param.set_value('stabilizer.controller', '6')

    cf.param.set_value('ctrlLee2.kx_rob', 5.0)
    cf.param.set_value('ctrlLee2.kv_rob', 5.0)
    cf.param.set_value('ctrlLee2.ki_rob', 2.0)

    cf.param.set_value('ctrlLee2.kR_geo', 5.0)
    cf.param.set_value('ctrlLee2.kv_geo', 5.0)

    cf.param.set_value('ctrlLee2.flap_freq', 2*np.pi * 0.25) # 0.25 Hz default
    cf.param.set_value('ctrlLee2.flap_amp', np.pi/8)
    cf.param.set_value('ctrlLee2.flap_phase', -0.2)

    cf.param.set_value('ctrlLee2.disable_props', 0)

    reset_estimator(cf)

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

def find_key(my_dict: dict, value_to_find):
    for key, value in my_dict.items():
        if value == value_to_find:
            return key
    exit()

def set_node_parent(scf: SyncCrazyflie, node: int, parent: int):
    cf = scf.cf
    cf.param.set_value('ctrlLee2.node', node)
    cf.param.set_value('ctrlLee2.parent', parent)

def get_leader_cf(swarm: Swarm):
    leader_uri = find_key(node_parent_dict, [0, 0])
    leader: Crazyflie = swarm._cfs[leader_uri].cf
    return leader

with Swarm(uris, factory=CachedCfFactory(rw_cache='./cache')) as swarm:
    # Start sending mocap data to the Crazyflies
    swarm.parallel_safe(lambda scf, mocap_thread: setattr(mocap_thread, 'cf', scf.cf), args_dict=mocap_threads)

    # Initialize all Crazyflies
    swarm.parallel_safe(init)

    # Set node and parent for each Crazyflie
    swarm.parallel_safe(set_node_parent, args_dict=node_parent_dict)

    # Initialize loggers
    file = dict()
    writer = dict()
    logconf = dict()

    for uri in uris:
        file[uri] = open(f'crazySAR/log{uri[-2:]}.csv', 'w', newline='')
        writer[uri] = csv.writer(file[uri])
        writer[uri].writerow(['time', 'ei1', 'ei2', 'ei3'])

        logconf[uri] = LogConfig('', 100)
        logconf[uri].add_variable('ctrlLee2.t', 'float')
        logconf[uri].add_variable('ctrlLee2.ei1', 'float')
        logconf[uri].add_variable('ctrlLee2.ei2', 'float')
        logconf[uri].add_variable('ctrlLee2.ei3', 'float')
        swarm._cfs[uri].cf.log.add_config(logconf[uri])
        logconf[uri].data_received_cb.add_callback(lambda timestamp, data, logconf: writer[logconf.cf.link_uri].writerow([data['ctrlLee2.t'], data['ctrlLee2.ei1'], data['ctrlLee2.ei2'], data['ctrlLee2.ei3']]))
        logconf[uri].start()

    # swarm._cfs[CF04].cf.param.set_value('ctrlLee2.disable_props', 1)
    # swarm._cfs[CF06].cf.param.set_value('ctrlLee2.disable_props', 1)

    # Choose automatic or manual control
    print('Press "a" for automatic control or "m" for manual control: ', end='', flush=True)
    control_mode = keyboard.read_key()
    time.sleep(0.1)
    print()
    
    # Automatic control
    if control_mode == 'a':
        # Leader take off
        get_leader_cf(swarm).high_level_commander.takeoff(1.5, 3.0)
        print('Taking off...')
    
    # Manual control
    elif control_mode == 'm':
        # Send a new setpoint to the leader whenever the joystick is moved
        joystick_reader = JoystickReader()
        joystick_reader.set_assisted_control(JoystickReader.ASSISTED_CONTROL_POSHOLD)

        # Callbacks for joystick events
        joystick_reader.assisted_input_updated.add_callback(lambda vx, vy, vz, yawrate: get_leader_cf(swarm).commander.send_velocity_world_setpoint(-vy/2, vx/2, vz/2, yawrate))
        joystick_reader.emergency_stop_updated.add_callback(lambda estop: swarm.parallel_safe(lambda scf: scf.cf.loc.send_emergency_stop()) if estop else None)
        joystick_reader.alt1_updated.add_callback(lambda alt1: swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', 2)) if alt1 else None)

        # Add a custom joystick config file
        configs_dir = cfclient.config_path + "/input"
        shutil.copyfile(f"crazySAR/{input_map_name}.json", f"{configs_dir}/{input_map_name}.json")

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

    # Initialize in-flight keyboard options
    if control_mode == 'a':
        # Move leader with arrow keys
        keyboard.on_press_key('up', lambda e: get_leader_cf(swarm).high_level_commander.go_to(0.0, leader_move_increment, 0.0, 0.0, 2.0, relative=True))
        keyboard.on_press_key('down', lambda e: get_leader_cf(swarm).high_level_commander.go_to(0.0, -leader_move_increment, 0.0, 0.0, 2.0, relative=True))
        keyboard.on_press_key('left', lambda e: get_leader_cf(swarm).high_level_commander.go_to(-leader_move_increment, 0.0, 0.0, 0.0, 2.0, relative=True))
        keyboard.on_press_key('right', lambda e: get_leader_cf(swarm).high_level_commander.go_to(leader_move_increment, 0.0, 0.0, 0.0, 2.0, relative=True))
        keyboard.on_press_key('\'', lambda e: get_leader_cf(swarm).high_level_commander.go_to(0.0, 0.0, leader_move_increment, 0.0, 2.0, relative=True))
        keyboard.on_press_key('/', lambda e: get_leader_cf(swarm).high_level_commander.go_to(0.0, 0.0, -leader_move_increment, 0.0, 2.0, relative=True))

        # Change leader move increment
        def increase_leader_move_increment(e):
            global leader_move_increment
            leader_move_increment *= 2
            print(leader_move_increment)
        keyboard.on_press_key('=', increase_leader_move_increment)

        def decrease_leader_move_increment(e):
            global leader_move_increment
            leader_move_increment /= 2
            print(leader_move_increment)
        keyboard.on_press_key('−', decrease_leader_move_increment)

        # Soft landing
        def land_leader(e):
            get_leader_cf(swarm).high_level_commander.land(1.0, 2.0)
            time.sleep(3)
        keyboard.on_press_key('l', land_leader)
    
    # Change trajectory
    keyboard.on_press_key('0', lambda e: swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', 0)))
    keyboard.on_press_key('1', lambda e: swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', 1)))
    keyboard.on_press_key('2', lambda e: swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', 2)))

    # Change flapping frequency
    def increase_flap_freq(e):
        flap_freq = float(get_leader_cf(swarm).param.get_value('ctrlLee2.flap_freq'))
        swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.flap_freq', flap_freq + 2*np.pi*0.125)) # 0.125 Hz increment
    keyboard.on_press_key('f', increase_flap_freq)

    def decrease_flap_freq(e):
        flap_freq = float(get_leader_cf(swarm).param.get_value('ctrlLee2.flap_freq'))
        swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.flap_freq', flap_freq - 2*np.pi*0.125)) # 0.125 Hz decrement
    keyboard.on_press_key('s', decrease_flap_freq)

    # Emergency stop certain Crazyflies
    keyboard.add_hotkey('alt+0', lambda: swarm._cfs[CF04].cf.loc.send_emergency_stop())
    keyboard.add_hotkey('alt+1', lambda: swarm._cfs[CF06].cf.loc.send_emergency_stop())
    # keyboard.add_hotkey('alt+2', lambda: swarm._cfs[FOLLOWER2].cf.loc.send_emergency_stop())
    # keyboard.add_hotkey('alt+3', lambda: swarm._cfs[FOLLOWER3].cf.loc.send_emergency_stop())
    # keyboard.add_hotkey('alt+4', lambda: swarm._cfs[FOLLOWER4].cf.loc.send_emergency_stop())

    # Adjust follower yaw
    # def increase_follower_yaw(e, i):
    #     yaw = float(swarm._cfs[f'radio://0/80/2M/E7E7E7E70{i}'].cf.param.get_value('ctrlLee2.follower_yaw'))
    #     swarm._cfs[f'radio://0/80/2M/E7E7E7E70{i}'].cf.param.set_value('ctrlLee2.follower_yaw', yaw + np.pi/4)
    # for i in range(1, len(uris)):
    #     keyboard.add_hotkey(f'y, {i}', lambda e: increase_follower_yaw(e, i))

    # def decrease_follower_yaw(e, i):
    #     yaw = float(swarm._cfs[f'radio://0/80/2M/E7E7E7E70{i}'].cf.param.get_value('ctrlLee2.follower_yaw'))
    #     swarm._cfs[f'radio://0/80/2M/E7E7E7E70{i}'].cf.param.set_value('ctrlLee2.follower_yaw', yaw - np.pi/4)
    # for i in range(1, len(uris)):
    #     keyboard.add_hotkey(f'u, {i}', lambda e: decrease_follower_yaw(e, i))

    #     # Adjust follower yaw
    #     if key == 'y':
    #         while keyboard.is_pressed('y'):
    #             time.sleep(0.1)
    #         key2 = keyboard.read_key()
    #         yaw = float(swarm._cfs[f'radio://0/80/2M/E7E7E7E70{key2}'].cf.param.get_value('ctrlLee2.follower_yaw'))
    #         swarm._cfs[f'radio://0/80/2M/E7E7E7E70{key2}'].cf.param.set_value('ctrlLee2.follower_yaw', yaw + np.pi/4)
    #     elif key == 'u':
    #         while keyboard.is_pressed('u'):
    #             time.sleep(0.1)
    #         key2 = keyboard.read_key()
    #         yaw = float(swarm._cfs[f'radio://0/80/2M/E7E7E7E70{key2}'].cf.param.get_value('ctrlLee2.follower_yaw'))
    #         swarm._cfs[f'radio://0/80/2M/E7E7E7E70{key2}'].cf.param.set_value('ctrlLee2.follower_yaw', yaw - np.pi/4)

    # time.sleep(10)

    # node_parent_dict[CF04] = [3, 0]
    # node_parent_dict[CF06] = [0, 0]
    # swarm.parallel_safe(set_node_parent, args_dict=node_parent_dict)
    # swarm.parallel_safe(lambda scf: scf.cf.commander.send_notify_setpoint_stop())
    # get_leader_cf(swarm).high_level_commander.go_to(0.0, 0.0, 0.0, 0.0, 2.0, relative=True)

    keyboard.wait('space')
    keyboard.unhook_all()
    time.sleep(0.1)
    print()

    # Emergency stop all (only way to kill the followers)
    swarm.parallel_safe(lambda scf: scf.cf.loc.send_emergency_stop())

    for uri in uris:
        logconf[uri].stop()
        time.sleep(0.1)
        file[uri].close()

for mocap_thread in mocap_threads.values():
    mocap_thread[0].close()