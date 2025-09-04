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
from cflib.crazyflie.syncLogger import SyncLogger

from utils.xbox360_controller import Xbox360Controller

# Suppress warning from keyboard module
import warnings
warnings.filterwarnings("ignore", category=DeprecationWarning)

mocap_system_type = 'vicon'
host_name = '192.168.1.115'

CF01 = 'radio://0/80/2M/E7E7E7E701'
CF02 = 'radio://0/80/2M/E7E7E7E702'
CF03 = 'radio://0/80/2M/E7E7E7E703'
CF04 = 'radio://0/80/2M/E7E7E7E704'
CF05 = 'radio://0/80/2M/E7E7E7E705'
CF06 = 'radio://0/80/2M/E7E7E7E706'
BL01 = 'radio://0/80/2M/E7E7E7E711'

uris = {
    CF01,
    CF02,
    CF03,
    # CF04,
    CF06,
    # BL01,
}

mocap_threads = {
    CF01: [MocapThread(mocap_system_type, host_name, 'cf01')],
    CF02: [MocapThread(mocap_system_type, host_name, 'cf02')],
    CF03: [MocapThread(mocap_system_type, host_name, 'cf05')],
    # CF04: [MocapThread(mocap_system_type, host_name, 'cf04')],
    # CF05: [MocapThread(mocap_system_type, host_name, 'cf05')],
    CF06: [MocapThread(mocap_system_type, host_name, 'cf06')],
    # BL01: [MocapThread(mocap_system_type, host_name, 'cf01')],
}

node_parent_dict = { # ctrlLee2.node, ctrlLee2.parent
    CF01: [0, 0],
    CF02: [1, 0],
    CF03: [3, 0],
    CF04: [4, 3],
    CF06: [2, 1],
    # BL01: [0, 0],
}

leader_move_increment = 0.5 # m

cflib.crtp.init_drivers()

def init(scf: SyncCrazyflie):
    cf = scf.cf

    # Set parameters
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

    cf.param.set_value('ctrlLee2.trajectory', 0) # 0: line, 1: square, 2: flapper, 3: star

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
        writer[uri].writerow(['time', 'eR_geo'])

        logconf[uri] = LogConfig('', 100)
        logconf[uri].add_variable('ctrlLee2.t', 'float')
        logconf[uri].add_variable('ctrlLee2.eR_geo', 'float')
        swarm._cfs[uri].cf.log.add_config(logconf[uri])
        logconf[uri].data_received_cb.add_callback(lambda timestamp, data, logconf: writer[logconf.cf.link_uri].writerow([data['ctrlLee2.t'], data['ctrlLee2.eR_geo']]))
        logconf[uri].start()

    # swarm._cfs[CF04].cf.param.set_value('ctrlLee2.disable_props', 1)
    # swarm._cfs[CF06].cf.param.set_value('ctrlLee2.disable_props', 1)

    # Choose automatic or manual control
    print('Press "a" for automatic control or "m" for manual control: ', end='', flush=True)
    control_mode = keyboard.read_key()
    time.sleep(0.1)
    print()

    xbox = None
    
    # Automatic control
    if control_mode == 'a':
        # Leader take off
        get_leader_cf(swarm).high_level_commander.takeoff(1.5, 3.0)
        print('Taking off...')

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

    # Manual control
    elif control_mode == 'm':
        xbox = Xbox360Controller()

        velocity_multiplier = 1.0
        def flight_controls(backward, right, down, yawrate):
            vx = right/velocity_multiplier
            vy = -backward/velocity_multiplier
            vz = -down/velocity_multiplier
            yawrate = 0
            get_leader_cf(swarm).commander.send_velocity_world_setpoint(vx, vy, vz, yawrate)
        xbox.add_flight_controls([Xbox360Controller.LJ_V,
                                  Xbox360Controller.LJ_H,
                                  Xbox360Controller.RJ_V,
                                  Xbox360Controller.RJ_H], flight_controls)

        xbox.add_button_press_callback(Xbox360Controller.B, lambda: swarm.parallel_safe(lambda scf: scf.cf.loc.send_emergency_stop()))
        xbox.add_axis_press_callback(Xbox360Controller.DPAD_H, -1, lambda: swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', 0)))
        xbox.add_axis_press_callback(Xbox360Controller.DPAD_V, -1, lambda: swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', 1)))
        xbox.add_axis_press_callback(Xbox360Controller.DPAD_H, 1, lambda: swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', 2)))

        def reassign_graph():
            node_parent_dict[CF01] = [3, 0]
            node_parent_dict[CF02] = [0, 0]
            node_parent_dict[CF03] = [4, 3]
            node_parent_dict[CF06] = [1, 0]
            swarm.parallel_safe(set_node_parent, args_dict=node_parent_dict)
            swarm.parallel_safe(lambda scf: scf.cf.commander.send_notify_setpoint_stop())
        xbox.add_button_press_callback(Xbox360Controller.X, reassign_graph)

        def reassign_graph_back():
            node_parent_dict[CF01] = [0, 0]
            node_parent_dict[CF02] = [1, 0]
            node_parent_dict[CF03] = [3, 0]
            node_parent_dict[CF06] = [2, 1]
            swarm.parallel_safe(set_node_parent, args_dict=node_parent_dict)
            swarm.parallel_safe(lambda scf: scf.cf.commander.send_notify_setpoint_stop())
        xbox.add_button_press_callback(Xbox360Controller.Y, reassign_graph_back)

        xbox.open()
        print('Ready to fly!')
    
    else:
        print('Invalid key. Exiting...')
        exit()

    # Initialize in-flight keyboard options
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

    keyboard.wait('space')
    keyboard.unhook_all()
    time.sleep(0.1)
    print()

    # Emergency stop all (only way to kill the followers)
    swarm.parallel_safe(lambda scf: scf.cf.loc.send_emergency_stop())

    # Check battery voltage of each Crazyflie
    def print_vbat(scf: SyncCrazyflie):
        battery_logconf = LogConfig('', 10)
        battery_logconf.add_variable('pm.vbat', 'float')
        
        with SyncLogger(scf, battery_logconf) as logger:
            for log_entry in logger:
                vbat = log_entry[1]['pm.vbat']
                print(f'cf{scf.cf.link_uri[-2:]} battery: {vbat:<.2f} V')
                break
    
    time.sleep(1)
    swarm.parallel_safe(print_vbat)

    for uri in uris:
        logconf[uri].stop()
        time.sleep(0.1)
        file[uri].close()
    
    if xbox is not None:
        xbox.close()

for mocap_thread in mocap_threads.values():
    mocap_thread[0].close()