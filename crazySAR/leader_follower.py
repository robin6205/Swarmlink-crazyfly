import time
import keyboard
import csv
import numpy as np
import json
import sys

import cflib.crtp
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils.reset_estimator import reset_estimator
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncLogger import SyncLogger

from hyunlabutils.mocap_thread import MocapThread
from hyunlabutils.xbox360_controller import Xbox360Controller
from hyunlabutils.crazySAR import CrazySAR

# Suppress warning from keyboard module
import warnings
warnings.filterwarnings("ignore", category=DeprecationWarning)

mocap_system_type = 'vicon'
host_name = '192.168.1.115'

# Get graph from JSON file
with open(f"crazySAR/{sys.argv[1]}.json", "r") as f:
    config = json.load(f)
graph = config["graph"]
rods = config["rods"]
flap_params = config["flap_params"]
disabled = config["disabled"]

# Initialize the set of URIs and dict of mocap threads
uris = set()
mocap_threads = dict()
for pair in graph:
    uri = f"radio://0/80/2M/E7E7E7E7{pair[0]:02d}"
    uris.add(uri)
    mocap_threads[uri] = [MocapThread(mocap_system_type, host_name, f'cf{pair[0]:02d}')]

leader_move_increment = 0.5 # m

cflib.crtp.init_drivers()

def init(scf: SyncCrazyflie):
    cf = scf.cf

    # Set parameters
    cf.param.set_value('stabilizer.estimator', '2')
    cf.param.set_value('stabilizer.controller', '6')

    # cf.param.set_value('crazysar.kx_rob', 5.0)
    # cf.param.set_value('crazysar.kv_rob', 5.0)
    # cf.param.set_value('crazysar.ki_rob', 2.0)

    cf.param.set_value('crazysar.kR_geo', 5.0)
    cf.param.set_value('crazysar.kv_geo', 5.0)

    # cf.param.set_value('crazysar.flap_freq', 2*np.pi * 0.25) # 0.25 Hz default
    # cf.param.set_value('crazysar.flap_amp', np.pi/8)
    # cf.param.set_value('crazysar.flap_phase', -0.2)

    if int(cf.link_uri[-2:]) in disabled:
        cf.param.set_value('crazysar.disable_props', 1)
    else:
        cf.param.set_value('crazysar.disable_props', 0)

    reset_estimator(cf)

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

def increase_flap_freq():
    flap_freq = float(swarm.leader.param.get_value('crazysar.flap_freq'))
    swarm.parallel_safe(lambda scf: scf.cf.param.set_value('crazysar.flap_freq', flap_freq + 2*np.pi*0.125)) # 0.125 Hz increment

def decrease_flap_freq():
    flap_freq = float(swarm.leader.param.get_value('crazysar.flap_freq'))
    swarm.parallel_safe(lambda scf: scf.cf.param.set_value('crazysar.flap_freq', flap_freq - 2*np.pi*0.125)) # 0.125 Hz decrement

command_mode = 'l'

with CrazySAR(uris, graph, rods, flap_params) as swarm:
    # Start sending mocap data to the Crazyflies
    swarm.parallel_safe(lambda scf, mocap_thread: setattr(mocap_thread, 'cf', scf.cf), args_dict=mocap_threads)

    # Initialize all Crazyflies
    swarm.parallel_safe(init)

    # Set node and parent for each Crazyflie
    swarm.send_graph()

    # Initialize loggers
    file = dict()
    writer = dict()
    logconf = dict()

    log_vars = {
        'crazysar.t': 'FP16',
        'crazysar.eR_geo': 'FP16',
        'crazysar.ev1_geo': 'FP16',
        'crazysar.ev2_geo': 'FP16',
        # 'crazysar.F_d1': 'FP16',
        # 'crazysar.F_d2': 'FP16',
        # 'crazysar.F_d3': 'FP16',
        # 'distObs.distEstX': 'FP16',
        # 'distObs.distEstY': 'FP16',
        # 'distObs.distEstZ': 'FP16',
        # 'crazysar.re1': 'FP16',
        # 'crazysar.re2': 'FP16',
        # 'crazysar.re3': 'FP16',
        # 'crazysar.rod1': 'FP16',
        # 'crazysar.rod2': 'FP16',
        # 'crazysar.rod3': 'FP16',
        # 'crazysar.l': 'FP16',
    }

    for uri in uris:
        file[uri] = open(f'crazySAR/data/log{uri[-2:]}.csv', 'w', newline='')
        writer[uri] = csv.writer(file[uri])
        writer[uri].writerow(log_vars.keys())

        logconf[uri] = LogConfig('', 100)
        for var_name, var_type in log_vars.items():
            logconf[uri].add_variable(var_name, var_type)
        swarm._cfs[uri].cf.log.add_config(logconf[uri])
        logconf[uri].data_received_cb.add_callback(lambda timestamp, data, logconf: writer[logconf.cf.link_uri].writerow([data[var_name] for var_name in log_vars.keys()]))
        logconf[uri].start()

    xbox = None

    # Print console data
    swarm._cfs["radio://0/80/2M/E7E7E7E701"].cf.console.receivedChar.add_callback(print)

    xbox = Xbox360Controller()

    velocity_multiplier = 2.0
    def flight_controls(backward, right, down, yawrate):
        vx = right/velocity_multiplier
        vy = -backward/velocity_multiplier
        vz = -down/velocity_multiplier
        yawrate = 0
        swarm.leader.commander.send_velocity_world_setpoint(vx, vy, vz, yawrate)
    xbox.add_flight_controls([
        Xbox360Controller.LJ_V,
        Xbox360Controller.LJ_H,
        Xbox360Controller.RJ_V,
        Xbox360Controller.RJ_H
    ], flight_controls)

    xbox.add_button_press_callback(Xbox360Controller.B, lambda: swarm.parallel_safe(lambda scf: scf.cf.loc.send_emergency_stop()))

    xbox.add_button_press_callback(Xbox360Controller.RB, increase_flap_freq)
    xbox.add_button_press_callback(Xbox360Controller.LB, decrease_flap_freq)

    xbox.open()
    print('Ready to fly!')
    
    # Initialize in-flight keyboard options
        
    # Change command mode
    def set_command_mode(mode):
        global command_mode
        command_mode = mode
    keyboard.on_press_key('e', lambda e: set_command_mode('e'))
    keyboard.on_press_key('l', lambda e: set_command_mode('l'))
    keyboard.on_press_key('r', lambda e: set_command_mode('r'))
    
    for node, parent in graph:
        def number_key_function(e, _node=node):
            # Emergency stop certain Crazyflies
            if command_mode == 'e':
                swarm._cfs[f'radio://0/80/2M/E7E7E7E7{_node:02d}'].cf.loc.send_emergency_stop()
            
            # Set leader
            elif command_mode == 'l':
                swarm.set_leader(_node)
            
            # Set root
            elif command_mode == 'r':
                swarm.set_root(_node)

        keyboard.on_press_key(f'{node}', number_key_function)

    # Adjust follower yaw
    # def increase_follower_yaw(e, i):
    #     yaw = float(swarm._cfs[f'radio://0/80/2M/E7E7E7E70{i}'].cf.param.get_value('crazysar.follower_yaw'))
    #     swarm._cfs[f'radio://0/80/2M/E7E7E7E70{i}'].cf.param.set_value('crazysar.follower_yaw', yaw + np.pi/4)
    # for i in range(1, len(uris)):
    #     keyboard.add_hotkey(f'y, {i}', lambda e: increase_follower_yaw(e, i))

    # def decrease_follower_yaw(e, i):
    #     yaw = float(swarm._cfs[f'radio://0/80/2M/E7E7E7E70{i}'].cf.param.get_value('crazysar.follower_yaw'))
    #     swarm._cfs[f'radio://0/80/2M/E7E7E7E70{i}'].cf.param.set_value('crazysar.follower_yaw', yaw - np.pi/4)
    # for i in range(1, len(uris)):
    #     keyboard.add_hotkey(f'u, {i}', lambda e: decrease_follower_yaw(e, i))

    #     # Adjust follower yaw
    #     if key == 'y':
    #         while keyboard.is_pressed('y'):
    #             time.sleep(0.1)
    #         key2 = keyboard.read_key()
    #         yaw = float(swarm._cfs[f'radio://0/80/2M/E7E7E7E70{key2}'].cf.param.get_value('crazysar.follower_yaw'))
    #         swarm._cfs[f'radio://0/80/2M/E7E7E7E70{key2}'].cf.param.set_value('crazysar.follower_yaw', yaw + np.pi/4)
    #     elif key == 'u':
    #         while keyboard.is_pressed('u'):
    #             time.sleep(0.1)
    #         key2 = keyboard.read_key()
    #         yaw = float(swarm._cfs[f'radio://0/80/2M/E7E7E7E70{key2}'].cf.param.get_value('crazysar.follower_yaw'))
    #         swarm._cfs[f'radio://0/80/2M/E7E7E7E70{key2}'].cf.param.set_value('crazysar.follower_yaw', yaw - np.pi/4)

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