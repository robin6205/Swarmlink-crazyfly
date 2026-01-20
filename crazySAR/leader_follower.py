import time
import keyboard
import csv
import numpy as np
import json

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
with open("crazySAR/config.json", "r") as f:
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

    # cf.param.set_value('ctrlLee2.kx_rob', 5.0)
    # cf.param.set_value('ctrlLee2.kv_rob', 5.0)
    # cf.param.set_value('ctrlLee2.ki_rob', 2.0)

    cf.param.set_value('ctrlLee2.kR_geo', 5.0)
    cf.param.set_value('ctrlLee2.kv_geo', 5.0)

    # cf.param.set_value('ctrlLee2.flap_freq', 2*np.pi * 0.25) # 0.25 Hz default
    # cf.param.set_value('ctrlLee2.flap_amp', np.pi/8)
    # cf.param.set_value('ctrlLee2.flap_phase', -0.2)

    if int(cf.link_uri[-2:]) in disabled:
        cf.param.set_value('ctrlLee2.disable_props', 1)
    else:
        cf.param.set_value('ctrlLee2.disable_props', 0)

    # cf.param.set_value('ctrlLee2.trajectory', 0) # 0: line, 1: square, 2: flapper, 3: star

    reset_estimator(cf)

    # Arm the Crazyflie
    cf.platform.send_arming_request(True)
    time.sleep(1)

def increase_flap_freq():
    flap_freq = float(swarm.leader.param.get_value('ctrlLee2.flap_freq'))
    swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.flap_freq', flap_freq + 2*np.pi*0.125)) # 0.125 Hz increment

def decrease_flap_freq():
    flap_freq = float(swarm.leader.param.get_value('ctrlLee2.flap_freq'))
    swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.flap_freq', flap_freq - 2*np.pi*0.125)) # 0.125 Hz decrement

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

    # Choose automatic or manual control
    print('Press "a" for automatic control or "m" for manual control: ', end='', flush=True)
    control_mode = keyboard.read_key()
    time.sleep(0.1)
    print()

    xbox = None

    # Print console data
    swarm._cfs["radio://0/80/2M/E7E7E7E701"].cf.console.receivedChar.add_callback(print)
    
    # Automatic control
    if control_mode == 'a':
        # Leader take off
        swarm.leader.high_level_commander.takeoff(1.5, 3.0)
        print('Taking off...')

        # Move leader with arrow keys
        keyboard.on_press_key('up', lambda e: swarm.leader.high_level_commander.go_to(0.0, leader_move_increment, 0.0, 0.0, 2.0, relative=True))
        keyboard.on_press_key('down', lambda e: swarm.leader.high_level_commander.go_to(0.0, -leader_move_increment, 0.0, 0.0, 2.0, relative=True))
        keyboard.on_press_key('left', lambda e: swarm.leader.high_level_commander.go_to(-leader_move_increment, 0.0, 0.0, 0.0, 2.0, relative=True))
        keyboard.on_press_key('right', lambda e: swarm.leader.high_level_commander.go_to(leader_move_increment, 0.0, 0.0, 0.0, 2.0, relative=True))
        keyboard.on_press_key('\'', lambda e: swarm.leader.high_level_commander.go_to(0.0, 0.0, leader_move_increment, 0.0, 2.0, relative=True))
        keyboard.on_press_key('/', lambda e: swarm.leader.high_level_commander.go_to(0.0, 0.0, -leader_move_increment, 0.0, 2.0, relative=True))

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
            swarm.leader.high_level_commander.land(1.0, 2.0)
            time.sleep(3)
        keyboard.on_press_key('l', land_leader)
    
        # Change trajectory
        keyboard.on_press_key('0', lambda e: swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', 0)))
        keyboard.on_press_key('1', lambda e: swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', 1)))
        keyboard.on_press_key('2', lambda e: swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', 2)))

        # Change flapping frequency
        keyboard.on_press_key('f', lambda e: increase_flap_freq())
        keyboard.on_press_key('s', lambda e: decrease_flap_freq())

    # Manual control
    elif control_mode == 'm':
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
        xbox.add_axis_press_callback(Xbox360Controller.DPAD_H, -1, lambda: swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', 0)))
        xbox.add_axis_press_callback(Xbox360Controller.DPAD_V, -1, lambda: swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', 1)))
        xbox.add_axis_press_callback(Xbox360Controller.DPAD_H, 1, lambda: swarm.parallel_safe(lambda scf: scf.cf.param.set_value('ctrlLee2.trajectory', 2)))

        xbox.add_button_press_callback(Xbox360Controller.RB, increase_flap_freq)
        xbox.add_button_press_callback(Xbox360Controller.LB, decrease_flap_freq)

        xbox.open()
        print('Ready to fly!')
    
    else:
        print('Invalid key. Exiting...')
        exit()

    # Initialize in-flight keyboard options
    # Emergency stop certain Crazyflies
    # for uri in uris:
    #     keyboard.on_press_key(uri[-1], lambda e, _uri=uri: swarm._cfs[_uri].cf.loc.send_emergency_stop())
    for node, parent in graph:
        keyboard.on_press_key(f'{node}', lambda e, _node=node: swarm.set_leader(_node))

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