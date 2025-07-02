
import sys
import keyboard # pip install keyboard (note: you must run this script as root)
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

mocap_system_type = 'vicon'

# host name of the mocap computer
# make sure you are connected to the same network (HyunLab-B022C)
host_name = '192.168.1.115'

# change the URI. 
# example: 'radio://0/80/2M/E7E7E7E7B2'
uri = 'radio://0/80/2M/E7E7E7E7B1'

cflib.crtp.init_drivers()


with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
    cf = scf.cf

    # cf.platform.send_arming_request(True)
    left_servo_trim = int(cf.param.get_value('bideck.left_servo_trim'))
    right_servo_trim = int(cf.param.get_value('bideck.right_servo_trim'))
    print("""
Set Servo Trim Values
Instructions:
    Press 'Ctrl+C' to quit
    Press Up/Down to adjust left servo trim
    Press Left/Right to adjust right servo trim
    Or type 'left right' to set both trims directly
    Example: 32 -6
    """)
    
    def print_trims():
        global left_servo_trim
        global right_servo_trim
        print(f'Left servo trim: {left_servo_trim}, Right servo trim: {right_servo_trim}')
    
    def up_pressed(event):
        global left_servo_trim
        left_servo_trim += 1
        cf.param.set_value('bideck.left_servo_trim', str(left_servo_trim))
        print_trims()
    def down_pressed(event):
        global left_servo_trim
        left_servo_trim -= 1
        cf.param.set_value('bideck.left_servo_trim', str(left_servo_trim))
        print_trims()
    def right_pressed(event):
        global right_servo_trim
        right_servo_trim -= 1
        cf.param.set_value('bideck.right_servo_trim', str(right_servo_trim))
        print_trims()
    def left_pressed(event):
        global right_servo_trim
        right_servo_trim += 1
        cf.param.set_value('bideck.right_servo_trim', str(right_servo_trim))
        print_trims()
   
    
    keyboard.on_press_key('up', up_pressed)
    keyboard.on_press_key('down', down_pressed)
    keyboard.on_press_key('right', right_pressed)
    keyboard.on_press_key('left', left_pressed)
    
    print_trims()
    while True:
        
        user_input = input('')
        try:
            left_servo_trim, right_servo_trim = map(int, user_input.split())
            cf.param.set_value('bideck.left_servo_trim', str(left_servo_trim))
            cf.param.set_value('bideck.right_servo_trim', str(right_servo_trim))
        except ValueError:
            print('Invalid input. Please enter two integers separated by a space.')

