import time
from cfclient.utils.input.inputreaders.linuxjsdev import Joystick

joystick = Joystick()
device_id = joystick.devices()[0]["id"]
joystick.open(device_id)

try:
    while True:
        [axes, buttons] = joystick.read(device_id)
        print(axes, buttons, end='\r', flush=True)
        time.sleep(0.1)
except KeyboardInterrupt:
    pass

joystick.close(device_id)