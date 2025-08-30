from cfclient.utils.input import JoystickReader

joystick_reader = JoystickReader()
devices_list = joystick_reader.available_devices()
device_name = devices_list[0].name
joystick_reader.enableRawReading(device_name)

try:
    while True:
        raw = joystick_reader.read_raw_values()
        print(raw, end='\r', flush=True)
except KeyboardInterrupt:
    pass