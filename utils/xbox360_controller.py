from threading import Thread
import time

from cfclient.utils.input.inputreaders.linuxjsdev import Joystick

class Xbox360Controller(Thread):
    
    def __init__(self):
        Thread.__init__(self)

        self.joystick = Joystick()

        devices = self.joystick.devices()
        self.device_id = None
        if len(devices) > 0:
            self.device_id = devices[0]["id"]
        else:
            raise Exception("No joystick devices found. Please connect a joystick and try again.")

        self.axis_callbacks = {}
        self.button_callbacks = {}

        self.button_prevs = {}

        self.flight_axes = []
        self.flight_callback = None

    def run(self):
        while self.is_open:
            self.read()
            time.sleep(0.01)
    
    def open(self):
        self.joystick.open(self.device_id)
        self.is_open = True
        self.start()

    def close(self):
        self.is_open = False
        self.joystick.close(self.device_id)

    def read(self):
        [axis_values, button_values] = self.joystick.read(self.device_id)
        
        if self.flight_callback is not None and len(self.flight_axes) == 4:
            self.flight_callback(axis_values[self.flight_axes[0]],
                                axis_values[self.flight_axes[1]],
                                axis_values[self.flight_axes[2]], 
                                axis_values[self.flight_axes[3]])

        for axis, callback in self.axis_callbacks.items():
            callback(axis_values[axis])

        for button, callback in self.button_callbacks.items():
            if self.button_prevs[button] == 0 and button_values[button] == 1:
                callback()

    def add_flight_controls(self, axes, callback):
        self.flight_axes = axes
        self.flight_callback = callback

    def add_button(self, button: int, callback):
        self.button_callbacks[button] = callback
        self.button_prevs[button] = 0
    
    def add_axis(self, axis, callback):
        self.axis_callbacks[axis] = callback