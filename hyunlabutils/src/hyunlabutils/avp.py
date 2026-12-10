from threading import Thread
import time
import os
from flask import Flask, request

from cflib.crazyflie import Crazyflie

class AVP(Thread):

    def __init__(self, cf: Crazyflie, multiplier=0.5, vertical_multiplier=None, backward_multiplier=1.0, max_height=1.5, enable_voice_commands=False):
        Thread.__init__(self)
        
        self.cf = cf
        self.multiplier = multiplier
        self.vertical_multiplier = multiplier if vertical_multiplier is None else vertical_multiplier
        self.backward_multiplier = backward_multiplier
        self.max_height = max_height
        self.enable_voice_commands = enable_voice_commands
        self.is_open = False
        self.gesture: str = ""
        self.last_updated = 0
        self.leader_position = (0.0, 0.0, 0.0)
        self.land_requested = False
        self.home_requested = False
        self.paused = False

        app = Flask(__name__)
        app.add_url_rule("/", view_func=self.index, methods=["POST"])

        port = int(os.getenv("PORT", "5050"))

        app_thread = Thread(target=lambda: app.run(host="0.0.0.0", port=port, debug=False))
        app_thread.start()

    def run(self):
        while self.is_open:
            if self.paused:
                time.sleep(0.01)
                continue

            vx, vy, vz = 0, 0, 0
            current_height = self.leader_position[2]

            if time.time() - self.last_updated > 0.5:
                self.gesture = ""
            elif current_height >= self.max_height:
                self.gesture = "Down"

            if self.gesture == "Forward":
                vy = 1.0
            elif self.gesture == "Backward":
                vy = -1.0
            elif self.gesture == "RollRight":
                vx = 1.0
            elif self.gesture == "RollLeft":
                vx = -1.0
            elif self.gesture == "Up":
                vz = 1.0
            elif self.gesture == "Down":
                vz = -1.0

            vx = vx * self.multiplier
            vy = vy * self.multiplier
            if self.gesture == "Backward":
                vy = vy * self.backward_multiplier
            vz = vz * self.vertical_multiplier

            yawrate = 0
            if self.cf is not None:
                self.cf.commander.send_velocity_world_setpoint(vx, vy, vz, yawrate)

            time.sleep(0.01)

    def open(self):
        self.is_open = True
        self.start()

    def close(self):
        self.is_open = False

    def index(self):
        try:
            payload = request.get_json(force=True, silent=True)
            print(f'AVP payload: {payload}', flush=True)

            if payload.get("type") == "voice_command":
                command = str(payload.get("command", "")).lower()
                print(f'Voice command accepted: {command}', flush=True)

                if not self.enable_voice_commands:
                    print('Voice command ignored because --voice is not enabled.', flush=True)
                    return "ok", 200

                if command == "land":
                    self.land_requested = True
                    self.gesture = ""
                    print('Voice command requested landing.', flush=True)
                elif command == "home":
                    self.home_requested = True
                    self.gesture = ""
                    print('Voice command requested home.', flush=True)

                return "ok", 200

            self.gesture = payload["gesture"]
            print(f'AVP gesture accepted: {self.gesture}', flush=True)
            self.last_updated = time.time()

        except Exception as exc:
            print(f'AVP payload ignored: {exc}', flush=True)

        return "ok", 200

    def update_leader_position(self, position):
        self.leader_position = position

if __name__ == "__main__":
    avp = AVP(None)
    avp.open()
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        avp.close()
