"""Receive Flight-tab gestures and commands from Swarm LINK Lab on Apple Vision Pro, and keys from laptop_keys.py.

The headset POSTs to / on port 5050. Thumbs up and down send Up and Down.
Index and middle pinches send RollLeft and RollRight. Pointing and the peace
sign send Forward and Backward. Hover ends movement. Flip is a one-shot
request handled by the same flight code as the keyboard p key.

Home, Land and anything asked by voice arrive as commands with an id, and are answered with {"ok", "message", "height"}:
    {"type": "voice_command", "id": 1, "command": "move", "direction": "left", "distance": 0.2}
    directions: left right forward back up down, in meters, optionally with "speed" in m/s
    other commands: home, land, flip, hover (drops whatever is running), stop_motors (THE DRONES FALL), status
They run one after another. With "now": true a command replaces whatever is running instead of waiting for it.

laptop_keys.py sends the same with "source": "laptop". From its first key until it gives control back, or is silent for
5 s, the headset can only hover, land and stop the motors.
"""

import argparse
from collections import deque
from contextlib import contextmanager
import math
import os
import socket
from threading import RLock, Thread
import time

from flask import Flask, jsonify, request
from werkzeug.serving import WSGIRequestHandler, make_server


VICON_HOST = '192.168.1.115'
GESTURE_TIMEOUT = 0.5
CONNECTION_TIMEOUT = 2.0
LAPTOP_TIMEOUT = 5.0
VELOCITIES = {
    'Up': (0.0, 0.0, 0.50),
    'Down': (0.0, 0.0, -0.50),
    'RollLeft': (-0.50, 0.0, 0.0),
    'RollRight': (0.50, 0.0, 0.0),
    'Forward': (0.0, 0.50, 0.0),
    'Backward': (0.0, -0.65, 0.0),
}


class QuietRequests(WSGIRequestHandler):
    def log_request(self, code='-', size='-'):
        if str(code) != '200':
            super().log_request(code, size)


class HeadsetAVP:
    description = ('AVP controls movement. h returns home, l or Ctrl+C lands, '
                   's or k cuts the motors, and the AVP Flip command or p requests a flip with --stock-flip.')
    takeoff_height = 1.2
    move_seconds = 0.45
    home_seconds = 4.0
    land_seconds = 10.0
    stop_seconds = 0.8     # to brake when a command is cut short
    # main() takes these from cf14_wasd.py. --listen-test can't load it without the radio and Vicon packages.
    min_height = 0.25
    max_height = 1.50
    settle_seconds = 0.10

    max_distance = 3.0     # longer moves are refused: "20" may have been 20 cm
    max_speed = 1.0
    directions = {'left': (-1, 0, 0), 'right': (1, 0, 0), 'forward': (0, 1, 0), 'back': (0, -1, 0),
                  'up': (0, 0, 1), 'down': (0, 0, -1)}

    def __init__(self, enable_voice_commands=False, *, enable_flip=False, listen_only=False):
        self.enable_voice_commands = enable_voice_commands
        self.enable_flip = enable_flip
        self.listen_only = listen_only
        self.lock = RLock()
        self.sender = None
        self.last_seen = -math.inf
        self.gesture = 'Hover'
        self.last_gesture = -math.inf
        self.motion_paused = False
        self.voice_key = b''
        self.flip_requested_at = None
        self.last_flip_command = -math.inf

        self.queue = deque()            # (name, meters as xyz, seconds), run in order by next_step
        self.last_ids = {}              # per sender, because their clocks differ
        self.command_until = -math.inf  # when the command being flown ends
        self.steady_at = -math.inf
        self.interrupt = False
        self.stop_requested = False
        self.flying = listen_only
        self.is_landing = False
        self.height = self.target_height = self.takeoff_height if listen_only else 0.0

        self.laptop_seen = -math.inf
        self.laptop_number = 0
        self.laptop_has_control = False
        self.headset_must_release = False
        self.app = Flask(__name__)
        self.app.add_url_rule('/', view_func=self.index, methods=['POST'])

    def index(self):
        payload = request.get_json(force=True, silent=True)
        if not isinstance(payload, dict):
            return 'Expected a JSON object', 400
        now = time.monotonic()
        laptop = payload.get('source') == 'laptop'
        kind = payload.get('type')
        gesture = payload.get('gesture')
        command = payload.get('command')
        with self.lock:
            if laptop:
                self.hear_laptop_locked(payload, now)
            else:
                self.check_laptop_locked(now)
            if kind == 'voice_command' and 'id' in payload:
                ok, message = self.command_locked(payload, 'laptop' if laptop else 'headset', now)
                self.note_sender_locked(laptop, now)
                print(f'[{time.strftime("%H:%M:%S")}] {"Laptop" if laptop else "Headset"}: {message}', flush=True)
                return jsonify(ok=ok, message=message, **self.state_locked(now))
            if laptop:
                if not isinstance(gesture, str):
                    return 'Expected a gesture or voice command', 400
                if self.laptop_has_control:
                    self.steer_locked(gesture, 'Laptop', now)
                return jsonify(ok=True, message='', **self.state_locked(now))

            if isinstance(gesture, str) and gesture not in VELOCITIES:
                self.headset_must_release = False   # an open hand: steering may start afresh
            if self.laptop_has_control or (self.headset_must_release and gesture in VELOCITIES):
                self.note_sender_locked(laptop, now)
                return 'ok', 200
            if isinstance(gesture, str) and gesture.strip().casefold() == 'flip':
                if self.gesture != 'Flip':
                    self.request_flip_locked(now)
                self.gesture = 'Flip'
                self.last_gesture = now
            elif ((isinstance(command, str) and command.strip().casefold() == 'flip'
                   and kind in (None, 'command', 'flight_command', 'voice_command'))
                  or kind in ('flip', 'flip_command')):
                if now - self.last_flip_command > GESTURE_TIMEOUT:
                    self.request_flip_locked(now, voice=kind == 'voice_command')
                self.last_flip_command = now
            elif kind == 'voice_command':
                command = str(command or '').lower()
                if command not in ('home', 'land'):
                    print(f'Headset voice: {command!r} (unmapped)', flush=True)
                elif self.enable_voice_commands:
                    self.press_locked(b'l' if command == 'land' else b'h')
                    self.pause_motion_locked()
                    print(f'Headset voice: {command}', flush=True)
                else:
                    print(f'Headset voice: {command} (enable with --voice)', flush=True)
            elif isinstance(gesture, str):
                if gesture in VELOCITIES and gesture != self.gesture and (self.queue or now < self.command_until):
                    print('A hand gesture takes over.', flush=True)
                    self.drop_commands_locked(now)
                self.steer_locked(gesture, 'Headset', now)
            else:
                return 'Expected a gesture or voice command', 400
            self.note_sender_locked(laptop, now)
        return 'ok', 200

    def note_sender_locked(self, laptop, now):
        if not laptop:
            self.sender = request.remote_addr
            self.last_seen = now

    def steer_locked(self, gesture, name, now):
        if (gesture != self.gesture or now - self.last_gesture > CONNECTION_TIMEOUT
                or (name == 'Headset' and request.remote_addr != self.sender)):
            suffix = ' (unmapped, hover)' if gesture not in VELOCITIES and gesture != 'Hover' else ''
            print(f'[{time.strftime("%H:%M:%S")}] {name}: {gesture}{suffix}', flush=True)
        if gesture not in VELOCITIES or now - self.last_gesture > GESTURE_TIMEOUT:
            self.motion_paused = False
        self.gesture = gesture
        self.last_gesture = now

    def press_locked(self, key):
        if self.voice_key != b'l':
            self.voice_key = key

    def request_flip_locked(self, now, *, voice=False):
        if self.listen_only:
            print('Headset: Flip (listen test)', flush=True)
        elif voice and not self.enable_voice_commands:
            print('Headset: Flip (enable voice commands with --voice)', flush=True)
        elif not self.enable_flip:
            print('Headset: Flip (enable flips with --stock-flip)', flush=True)
        else:
            self.flip_requested_at = now
            self.pause_motion_locked()
            print('Headset: Flip requested', flush=True)

    # The laptop

    def hear_laptop_locked(self, payload, now):
        try:
            number = int(payload.get('id'))
        except (TypeError, ValueError):
            return
        if now - self.laptop_seen > CONNECTION_TIMEOUT:
            self.laptop_number = 0   # perhaps another laptop, with another clock
        self.laptop_seen = now
        if number < self.laptop_number:
            return   # overtaken by a newer message
        self.laptop_number = number
        wants_control = payload.get('control') is True
        if wants_control and not self.laptop_has_control:
            print('LAPTOP HAS CONTROL. The headset can only hover, land and stop the motors.', flush=True)
            self.drop_commands_locked(now)
            self.gesture = 'Hover'
            self.laptop_has_control = True
        elif not wants_control and self.laptop_has_control:
            self.release_laptop_locked(now, 'The laptop gave control back to the headset.')

    def check_laptop_locked(self, now):
        if self.laptop_has_control and now - self.laptop_seen > LAPTOP_TIMEOUT:
            self.release_laptop_locked(now, f'No laptop for {LAPTOP_TIMEOUT:g} s. The headset has control again.')

    def release_laptop_locked(self, now, message):
        print(message, flush=True)
        self.drop_commands_locked(now)
        self.gesture = 'Hover'
        self.laptop_has_control = False
        self.headset_must_release = True   # a gesture held all along must not move the drones now

    def state_locked(self, now):
        return {'height': round(self.height, 2), 'flying': self.flying, 'landing': self.is_landing,
                'control': 'laptop' if self.laptop_has_control else 'headset',
                'headset': now - self.last_seen <= CONNECTION_TIMEOUT, 'listen_test': self.listen_only}

    # Commands

    def command_locked(self, payload, source, now):
        """Accepts or refuses one command. Returns (ok, what to tell the user)."""
        name, at_once = payload.get('command'), payload.get('now') is True
        # These work at any time, and twice does no harm.
        if name == 'stop_motors':
            self.stop_requested = not self.listen_only
            return True, 'STOP MOTORS'
        if name == 'land' and at_once:
            if not self.listen_only:
                self.press_locked(b'l')
            return True, 'land now'
        if name == 'status':
            return True, 'flying' if self.flying else 'not flying'
        try:
            number = int(payload['id'])
        except (TypeError, ValueError):
            return False, 'the id must be a number'
        sender = (source, request.remote_addr)
        if name == 'hover':
            self.drop_commands_locked(now)
            self.pause_motion_locked()
            self.last_ids[sender] = max(number, self.last_ids.get(sender, 0))   # a move sent earlier may still arrive
            return True, 'hover'

        if name not in ('move', 'home', 'land', 'flip'):
            return False, f'unknown command {name!r}'
        if number <= self.last_ids.get(sender, 0):
            return True, f'{name} (already received)'   # sent again because our answer got lost
        if source == 'headset' and self.laptop_has_control and name != 'land':
            return False, f'{name} refused: the laptop has control. Press g on it to give control back'
        if not self.flying:
            return False, f'{name} refused: {"landing" if self.is_landing else "not flying yet"}'
        if name == 'flip' and not (self.enable_flip or self.listen_only):
            return False, 'flip refused: start the script with --stock-flip to allow it'

        message, step, seconds = name, (0.0, 0.0, 0.0), 0.0
        if name == 'move':
            direction = payload.get('direction')
            try:
                distance, speed = float(payload.get('distance')), float(payload.get('speed') or 0.5)
            except (TypeError, ValueError):
                distance = speed = math.nan
            if direction not in self.directions or not distance > 0 or not speed > 0:
                return False, f'move refused: direction {direction!r}, distance {payload.get("distance")!r}'
            if distance > self.max_distance:
                return False, f'move refused: {distance:g} m is more than {self.max_distance:g} m at once'
            step = tuple(axis * distance for axis in self.directions[direction])
            message = f'move {direction} {distance:.2f} m'
            if step[2]:
                from_height = self.target_height + (0.0 if at_once else sum(up for _, (_, _, up), _ in self.queue))
                limited = min(self.max_height, max(self.min_height, from_height + step[2]))
                if abs(limited - from_height) < 0.01:
                    return False, f'move refused: already at the {"highest" if step[2] > 0 else "lowest"} height, {limited:.2f} m'
                if abs(limited - from_height - step[2]) > 0.01:
                    message += f', limited to a height of {limited:.2f} m'
                step = (0.0, 0.0, limited - from_height)
            # go_to eases in and out, so this is about the top speed.
            seconds = max(0.8, 2 * math.hypot(*step) / min(speed, self.max_speed))
        self.last_ids[sender] = number
        if at_once:
            self.drop_commands_locked(now)
        if not self.listen_only:
            self.queue.append((name, step, seconds))
        return True, message + (' now' if at_once else '')

    def drop_commands_locked(self, now):
        self.queue.clear()
        self.flip_requested_at = None
        if self.voice_key == b'h':
            self.voice_key = b''
        self.interrupt = now < self.command_until

    # Called by the flight code in cf14_wasd.py

    def report(self, height, target_height, ready):
        with self.lock:
            self.height, self.target_height = height, target_height
            self.flying = ready and not self.is_landing
            self.check_laptop_locked(time.monotonic())

    def landing(self):
        with self.lock:
            self.is_landing, self.flying = True, False
            self.queue.clear()

    def take_interrupt(self):
        with self.lock:
            interrupt, self.interrupt = self.interrupt, False
            if interrupt:
                self.command_until = -math.inf
                self.steady_at = time.monotonic() + self.stop_seconds + 1.0
            return interrupt

    def next_step(self):
        """The next movement as (meters as xyz, seconds), once the drones have finished the last one. None hovers."""
        with self.lock:
            now = time.monotonic()
            self.interrupt = False
            self.command_until = -math.inf
            if self.queue:
                if self.queue[0][0] == 'flip' and now < self.steady_at:
                    return None
                name, step, seconds = self.queue.popleft()
                if name == 'move':
                    self.command_until = now + seconds + self.settle_seconds
                    self.steady_at = self.command_until + 1.0
                    return step, seconds
                if name == 'flip':
                    self.flip_requested_at = now
                else:
                    self.press_locked(b'l' if name == 'land' else b'h')
                    self.command_until = now + self.home_seconds + self.settle_seconds
                    self.steady_at = self.command_until + 1.0
                return None
            velocity = self.velocity()
            if velocity is None:
                return None
            seconds = self.move_seconds
            self.steady_at = now + seconds + 1.0
            return tuple(axis * (seconds + self.settle_seconds) for axis in velocity), seconds

    def take_flip_request(self):
        with self.lock:
            requested_at, self.flip_requested_at = self.flip_requested_at, None
            return requested_at is not None and time.monotonic() - requested_at <= GESTURE_TIMEOUT

    def connection(self):
        with self.lock:
            return self.sender if time.monotonic() - self.last_seen <= CONNECTION_TIMEOUT else None

    def velocity(self):
        with self.lock:
            if time.monotonic() - self.last_gesture > GESTURE_TIMEOUT:
                self.motion_paused = False
                return None
            return None if self.motion_paused else VELOCITIES.get(self.gesture)

    def pause_motion_locked(self):
        self.motion_paused = self.gesture in VELOCITIES and time.monotonic() - self.last_gesture <= GESTURE_TIMEOUT

    def pause_motion(self):
        with self.lock:
            self.pause_motion_locked()

    def read_keys(self, scf, terminal, timeout):
        from cf14_wasd import emergency_stop, read_keys

        if self.stop_requested:
            emergency_stop(scf)
        keys = read_keys(scf, terminal, timeout, motor_stop_keys=b'sk')
        if self.stop_requested:
            emergency_stop(scf)
        if keys == b'':
            return keys
        with self.lock:
            voice_key, self.voice_key = self.voice_key, b''
        return ((keys or b'') + voice_key) or None


def lab_address():
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
            route.connect((VICON_HOST, 9))  # Use the local interface selected for the lab network.
            return route.getsockname()[0]
    except OSError:
        return "this computer's LAN IP"


@contextmanager
def serve(receiver, port):
    server = make_server('0.0.0.0', port, receiver.app, threaded=True, request_handler=QuietRequests)
    thread = Thread(target=server.serve_forever, name='avp-http', daemon=True)
    thread.start()
    try:
        address = f'{lab_address()}:{server.server_port}'
        print(f'In the headset, open the Flight tab and connect to {address}.', flush=True)
        print(f'Backup keys on a laptop: python3 laptop_keys.py {address}', flush=True)
        yield
    finally:
        server.shutdown()
        thread.join()
        server.server_close()


def listen_test(receiver):
    print('LISTEN TEST. Waiting for headset gestures. Ctrl+C quits.', flush=True)
    last_sender = None
    while True:
        time.sleep(0.1)
        sender = receiver.connection()
        if sender != last_sender:
            if sender is None:
                print('No messages for 2 s. Waiting for the headset.', flush=True)
            else:
                print(f'Connected: {sender}', flush=True)
            last_sender = sender


def main():
    parser = argparse.ArgumentParser(description='Fly CF14, CF2 and CF13 from the Swarm LINK Lab Flight tab.')
    parser.add_argument('--listen-test', action='store_true', help='print headset commands without starting flight hardware')
    parser.add_argument('--voice', action='store_true', help='enable voice home and land commands sent without an id, as for v2')
    parser.add_argument('--stock-flip', '--flip', action='store_true', help='enable the AVP Flip command and keyboard p')
    args = parser.parse_args()
    try:
        port = int(os.getenv('PORT', '5050'))
        if not 1 <= port <= 65535:
            raise ValueError
    except ValueError:
        parser.error('PORT must be an integer between 1 and 65535')

    receiver = HeadsetAVP(enable_voice_commands=args.voice, enable_flip=args.stock_flip, listen_only=args.listen_test)
    try:
        with serve(receiver, port):
            if args.listen_test:
                listen_test(receiver)
                return
            import cf14_wasd

            receiver.min_height, receiver.max_height = cf14_wasd.MIN_HEIGHT, cf14_wasd.MAX_HEIGHT
            receiver.settle_seconds = cf14_wasd.MOVE_SETTLE_SECONDS

            flight_args = ['--cf2', '--cf13']
            if args.stock_flip:
                flight_args.append('--stock-flip')
            cf14_wasd.main(flight_args, control=receiver)
    except KeyboardInterrupt:
        print('\nDone.', flush=True)
    except (EOFError, OSError, RuntimeError) as exc:
        raise SystemExit(str(exc)) from None


if __name__ == '__main__':
    main()
