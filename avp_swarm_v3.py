"""Receive Flight-tab gestures from Swarm LINK Lab on Apple Vision Pro.

The headset POSTs to / on port 5050. Thumbs up and down send Up and Down.
Index and middle pinches send RollLeft and RollRight. Pointing and the peace
sign send Forward and Backward. Hover ends movement. Flip is a one-shot
request handled by the same flight code as the keyboard p key.
"""

import argparse
from contextlib import contextmanager
import os
import socket
from threading import Lock, Thread
import time

from flask import Flask, request
from werkzeug.serving import WSGIRequestHandler, make_server


VICON_HOST = '192.168.1.115'
GESTURE_TIMEOUT = 0.5
CONNECTION_TIMEOUT = 2.0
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

    def __init__(self, enable_voice_commands=False, *, enable_flip=False, listen_only=False):
        self.enable_voice_commands = enable_voice_commands
        self.enable_flip = enable_flip
        self.listen_only = listen_only
        self.lock = Lock()
        self.sender = None
        self.last_seen = -float('inf')
        self.gesture = 'Hover'
        self.last_gesture = -float('inf')
        self.motion_paused = False
        self.voice_key = b''
        self.flip_requested_at = None
        self.last_flip_command = -float('inf')
        self.app = Flask(__name__)
        self.app.add_url_rule('/', view_func=self.index, methods=['POST'])

    def index(self):
        payload = request.get_json(force=True, silent=True)
        if not isinstance(payload, dict):
            return 'Expected a JSON object', 400
        now = time.monotonic()
        kind = payload.get('type')
        gesture = payload.get('gesture')
        command = payload.get('command')
        with self.lock:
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
                    if self.voice_key != b'l':
                        self.voice_key = b'l' if command == 'land' else b'h'
                    self.pause_motion_locked()
                    print(f'Headset voice: {command}', flush=True)
                else:
                    print(f'Headset voice: {command} (enable with --voice)', flush=True)
            elif isinstance(gesture, str):
                if (gesture != self.gesture or now - self.last_gesture > CONNECTION_TIMEOUT
                        or request.remote_addr != self.sender):
                    suffix = ' (unmapped, hover)' if gesture not in VELOCITIES and gesture != 'Hover' else ''
                    print(f'[{time.strftime("%H:%M:%S")}] Headset: {gesture}{suffix}', flush=True)
                if gesture not in VELOCITIES or now - self.last_gesture > GESTURE_TIMEOUT:
                    self.motion_paused = False
                self.gesture = gesture
                self.last_gesture = now
            else:
                return 'Expected a gesture or voice command', 400
            self.sender = request.remote_addr
            self.last_seen = now
        return 'ok', 200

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
        from cf14_wasd import read_keys

        keys = read_keys(scf, terminal, timeout, motor_stop_keys=b'sk')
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
        print(f'In the headset, open the Flight tab and connect to {lab_address()}:{server.server_port}.', flush=True)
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
    parser.add_argument('--voice', action='store_true', help='enable voice home and land commands')
    parser.add_argument('--stock-flip', action='store_true', help='enable the AVP Flip command and keyboard p')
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
            from cf14_wasd import main as fly_formation

            flight_args = ['--cf2', '--cf13']
            if args.stock_flip:
                flight_args.append('--stock-flip')
            fly_formation(flight_args, control=receiver)
    except KeyboardInterrupt:
        print('\nDone.', flush=True)
    except (EOFError, OSError, RuntimeError) as exc:
        raise SystemExit(str(exc)) from None


if __name__ == '__main__':
    main()
