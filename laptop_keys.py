#!/usr/bin/env python3
"""Backup controls: fly the drones from a laptop on the lab network while avp_swarm_v3.py runs on the lab PC.

    python3 laptop_keys.py 192.168.1.247        the address avp_swarm_v3.py prints when it starts (port 5050)
    python3 laptop_keys.py localhost            to practice against avp_swarm_v3.py --listen-test on this laptop

    w a s d   forward, left, back, right, the same way as the headset. Tap for one step, hold to keep flying.
    r f       up, down                  arrow keys work like w a s d
    1 ... 9   step of 10 ... 90 cm      space   stop and hover
    h         home                      l       LAND
    p         flip (needs --stock-flip) k       STOP ALL MOTORS. The drones fall.
    g         give control back to the headset
    q         quit. The drones keep flying, and the headset has control again.

The first key takes control away from the headset, so a stuck gesture can't fight you. The headset can still hover, land
and stop the motors. Needs nothing but Python 3 on a Mac or Linux. Keys only count while this window has the focus.
"""

import errno
import json
import os
import select
import shutil
import socket
import sys
import termios
from threading import Lock, Thread
import time
import tty
import urllib.error
import urllib.request


GESTURES = {'w': 'Forward', 's': 'Backward', 'a': 'RollLeft', 'd': 'RollRight', 'r': 'Up', 'f': 'Down'}
DIRECTIONS = {'w': 'forward', 's': 'back', 'a': 'left', 'd': 'right', 'r': 'up', 'f': 'down'}
ARROWS = {'A': 'w', 'B': 's', 'C': 'd', 'D': 'a'}
COMMANDS = {' ': 'hover', 'h': 'home', 'l': 'land', 'p': 'flip', 'k': 'stop_motors'}
NAMES = {'hover': 'Hover', 'home': 'Home', 'land': 'LAND', 'flip': 'Flip', 'stop_motors': 'STOP MOTORS'}
REPEAT_GAP = 0.14       # a held key repeats faster than anyone taps
RELEASE_AFTER = 0.25    # no repeat for this long: the key was let go

# Never through a web proxy: the lab PC is on the local network.
opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def explain(error):
    reason = getattr(error, 'reason', error)
    code = getattr(reason, 'errno', None)
    if isinstance(reason, (socket.timeout, TimeoutError)) or code == errno.ETIMEDOUT:
        return 'no answer. Same network as the lab PC? Firewall?'
    if code == errno.ECONNREFUSED:
        return 'the PC is there, but avp_swarm_v3.py is not running'
    if code in (errno.EHOSTUNREACH, errno.ENETUNREACH):
        return ('no route. Right Wi-Fi? On a Mac, also allow your terminal app under '
                'System Settings > Privacy & Security > Local Network')
    if isinstance(reason, socket.gaierror):
        return 'unknown address'
    return str(reason)


class Laptop:
    def __init__(self, url):
        self.url = url
        self.lock = Lock()
        self.number = 0
        self.has_control = False
        self.steering = None        # the key being held
        self.step = 0.20
        self.pending = []           # commands waiting their turn
        self.round = 0              # goes up when a command cuts in: older ones are given up
        self.state = {}
        self.problem = 'connecting'
        self.delay = 0.0
        self.running = True
        self.lines = []
        for target in (self.steer, self.deliver_in_order):
            Thread(target=target, daemon=True).start()

    def post(self, message, timeout):
        with self.lock:
            number = message.get('id')
            if number is None:
                number = self.number = max(self.number + 1, int(time.time() * 1000))
            body = {**message, 'id': number, 'source': 'laptop', 'control': self.has_control}
        sent = time.monotonic()
        request = urllib.request.Request(self.url, json.dumps(body).encode(), {'Content-Type': 'application/json'})
        with opener.open(request, timeout=timeout) as response:
            data = response.read()
        try:
            reply = json.loads(data)
        except ValueError:
            reply = None
        if not isinstance(reply, dict) or 'control' not in reply:
            raise RuntimeError('the script on the PC is too old. Run git pull there')
        self.state, self.problem, self.delay = reply, None, time.monotonic() - sent
        return reply

    def steer(self):
        """The held key, 10 times a second. Otherwise a sign of life, which also keeps control."""
        while self.running:
            key = self.steering
            started = time.monotonic()
            try:
                self.post({'gesture': GESTURES.get(key, 'Hover')}, 0.5)
            except Exception as exc:
                self.problem = explain(exc)
            pause = 0.1 if key else 0.3
            while self.running and self.steering == key and time.monotonic() - started < pause:
                time.sleep(0.01)

    def send(self, name, **details):
        """Moves and flips wait for the ones before them. Everything else cuts in and goes out at once."""
        with self.lock:
            self.has_control = True
            number = self.number = max(self.number + 1, int(time.time() * 1000))
            message = {'type': 'voice_command', 'command': name, 'id': number, **details}
            if name in ('move', 'flip'):
                self.pending.append((message, self.round))
                return
            self.round += 1
            self.pending.clear()
            message['now'] = True
            turn = self.round
        Thread(target=self.deliver, args=(message, turn), daemon=True).start()

    def deliver_in_order(self):
        while self.running:
            with self.lock:
                message, turn = self.pending.pop(0) if self.pending else (None, None)
            if message is None:
                time.sleep(0.01)
            else:
                self.deliver(message, turn)

    def deliver(self, message, turn):
        """Retries briefly, then says so: nothing is ever sent late. The PC runs a repeated id only once."""
        name = message['command']
        title = NAMES.get(name) or f'{message["direction"].capitalize()} {message["distance"] * 100:.0f} cm'
        # These are always worth another try, whatever was pressed since.
        insist = name in ('stop_motors', 'land')
        end = time.monotonic() + (5.0 if insist else 1.5)
        while True:
            try:
                reply = self.post(message, 0.4)
                self.say(f'{"✓" if reply["ok"] else "✗"} {title}: {reply["message"]}')
                return
            except Exception as exc:
                problem = explain(exc)
            if not self.running or time.monotonic() > end or (turn != self.round and not insist):
                self.say(f'✗ {title} MAY NOT HAVE ARRIVED: {problem}')
                return
            time.sleep(0.05)

    def say(self, text):
        self.lines.append(f'[{time.strftime("%H:%M:%S")}] {text}')

    def give_back(self):
        with self.lock:
            self.round += 1
            self.pending.clear()
            self.has_control = False

    def status(self):
        if self.problem:
            return f'✗ NOT CONNECTED: {self.problem}'
        state = self.state
        flight = ('LISTEN TEST' if state.get('listen_test') else 'LANDING' if state.get('landing')
                  else f'flying at {state.get("height", 0):.2f} m' if state.get('flying') else 'not flying yet')
        control = 'YOU HAVE CONTROL (g gives it back)' if state['control'] == 'laptop' else \
            f'headset has control{"" if state.get("headset") else " (not connected)"}, any key takes it'
        going = f' | {DIRECTIONS[self.steering].upper()}' if self.steering else ''
        return f'● {self.delay * 1000:.0f} ms | {flight} | {control} | step {self.step * 100:.0f} cm{going}'


def read_keys(text):
    """Splits what the terminal delivered into keys. Arrow keys arrive as several characters."""
    keys = []
    i = 0
    while i < len(text):
        if text[i] == '\x1b':
            if text[i + 1:i + 2] in ('[', 'O'):
                end = i + 2
                while end < len(text) and not text[end].isalpha() and text[end] != '~':
                    end += 1
                if end == i + 2 and text[end:end + 1] in ARROWS:
                    keys.append(ARROWS[text[end]])
                i = end + 1
            else:
                i += 2   # alt and a key
            continue
        keys.append(text[i].lower())
        i += 1
    # Pasted text is not a set of commands.
    return keys if len(set(keys)) <= 3 else []


def main():
    if len(sys.argv) != 2 or sys.argv[1] in ('-h', '--help'):
        raise SystemExit(__doc__)
    address = sys.argv[1].removeprefix('http://').rstrip('/') if hasattr(str, 'removeprefix') else sys.argv[1]
    if ':' not in address:
        address += ':5050'
    if not sys.stdin.isatty():
        raise SystemExit('Run this in a terminal window.')

    print(__doc__[__doc__.index('    w a s d'):__doc__.index('The first key')])
    laptop = Laptop(f'http://{address}/')
    terminal = sys.stdin.fileno()
    settings = termios.tcgetattr(terminal)
    last = {}                   # when each key was last seen
    try:
        tty.setcbreak(terminal)
        mode = termios.tcgetattr(terminal)
        mode[0] &= ~termios.IXON    # otherwise Ctrl+S freezes the window, and with it the keys
        termios.tcsetattr(terminal, termios.TCSANOW, mode)
        shown = None
        while True:
            ready, _, _ = select.select([terminal], [], [], 0.02)
            data = os.read(terminal, 256) if ready else None
            if data == b'':
                break
            now = time.monotonic()
            keys = read_keys(data.decode(errors='ignore')) if data else []
            for key in keys:
                gap = now - last.get(key, -1e9)
                last[key] = now
                if key == 'q':
                    return
                if key in GESTURES:
                    if laptop.steering == key or gap < REPEAT_GAP:
                        laptop.steering = key
                    else:
                        laptop.steering = None
                        laptop.send('move', direction=DIRECTIONS[key], distance=round(laptop.step, 2))
                elif key in COMMANDS:
                    laptop.steering = None
                    if gap > 0.6:   # once per press, not per repeat
                        laptop.send(COMMANDS[key])
                elif key in '123456789':
                    laptop.step = int(key) / 10
                elif key == 'g':
                    laptop.steering = None
                    laptop.give_back()
            if laptop.steering and now - last[laptop.steering] > RELEASE_AFTER:
                laptop.steering = None

            text = laptop.status()[:shutil.get_terminal_size().columns - 1]
            if text != shown or laptop.lines:
                sys.stdout.write('\r\x1b[K')
                while laptop.lines:
                    sys.stdout.write(laptop.lines.pop(0) + '\n')
                sys.stdout.write(text)
                sys.stdout.flush()
                shown = text
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(terminal, termios.TCSADRAIN, settings)
        laptop.give_back()
        laptop.running = False
        try:
            laptop.post({'gesture': 'Hover'}, 0.5)
            ending = 'The headset has control.'
        except Exception:
            ending = 'The PC did not answer. It hands control to the headset within 5 s.'
        print(f'\nQuit. This does not land the drones. {ending}')


if __name__ == '__main__':
    main()
