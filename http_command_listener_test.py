import os
import time

from flask import Flask, request


app = Flask(__name__)


@app.route('/', methods=['POST'])
def index():
    payload = request.get_json(force=True, silent=True)
    remote = request.headers.get('X-Forwarded-For', request.remote_addr)

    print(f'[{time.strftime("%H:%M:%S")}] From {remote}: {payload}', flush=True)

    if isinstance(payload, dict):
        message_type = payload.get('type')
        command = payload.get('command') or payload.get('gesture')

        if message_type == 'voice_command':
            print(f'VOICE COMMAND: {command}', flush=True)
            if command == 'land':
                print('OVERRIDE WOULD LAND NOW', flush=True)
        elif 'gesture' in payload:
            print(f'AVP GESTURE: {payload["gesture"]}', flush=True)

    return 'ok', 200


if __name__ == '__main__':
    port = int(os.getenv('PORT', '5050'))
    print(f'Listening for test commands on 0.0.0.0:{port}')
    app.run(host='0.0.0.0', port=port, debug=False)
