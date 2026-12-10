import argparse
import time

import motioncapture


parser = argparse.ArgumentParser()
parser.add_argument('--host', default='192.168.1.115')
parser.add_argument('--seconds', type=float, default=30.0)
args = parser.parse_args()

print(f'Connecting to Vicon at {args.host}...')
mc = motioncapture.connect('vicon', {'hostname': args.host})

start = time.time()
while time.time() - start < args.seconds:
    mc.waitForNextFrame()

    if not mc.rigidBodies:
        print('No rigid bodies visible.')
        continue

    print('Visible rigid bodies:')
    for name, obj in sorted(mc.rigidBodies.items()):
        x, y, z = obj.position
        print(f'  {name}: x={x:.2f}, y={y:.2f}, z={z:.2f}')

    time.sleep(0.5)
