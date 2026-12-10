import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie


uris = (
    'radio://0/80/2M/E7E7E7E711',
    'radio://0/80/2M/E7E7E7E713',
    'radio://0/80/2M/E7E7E7E714',
    'radio://0/80/2M/E7E7E7E716',
)


def set_led(cf, color):
    try:
        cf.param.set_value('colorLedBot.wrgb8888', color)
    except Exception as exc:
        print(f'    LED param failed: {exc}')


cflib.crtp.init_drivers()

for uri in uris:
    input(f'Press Enter to blink the drone at {uri}. Watch which physical drone changes color.')
    print(f'Connecting to {uri}...')

    try:
        with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
            cf = scf.cf
            print('  Connected. Blinking purple for 8 seconds.')

            for _ in range(8):
                set_led(cf, 0x007F007F)
                time.sleep(0.5)
                set_led(cf, 0x00000000)
                time.sleep(0.5)

            print('  Done.')

    except Exception as exc:
        print(f'  Failed: {exc}')

print('Finished radio URI identification.')
