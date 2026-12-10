import argparse

import cflib.crtp


parser = argparse.ArgumentParser()
parser.add_argument('--prefix', default='E7E7E7E7')
parser.add_argument('--start', default='01')
parser.add_argument('--end', default='20')
args = parser.parse_args()


def parse_hex_byte(value):
    return int(value, 16)


cflib.crtp.init_drivers()

start = parse_hex_byte(args.start)
end = parse_hex_byte(args.end)

print(f'Scanning for Crazyflies with addresses {args.prefix}{start:02X} through {args.prefix}{end:02X}...')

found_any = False
for suffix in range(start, end + 1):
    address_string = f'{args.prefix}{suffix:02X}'
    address = int(address_string, 16)
    available = cflib.crtp.scan_interfaces(address)

    for uri, comment in available:
        found_any = True
        if comment:
            print(f'  {uri}  ({comment})')
        else:
            print(f'  {uri}')

if not found_any:
    print('No Crazyflies found.')
