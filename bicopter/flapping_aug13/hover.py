import sys
sys.path.append('../../utils') 
from base_flight import *

def simple_hover(cf, logger, mocap_positions):
    
    x, y, z = mocap_positions[-1][1:4]
    logger.info(f"Initial mocap position: x={x}, y={y}, z={z}")
    
    arm(cf, logger)
    time.sleep(1)
    
    takeoff(cf, logger, 1.0, 1.0)
    time.sleep(1)
    
    go_to(cf, logger, -2, 0, 1, 0, 2)
    time.sleep(5.0)
            
    logger.info('Enabling Flapping...')
    cf.param.set_value('ctrlLQR.flap_en', str(1))
    logger.info('Enabling Flapping Complete.')
    time.sleep(10.0)
            
    logger.info('Disabling Flapping...')
    cf.param.set_value('ctrlLQR.flap_en', str(3))
    logger.info('Disabling Flapping Complete.')
    time.sleep(3.0)
    
    go_to(cf, logger, x, y, z+0.2, 0, 3.0)
    time.sleep(5.0)
    
    # disarm and stop will be called in base_flight.py after user function ends
    # or e_stop will be called if an exception or keyboard interrupt occurs

if __name__ == '__main__':
    
    params = {
        'stabilizer.estimator': '2',
        'stabilizer.controller': '6',
        'powerDist.leftServoTrim': '88',
        'powerDist.rightServoTrim': '63',
        'powerDist.leftMotorTrim': '1.00',
        'powerDist.rightMotorTrim': '1.00',
        'ctrlLQR.flap_hz': '5.0',
        'ctrlLQR.flap_a': '10.0',
    }
    
    log_variables = [
            {
                'name': 'translation',
                'period_in_ms': 20,
                'variables': {
                    'ctrlLQR.px': 'float',
                    'ctrlLQR.py': 'float',
                    'ctrlLQR.pz': 'float',
                    'ctrlLQR.vx': 'float',
                    'ctrlLQR.vy': 'float',
                    'ctrlLQR.vz': 'float',
                },
            },
            {
                'name': 'angle',
                'period_in_ms': 20,
                'variables': {
                    'ctrlLQR.roll': 'float',
                    'ctrlLQR.pitch': 'float',
                    'ctrlLQR.yaw': 'float',
                    'ctrlLQR.wx': 'float',
                    'ctrlLQR.wy': 'float',
                    'ctrlLQR.wz': 'float',
                },
            },
            {
                'name': 'LQR',
                'period_in_ms': 10,
                'variables': {
                    'ctrlLQR.leftMotor': 'float',
                    'ctrlLQR.rightMotor': 'float',
                    'ctrlLQR.leftServo': 'float',
                    'ctrlLQR.rightServo': 'float',
                    'ctrlLQR.offset': 'float',
                    'bideck.pa6_raw': 'uint16_t',
                    'bideck.pa7_raw': 'uint16_t',
                },
            },
        ]

    run_flight_test(simple_hover, params=params, log_variables=log_variables)