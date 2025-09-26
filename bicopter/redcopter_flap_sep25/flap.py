from hyunlabutils.base_flight import *
from hyunlabutils.xbox360_controller import Xbox360Controller

servoTrimValue = 75
flappingEnabled = 0 # set to 1 to turn on, set to 4 to turn off
flappingFilterEnabled = 0

def simple_hover(cf, logger, mocap_positions):
    
    x, y, z = mocap_positions['Redcopter'][-1][1:4]
    logger.info(f"Initial mocap position: x={x}, y={y}, z={z}")
    
    def increaseServoTrim():
        global servoTrimValue
        servoTrimValue += 5
        print(f'increaseServoTrim(): {servoTrimValue=}')
        cf.param.set_value('powerDist.leftServoTrim', str(servoTrimValue))
        cf.param.set_value('powerDist.rightServoTrim', str(servoTrimValue))
        
    def decreaseServoTrim():
        global servoTrimValue
        servoTrimValue -= 5
        print(f'decreaseServoTrim(): {servoTrimValue=}')
        cf.param.set_value('powerDist.leftServoTrim', str(servoTrimValue))
        cf.param.set_value('powerDist.rightServoTrim', str(servoTrimValue))
    
    # toggle flapping modes
    def xButtonPressed():
        global flappingEnabled
        if flappingEnabled == 0:
            # soft start
            flappingEnabled = 1
        elif flappingEnabled == 1:
            # soft stop
            flappingEnabled = 4
        else:
            # hard stop
            flappingEnabled = 0
            
        cf.param.set_value('ctrlLQR.flap_mode', str(flappingEnabled))
        
    # toggle filter mode
    def yButtonPressed():
        global flappingFilterEnabled
        if flappingFilterEnabled == 0:
            flappingFilterEnabled = 1
        else:
            flappingFilterEnabled = 0
            
        cf.param.set_value('ctrlLQR.flap_filter', str(flappingFilterEnabled))
        
    def bButtonPressed():
        cf.param.set_value('usd.logging', '0') # stop logging immediately
        e_stop(cf, logger)
        
    xbox = Xbox360Controller()
    xbox.add_axis_press_callback(xbox.DPAD_H, 1, increaseServoTrim)
    xbox.add_axis_press_callback(xbox.DPAD_H, -1, decreaseServoTrim)
    xbox.add_button_press_callback(xbox.B, bButtonPressed)
    xbox.add_button_press_callback(xbox.X, xButtonPressed)
    xbox.add_button_press_callback(xbox.Y, yButtonPressed)
    xbox.open()
    
    arm(cf, logger)
    time.sleep(1)
    
    takeoff(cf, logger, 1.5, 1)
    time.sleep(2.0)
    
    go_to(cf, logger, -1.2, 0, 1.2, 0, 3)
    # go_to(cf, logger, x, y, z-0.25, 0, 1)
    time.sleep(30.0) # up to 30 seconds of max flight time

    stop(cf, logger)
    disarm(cf, logger)
    
    xbox.close()

if __name__ == '__main__':
    
    params = {
        'stabilizer.estimator': '2',
        'stabilizer.controller': '6',
        'powerDist.leftServoTrim': f'{servoTrimValue}',
        'powerDist.rightServoTrim': f'{servoTrimValue}',
        'powerDist.leftMotorTrim': '1.00',
        'powerDist.rightMotorTrim': '1.00',
        'ctrlLQR.flap_hz': '10.0',
        'ctrlLQR.flap_a': '15.0',
        'ctrlLQR.flap_mode': '0',   # switch to 1 to enable, 4 to disable
        'ctrlLQR.flap_filter': '0', # switch to 1 to enable, 0 to disable
        # 'flightmode.althold': '1',
        'usd.logging': '1',
    }

    run_flight_test(simple_hover, 
                    uri='radio://0/80/2M/E7E7E7E7B2',
                    rigid_body_name=['Redcopter', 'RedcopterLeft', 'RedcopterRight'],
                    params=params, 
                    log_variables=[],
    )
    
