import matplotlib.pyplot as plt
import pandas as pd
from scipy.spatial.transform import Rotation as R
import glob

def find_latest_run():
    """Find the highest run number in the current directory"""
    # Use glob to find all folders matching the pattern *run_XX
    run_folders = glob.glob('*run_[0-9][0-9]')
    
    # Sort folders naturally (this works because run numbers are zero-padded)
    run_folders.sort()
    return run_folders[-1]  # Return the last (highest) one


def plot_mocap(df, title=''):
    fig, axs = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    fig.suptitle(title)
    axs[0].plot(df['time'], df['x'], '--', label='mocap_x')
    axs[0].plot(df['time'], df['y'], '--', label='mocap_y')
    axs[0].plot(df['time'], df['z'], '--', label='mocap_z')
    axs[0].set_title('Position Over Time')
    axs[0].set_ylabel('Position Value')
    axs[0].legend()
    axs[0].grid()
    
    axs[1].plot(df['time'], df['qx'], '--',label='mocap_qx')
    axs[1].plot(df['time'], df['qy'], '--',label='mocap_qy')
    axs[1].plot(df['time'], df['qz'], '--',label='mocap_qz')
    axs[1].plot(df['time'], df['qw'], '--',label='mocap_qw')
    axs[1].set_title('Quaternion Components Over Time')
    axs[1].set_ylabel('Quaternion Value')
    axs[1].legend()
    axs[1].grid()
    
    axs[2].plot(df['time'], df['roll'], '--',label='mocap_roll')
    axs[2].plot(df['time'], df['pitch'], '--',label='mocap_pitch')
    axs[2].plot(df['time'], df['yaw'], '--',label='mocap_yaw')
    axs[2].set_ylim([-10, 10])
    axs[2].set_title('Euler Angles')
    axs[2].set_ylabel('Angle (deg)')
    axs[2].set_xlabel('Time (s)')
    axs[2].legend()
    
    # plt.show()

    
def plot_state_estimates(translation_df, angle_df, title=''):
    
    fig, axs = plt.subplots(2, 2, figsize=(12, 10))
    fig.suptitle(title)
    axs[0][0].plot(translation_df['time'], translation_df['ctrlLQR.px'], label='x')
    axs[0][0].plot(translation_df['time'], translation_df['ctrlLQR.py'], label='y')
    axs[0][0].plot(translation_df['time'], translation_df['ctrlLQR.pz'], label='z')
    axs[0][0].set_title('Estimated Position')
    axs[0][0].set_ylabel('Position (m)')
    axs[0][0].legend()
    axs[0][0].grid()
    
    axs[0][1].plot(translation_df['time'], translation_df['ctrlLQR.vx'], label='vx')
    axs[0][1].plot(translation_df['time'], translation_df['ctrlLQR.vy'], label='vy')
    axs[0][1].plot(translation_df['time'], translation_df['ctrlLQR.vz'], label='vz')
    axs[0][1].set_title('Estimated Velocity')
    axs[0][1].set_xlabel('Time (s)')
    axs[0][1].set_ylabel('Velocity (m/s)')
    axs[0][1].legend()
    axs[0][1].grid()
    
    axs[1][0].plot(angle_df['time'], angle_df['ctrlLQR.roll'], label='roll')
    axs[1][0].plot(angle_df['time'], angle_df['ctrlLQR.pitch'], label='pitch')
    axs[1][0].plot(angle_df['time'], angle_df['ctrlLQR.yaw'], label='yaw')
    axs[1][0].set_ylim([-10, 10])
    axs[1][0].set_title('Estimated Attitude')
    axs[1][0].set_ylabel('Angle (deg)')
    axs[1][0].legend()
    axs[1][0].grid()
    
    axs[1][1].plot(angle_df['time'], angle_df['ctrlLQR.wx'], label='wx')
    axs[1][1].plot(angle_df['time'], angle_df['ctrlLQR.wy'], label='wy')
    axs[1][1].plot(angle_df['time'], angle_df['ctrlLQR.wz'], label='wz')
    axs[1][1].set_title('Estimated Angular Velocity')
    axs[1][1].set_xlabel('Time (s)')
    axs[1][1].set_ylabel('Angular Velocity (deg/s)')
    axs[1][1].legend()
    axs[1][1].grid()
    
    # plt.show()
    
def plot_lqr_output(lqr_df, title=''):
    
    fig, axs = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    fig.suptitle(title)
    axs[0].plot(lqr_df['time'], lqr_df['ctrlLQR.leftMotor'], label='Left Motor')
    axs[0].plot(lqr_df['time'], lqr_df['ctrlLQR.rightMotor'], label='Right Motor')
    axs[0].set_title('Bicopter Motor Outputs')
    axs[0].set_ylabel('Commanded Thrust (N)')
    axs[0].grid()
    axs[0].legend()
    
    axs[1].plot(lqr_df['time'], lqr_df['ctrlLQR.leftServo'], label='Left Servo (Before Offset)')
    axs[1].plot(lqr_df['time'], lqr_df['ctrlLQR.rightServo'], label='Right Servo (Before Offset)')
    axs[1].plot(lqr_df['time'], lqr_df['ctrlLQR.offset'], label='offset', linestyle='-', color='black')
    axs[1].set_ylabel('Angle (deg)')
    axs[1].grid()
    axs[1].legend()
    
    axs[2].plot(lqr_df['time'], lqr_df['bideck.pa6_raw'], label='Left Servo (Measured)')
    axs[2].plot(lqr_df['time'], lqr_df['bideck.pa7_raw'], label='Right Servo (Measured)')
    axs[2].set_ylabel('Angle (deg)')
    axs[2].set_xlabel('Time (s)')
    axs[2].grid()
    axs[2].legend()
    
    # plt.show()

def plot_mocap_vs_state_estimates(mocap_df, translation_df, angle_df, title=''):
    fig, axs = plt.subplots(3,2, figsize=(12,10))
    fig.suptitle(title)
    axs[0][0].plot(translation_df['time'], translation_df['ctrlLQR.px'], '-', label='cf_x')
    axs[0][0].plot(mocap_df['time'], mocap_df['x'], '--', label='mocap_x')
    axs[0][0].set_title('Position')
    axs[0][0].set_ylabel('X Position (m)')
    
    # calculate the mean of the final 5 seconds
    last_time = mocap_df['time'].max()
    mean_mocap_x = mocap_df[mocap_df['time'] > last_time - 5]['x'].mean()
    print(f'Mean mocap_x (last 5s): {mean_mocap_x}')
    axs[0][0].axhline(mean_mocap_x, color='black', linestyle='-.', label=f'Mean (last 5s)={mean_mocap_x:.2f}')
    
    axs[0][0].legend()
    axs[0][0].grid()
    
    axs[1][0].plot(translation_df['time'], translation_df['ctrlLQR.py'], '-', label='cf_y')
    axs[1][0].plot(mocap_df['time'], mocap_df['y'], '--', label='mocap_y')
    axs[1][0].set_ylabel('Y Position (m)')
    axs[1][0].legend()
    axs[1][0].grid()
    
    axs[2][0].plot(translation_df['time'], translation_df['ctrlLQR.pz'], '-', label='cf_z')
    axs[2][0].plot(mocap_df['time'], mocap_df['z'], '--', label='mocap_z')
    axs[2][0].set_ylabel('Z Position (m)')
    axs[2][0].set_xlabel('Time (s)')
    axs[2][0].legend()
    axs[2][0].grid()
    
    axs[0][1].plot(angle_df['time'], angle_df['ctrlLQR.roll'], '-', label='cf_roll')
    axs[0][1].plot(mocap_df['time'], mocap_df['roll'], '--', label='mocap_roll')
    axs[0][1].set_ylim([-10, 10])
    axs[0][1].set_title('Attitude')
    axs[0][1].set_ylabel('Roll (deg)')
    axs[0][1].legend()
    axs[0][1].grid()    
    
    axs[1][1].plot(angle_df['time'], angle_df['ctrlLQR.pitch'], '-', label='cf_pitch')
    axs[1][1].plot(mocap_df['time'], mocap_df['pitch'], '--', label='mocap_pitch')
    axs[1][1].set_ylim([-10, 10])
    axs[1][1].set_ylabel('Pitch (deg)')
    # calculate mean pitch (last 5s)
    mean_mocap_pitch = mocap_df[mocap_df['time'] > last_time - 5]['pitch'].mean()
    print(f'Mean mocap_pitch (last 5s): {mean_mocap_pitch}')
    axs[1][1].axhline(mean_mocap_pitch, color='black', linestyle='-.', label=f'Mean (last 5s)={mean_mocap_pitch:.2f}')
    
    axs[1][1].legend()
    axs[1][1].grid()
    
    axs[2][1].plot(angle_df['time'], angle_df['ctrlLQR.yaw'], '-', label='cf_yaw')
    axs[2][1].plot(mocap_df['time'], mocap_df['yaw'], '--', label='mocap_yaw')
    axs[2][1].set_ylim([-10, 10])
    axs[2][1].set_ylabel('Yaw (deg)')
    axs[2][1].set_xlabel('Time (s)')
    axs[2][1].legend()
    axs[2][1].grid()
    
    
def process_terminal_output(filename):
    # used to synchronize the mocap and state estimate plots
    with open(filename, 'r') as f:
        lines = f.readlines()
        
    takeoffTimeEpoch = 0
    
    for line in lines:
        if line.find('leftServoTrim =') != -1:
            leftServoTrim = int(line.split('=')[1])
        elif line.find('rightServoTrim =') != -1:
            rightServoTrim = int(line.split('=')[1])
        elif line.find('leftMotorTrim =') != -1:
            leftMotorTrim = float(line.split('=')[1])
        elif line.find('rightMotorTrim =') != -1:
            rightMotorTrim = float(line.split('=')[1])
        elif line.find('Taking off...') != -1:
            takeoffTimeEpoch = float(line.split(',')[0])

    return takeoffTimeEpoch, (leftServoTrim, rightServoTrim, leftMotorTrim, rightMotorTrim)

# set the prefix to the proper folder
import argparse
parser = argparse.ArgumentParser(description='Process trimming meloncopter data.')
parser.add_argument('prefix', type=str, nargs='?', default=find_latest_run(), help='Folder prefix for the data files')
args = parser.parse_args()
prefix = args.prefix
takeoffTimeEpoch, trimming_params = process_terminal_output(prefix+'/terminal.log')

# load the data frames
mocap_df = pd.read_csv(prefix+'/mocap.csv', skipinitialspace=True)
mocap_df['time'] = mocap_df['epoch'] - takeoffTimeEpoch
# for mocap, we also need to convert quaternions to euler angles
rolls, pitchs, yaws = [], [], []
for qx, qy, qz, qw in zip(mocap_df['qx'], mocap_df['qy'], mocap_df['qz'], mocap_df['qw']):
    r = R.from_quat([qx, qy, qz, qw])
    roll, pitch, yaw = r.as_euler('xyz', degrees=True)
    rolls.append(roll)
    pitchs.append(pitch)
    yaws.append(yaw)
mocap_df['roll'] = rolls
mocap_df['pitch'] = pitchs
mocap_df['yaw'] = yaws
    
translation_df = pd.read_csv(prefix+'/translation.csv', skipinitialspace=True)
translation_df['time'] = translation_df['epoch'] - takeoffTimeEpoch

angle_df = pd.read_csv(prefix+'/angle.csv', skipinitialspace=True)
angle_df['time'] = angle_df['epoch'] - takeoffTimeEpoch

lqr_df = pd.read_csv(prefix+'/LQR.csv', skipinitialspace=True)
lqr_df['time'] = lqr_df['epoch'] - takeoffTimeEpoch

# trim all dataframes to only include time 0 to 20 seconds
t_final = 20
mocap_df = mocap_df[(mocap_df['time'] >= 0) & (mocap_df['time'] <= t_final)]
translation_df = translation_df[(translation_df['time'] >= 0) & (translation_df['time'] <= t_final)]
angle_df = angle_df[(angle_df['time'] >= 0) & (angle_df['time'] <= t_final)]
lqr_df = lqr_df[(lqr_df['time'] >= 0) & (lqr_df['time'] <= t_final)]

title = f'{prefix}\nTrimming Params: LST={trimming_params[0]}, RST={trimming_params[1]}, LMT={trimming_params[2]}, RMT={trimming_params[3]}'
plot_mocap_vs_state_estimates(mocap_df, translation_df, angle_df, title=title)
plot_state_estimates(translation_df, angle_df, title=title)
plot_lqr_output(lqr_df, title=title)

plt.show()