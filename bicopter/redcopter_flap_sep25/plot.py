import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import RigidTransform as Tf
import glob
import argparse
import os

import matplotlib.pyplot as plt
from matplotlib.widgets import Button

from hyunlabutils import cfusdlog

def find_latest_run():
    """Find the highest run number in the current directory"""
    # Use glob to find all folders matching the pattern *run_XX
    run_folders = glob.glob('*run[0-9][0-9]')
    
    # Sort folders naturally (this works because run numbers are zero-padded)
    run_folders.sort()
    return run_folders[-1]  # Return the last (highest) one

# argument for which folder's mocap data to analyse
parser = argparse.ArgumentParser(description='Process trimming meloncopter data.')
parser.add_argument('prefix', type=str, nargs='?', default=find_latest_run(), help='Folder prefix for the data files')
args = parser.parse_args()
prefix = args.prefix
run_number = int(prefix[-2:])

# load the mocap data
# redcopter_df = pd.read_csv(os.path.join(prefix, 'mocap_Redcopter.csv'))
# left_df = pd.read_csv(os.path.join(prefix, 'mocap_RedcopterLeft.csv'))
# right_df = pd.read_csv(os.path.join(prefix, 'mocap_RedcopterRight.csv'))

# load the experimental info
info_path = os.path.join(os.path.dirname(__file__), 'experiment-info.csv')
info_df = pd.read_csv(info_path, skipinitialspace=True)

# load the log00 data
usd_path = os.path.join(os.path.dirname(__file__), 'microsd', f'log{prefix[-2:]}')
log_data = cfusdlog.decode(usd_path)['fixedFrequency']
log_df = pd.DataFrame()
for variable, data in log_data.items():
    log_df[variable] = data

# create a time axis, in seconds, with 0 corresponding to the first recording value
log_df['time'] = (log_df['ctrlLQR.tick'] - log_df.loc[0, 'ctrlLQR.tick']) / 1000.0
# create a plot of the 12 states
fig, axs = plt.subplots(3, 2, sharex=True, figsize=(16, 10))
axs = axs.flatten()

axs[0].plot(log_df['time'], log_df['ctrlLQR.px'], label='px')
axs[0].plot(log_df['time'], log_df['ctrlLQR.py'], label='py')
axs[0].plot(log_df['time'], log_df['ctrlLQR.pz'], label='pz')
axs[0].plot(log_df['time'], log_df['ctrlLQR.avgX'], label='avgX')
axs[0].legend()
axs[0].grid()
axs[0].set_title('Positions')
axs[0].set_ylabel('Position (m)')

axs[1].plot(log_df['time'], log_df['ctrlLQR.vx'], label='vx')
axs[1].plot(log_df['time'], log_df['ctrlLQR.vy'], label='vy')
axs[1].plot(log_df['time'], log_df['ctrlLQR.vz'], label='vz')
axs[1].plot(log_df['time'], log_df['ctrlLQR.avgVx'], label='avgVx')
axs[1].legend()
axs[1].grid()
axs[1].set_title('Velocities')
axs[1].set_ylabel('Velocity (m/s)')

axs[2].plot(log_df['time'], log_df['ctrlLQR.roll'], label='roll')
axs[2].plot(log_df['time'], log_df['ctrlLQR.pitch'], label='pitch')
axs[2].plot(log_df['time'], log_df['ctrlLQR.yaw'], label='yaw')
axs[2].plot(log_df['time'], log_df['ctrlLQR.avgPitch'], label='avgPitch')
axs[2].legend()
axs[2].grid()
axs[2].set_title('Euler Angles')
axs[2].set_ylabel('Angle (deg)')

axs[3].plot(log_df['time'], log_df['ctrlLQR.wx'], label='wx')
axs[3].plot(log_df['time'], log_df['ctrlLQR.wy'], label='wy')
axs[3].plot(log_df['time'], log_df['ctrlLQR.wz'], label='wz')
axs[3].plot(log_df['time'], log_df['ctrlLQR.avgWy'], label='avgWy')
axs[3].legend()
axs[3].grid()
axs[3].set_title('Angular Velocities')
axs[3].set_ylabel('Anglular Velocity (deg/s)')

axs[4].plot(log_df['time'], log_df['ctrlLQR.leftServo'], label='left servo')
axs[4].plot(log_df['time'], log_df['ctrlLQR.rightServo'], label='right servo')
axs[4].plot(log_df['time'], log_df['ctrlLQR.offset'], label='offset')
axs[4].legend()
axs[4].grid()
axs[4].set_title('Servo Angles')
axs[4].set_ylabel('Angle (deg)')
axs[4].set_xlabel('Time (s)')

axs[5].plot(log_df['time'], log_df['ctrlLQR.flap_mode'], label='flapping mode (3 = enabled)')
axs[5].plot(log_df['time'], log_df['ctrlLQR.flap_filter'], label='use cycle averaging? (1 = enabled)')
axs[5].legend()
axs[5].grid()
axs[5].set_title('Modes')
axs[5].set_xlabel('Time (s)')

averaging_variables = []
for avg_variable in ['avg_pitch', 'avg_wy', 'avg_x', 'avg_vx']:
    if info_df.loc[run_number, avg_variable]:
        averaging_variables.append(avg_variable.split('_')[1])

fig.suptitle(f'{prefix}. Flapping: {info_df.loc[run_number, 'flap_freq']} Hz, {info_df.loc[run_number, 'flap_a']} deg. '\
    f'Cycle Averaging = {info_df.loc[run_number, 'averaging_length_ms']} (ms). '\
    f'{'Cycle Averaging Variables: ' + ', '.join(averaging_variables) if len(averaging_variables) > 0 else ''}'\
    f'{'\n' + 'Notes: ' + info_df.loc[run_number, 'notes'] if info_df.loc[run_number, 'notes'] != 'na' else ''}')


# Create a button
ax_zoom_button = plt.axes([0.7, 0.01, 0.12, 0.05])  # x, y, width, height in figure coordinates
zoom_button = Button(ax_zoom_button, 'Zoom to Filter Enabled', color='khaki')

ax_flapping_button = plt.axes([0.5, 0.01, 0.12, 0.05])  # x, y, width, height in figure coordinates
flapping_button = Button(ax_flapping_button, 'Zoom to Flapping Enabled', color='lightblue')

ax_reset_button = plt.axes([0.3, 0.01, 0.12, 0.05])
reset_button = Button(ax_reset_button, 'Reset Zoom')
plt.tight_layout()
plt.subplots_adjust(bottom=0.1)

filter_en_index = log_df[log_df['ctrlLQR.flap_filter'] == 1].index[0]
filter_en_range = (log_df.loc[filter_en_index, 'time'], log_df.loc[len(log_df)-1,'time'])
original_range = (log_df.loc[0, 'time'], log_df.loc[len(log_df)-1,'time'])

flap_en_index = log_df[log_df['ctrlLQR.flap_mode'] == 2].index[0]
flap_en_range = (log_df.loc[flap_en_index, 'time'], log_df.loc[len(log_df)-1,'time'])

# automatically add shading to the plots
for ax in axs:
    ax.axvspan(flap_en_range[0], filter_en_range[0], color='blue', alpha=0.2)
    ax.axvspan(filter_en_range[0], filter_en_range[1], color='orange', alpha=0.2)

# Button callback
def zoom_filter_range(event):
    for ax in axs:
        ax.set_xlim(filter_en_range)
    fig.canvas.draw_idle()

zoom_button.on_clicked(zoom_filter_range)

def zoom_flapping_range(event):
    for ax in axs:
        ax.set_xlim(flap_en_range)
    fig.canvas.draw_idle()
    
flapping_button.on_clicked(zoom_flapping_range)

def reset_zoom(event):
    for ax in axs:
        ax.set_xlim(original_range)
    fig.canvas.draw_idle()
    
reset_button.on_clicked(reset_zoom)

plt.show()



# # add the representations Tsb for each dataframe
# for df in (redcopter_df, left_df, right_df):
#     # set the time 
#     df['time'] = df['epoch'] - df.loc[0, 'epoch']
#     # df['Tsb'] = Tf.identity()
#     for i in range(len(df)):
#         Rsb = R.from_quat((df.loc[i, 'qx'], df.loc[i, 'qy'], df.loc[i, 'qz'], df.loc[i, 'qw']))
#         p = (df.loc[i, 'x'], df.loc[i, 'y'], df.loc[i, 'z'])
#         df.loc[i, 'Tsb'] = Tf.from_components(p, Rsb)

# # now calculate the relative transforms of the left and right from in the body frame
# for df in (left_df, right_df):
#     for i in range(len(df)):
#         # calculate the transform between the body frame and the servo frame
#         df.loc[i, 'Tbb1'] = redcopter_df.loc[i, 'Tsb'].inv() * df.loc[i, 'Tsb']
        
#         # now, compute the angle by looking at the 2nd column of the rotation matrix
#         p, Rbb1 = df.loc[i, 'Tbb1'].as_components()
#         Rbb1 = Rbb1.as_matrix()
#         col1 = Rbb1[:, 0]
#         angle = np.acos(np.dot(col1, np.array([1,0,0])))
        
#         df.loc[i, 'delta'] = angle
