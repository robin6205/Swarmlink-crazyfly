import numpy as np
import matplotlib.pyplot as plt
import sys

sys.path.append('/home/jonat/crazyflie-scripts-cflib')
import utils.cfusdlog as cfusdlog

# decode binary log data
logData = cfusdlog.decode("learning/log43")

# only focus on regular logging
logData: dict = logData['fixedFrequency']

# set window background to white
plt.rcParams['figure.facecolor'] = 'w'
    
# number of columns and rows for suplot
plotCols = 3
plotRows = 2

# current plot for simple subplot usage
plotCurrent = 0

# remove all data before mocap started
# mocapStartTimestamp = 25000
# mocapStartIndex = np.where(logData['timestamp'] >= mocapStartTimestamp)[0][0]
# for key in logData.keys():
#     logData[key] = logData[key][mocapStartIndex:]

# find where data collection started and ended
dataStartIdx = np.where(logData['ILBC.nominal_controller'] == 2)[0][0]
# dataEndIdx = np.where(logData['ILBC.nominal_controller'] == 1)[0]
# dataEndIdx = dataEndIdx[dataEndIdx > dataStartIdx][0]
dataEndIdx = dataStartIdx + 200

# arrange data
t = logData['timestamp'][dataStartIdx:dataEndIdx] - logData['timestamp'][dataStartIdx]
x = logData['stateEstimate.x'][dataStartIdx:dataEndIdx]
y = logData['stateEstimate.y'][dataStartIdx:dataEndIdx]
z = logData['stateEstimate.z'][dataStartIdx:dataEndIdx]
vx = logData['stateEstimate.vx'][dataStartIdx:dataEndIdx]
vy = logData['stateEstimate.vy'][dataStartIdx:dataEndIdx]
vz = logData['stateEstimate.vz'][dataStartIdx:dataEndIdx]
roll = np.deg2rad(logData['stateEstimate.roll'][dataStartIdx:dataEndIdx])
pitch = -np.deg2rad(logData['stateEstimate.pitch'][dataStartIdx:dataEndIdx])
yaw = np.deg2rad(logData['stateEstimate.yaw'][dataStartIdx:dataEndIdx])
wx = np.deg2rad(logData['gyro.x'][dataStartIdx:dataEndIdx])
wy = np.deg2rad(logData['gyro.y'][dataStartIdx:dataEndIdx])
wz = np.deg2rad(logData['gyro.z'][dataStartIdx:dataEndIdx])
thrust = logData['ILBC.nominal_thrust'][dataStartIdx:dataEndIdx]
torqueX = logData['ILBC.nominal_torqueX'][dataStartIdx:dataEndIdx]
torqueY = logData['ILBC.nominal_torqueY'][dataStartIdx:dataEndIdx]
torqueZ = logData['ILBC.nominal_torqueZ'][dataStartIdx:dataEndIdx]

print([x[0], y[0], z[0], vx[0], vy[0], vz[0], roll[0], pitch[0], yaw[0], wx[0], wy[0], wz[0]])

print(np.vstack([x, y, z, vx, vy, vz, roll, pitch, yaw, wx, wy, wz]))

# new figure
plt.figure(0)

# plotCurrent += 1
# plt.subplot(plotRows, plotCols, plotCurrent)
# plt.plot(logData['timestamp'], logData['stateEstimate.x'], '-', label='X')
# plt.plot(logData['timestamp'], logData['stateEstimate.y'], '-', label='Y')
# plt.plot(logData['timestamp'], logData['stateEstimate.z'], '-', label='Z')
# plt.axvline(logData['timestamp'][dataStartIdx], color='k', linestyle='--')
# plt.axvline(logData['timestamp'][dataEndIdx], color='r', linestyle='--')
# plt.xlabel('timestamp [ms]')
# plt.ylabel('Position [m]')
# plt.legend(loc=9, ncol=3, borderaxespad=0.)

# plotCurrent += 1
# plt.subplot(plotRows, plotCols, plotCurrent)
# plt.plot(logData['timestamp'], logData['stateEstimate.vx'], '-', label='Vx')
# plt.plot(logData['timestamp'], logData['stateEstimate.vy'], '-', label='Vy')
# plt.plot(logData['timestamp'], logData['stateEstimate.vz'], '-', label='Vz')
# plt.axvline(logData['timestamp'][dataStartIdx], color='k', linestyle='--')
# plt.axvline(logData['timestamp'][dataEndIdx], color='r', linestyle='--')

# plt.xlabel('timestamp [ms]')
# plt.ylabel('Velocity [m/s]')
# plt.legend(loc=9, ncol=3, borderaxespad=0.)

# plotCurrent += 1
# plt.subplot(plotRows, plotCols, plotCurrent)
# plt.plot(logData['timestamp'], logData['stateEstimate.roll'], '-', label='Roll')
# plt.plot(logData['timestamp'], -logData['stateEstimate.pitch'], '-', label='Pitch')
# plt.plot(logData['timestamp'], logData['stateEstimate.yaw'], '-', label='Yaw')
# plt.axvline(logData['timestamp'][dataStartIdx], color='k', linestyle='--')
# plt.axvline(logData['timestamp'][dataEndIdx], color='r', linestyle='--')

# plt.xlabel('timestamp [ms]')
# plt.ylabel('Attitude [°]')
# plt.legend(loc=9, ncol=3, borderaxespad=0.)

# plotCurrent += 1
# plt.subplot(plotRows, plotCols, plotCurrent)
# plt.plot(logData['timestamp'], logData['gyro.x'], '-', label='X')
# plt.plot(logData['timestamp'], logData['gyro.y'], '-', label='Y')
# plt.plot(logData['timestamp'], logData['gyro.z'], '-', label='Z')
# plt.axvline(logData['timestamp'][dataStartIdx], color='k', linestyle='--')
# plt.axvline(logData['timestamp'][dataEndIdx], color='r', linestyle='--')
# plt.xlabel('timestamp [ms]')
# plt.ylabel('Gyroscope [°/s]')
# plt.legend(loc=9, ncol=3, borderaxespad=0.)

# plotCurrent += 1
# plt.subplot(plotRows, plotCols, plotCurrent)
# plt.plot(logData['timestamp'], logData['ILBC.nominal_thrust'], '-', label='Thrust')
# plt.plot(logData['timestamp'], logData['ILBC.nominal_torqueX'], '-', label='TorqueX')
# plt.plot(logData['timestamp'], logData['ILBC.nominal_torqueY'], '-', label='TorqueY')
# plt.plot(logData['timestamp'], logData['ILBC.nominal_torqueZ'], '-', label='TorqueZ')
# plt.axvline(logData['timestamp'][dataStartIdx], color='k', linestyle='--')
# plt.axvline(logData['timestamp'][dataEndIdx], color='r', linestyle='--')
# plt.xlabel('timestamp [ms]')
# plt.ylabel('Nominal Control')
# plt.legend(loc=9, ncol=4, borderaxespad=0.)

plotCurrent += 1
plt.subplot(plotRows, plotCols, plotCurrent)
plt.plot(t, x, label='x')
plt.title('x')

plotCurrent += 1
plt.subplot(plotRows, plotCols, plotCurrent)
plt.plot(t, y, label='y')
plt.title('y')

plotCurrent += 1
plt.subplot(plotRows, plotCols, plotCurrent)
plt.plot(t, z, label='z')
plt.title('z')

plotCurrent += 1
plt.subplot(plotRows, plotCols, plotCurrent)
plt.plot(t, roll, label='roll')
plt.title('roll')

plotCurrent += 1
plt.subplot(plotRows, plotCols, plotCurrent)
plt.plot(t, pitch, label='pitch')
plt.title('pitch')

plotCurrent += 1
plt.subplot(plotRows, plotCols, plotCurrent)
plt.plot(t, yaw, label='yaw')
plt.title('yaw')

plt.show()
