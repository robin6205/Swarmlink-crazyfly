import numpy as np
import matplotlib.pyplot as plt
import sys

sys.path.append('/home/jonat/crazyflie-scripts-cflib')
import utils.cfusdlog as cfusdlog

# decode binary log data
logData = cfusdlog.decode("learning/log05")

# only focus on regular logging
logData: dict = logData['fixedFrequency']

# set window background to white
plt.rcParams['figure.facecolor'] = 'w'
    
# number of columns and rows for suplot
plotCols = 1
plotRows = 5

# current plot for simple subplot usage
plotCurrent = 0

# remove all data before mocap started
mocapStartTimestamp = 25000
mocapStartIndex = np.where(logData['timestamp'] >= mocapStartTimestamp)[0][0]
for key in logData.keys():
    logData[key] = logData[key][mocapStartIndex:]

# new figure
plt.figure(0)

plotCurrent += 1
plt.subplot(plotRows, plotCols, plotCurrent)
plt.plot(logData['timestamp'], logData['stateEstimate.x'], '-', label='X')
plt.plot(logData['timestamp'], logData['stateEstimate.y'], '-', label='Y')
plt.plot(logData['timestamp'], logData['stateEstimate.z'], '-', label='Z')
plt.xlabel('timestamp [ms]')
plt.ylabel('Position [m]')
plt.legend(loc=9, ncol=3, borderaxespad=0.)

plotCurrent += 1
plt.subplot(plotRows, plotCols, plotCurrent)
plt.plot(logData['timestamp'], logData['stateEstimate.vx'], '-', label='Vx')
plt.plot(logData['timestamp'], logData['stateEstimate.vy'], '-', label='Vy')
plt.plot(logData['timestamp'], logData['stateEstimate.vz'], '-', label='Vz')
plt.xlabel('timestamp [ms]')
plt.ylabel('Velocity [m/s]')
plt.legend(loc=9, ncol=3, borderaxespad=0.)

plotCurrent += 1
plt.subplot(plotRows, plotCols, plotCurrent)
plt.plot(logData['timestamp'], logData['stateEstimate.roll'], '-', label='Roll')
plt.plot(logData['timestamp'], -logData['stateEstimate.pitch'], '-', label='Pitch')
plt.plot(logData['timestamp'], logData['stateEstimate.yaw'], '-', label='Yaw')
plt.xlabel('timestamp [ms]')
plt.ylabel('Attitude [°]')
plt.legend(loc=9, ncol=3, borderaxespad=0.)

plotCurrent += 1
plt.subplot(plotRows, plotCols, plotCurrent)
plt.plot(logData['timestamp'], logData['gyro.x'], '-', label='X')
plt.plot(logData['timestamp'], logData['gyro.y'], '-', label='Y')
plt.plot(logData['timestamp'], logData['gyro.z'], '-', label='Z')
plt.xlabel('timestamp [ms]')
plt.ylabel('Gyroscope [°/s]')
plt.legend(loc=9, ncol=3, borderaxespad=0.)

plotCurrent += 1
plt.subplot(plotRows, plotCols, plotCurrent)
plt.plot(logData['timestamp'], logData['ILBC.nominal_thrust'], '-', label='Thrust')
plt.plot(logData['timestamp'], logData['ILBC.nominal_torqueX'], '-', label='TorqueX')
plt.plot(logData['timestamp'], logData['ILBC.nominal_torqueY'], '-', label='TorqueY')
plt.plot(logData['timestamp'], logData['ILBC.nominal_torqueZ'], '-', label='TorqueZ')
plt.xlabel('timestamp [ms]')
plt.ylabel('Nominal Control')
plt.legend(loc=9, ncol=4, borderaxespad=0.)

plt.show()
