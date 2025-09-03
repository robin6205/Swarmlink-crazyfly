import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# df = pd.read_csv('system_id/crazyflie-brushed-upgrade-kit-max-thrust.csv')
df = pd.read_csv('system_id/crazyflie-brushless-max-thrust-max-torque.csv')

force = df['Force Z (N)']/4
torque = -df['Torque Z (N-m)']/4
torque2force = torque / force

plt.figure(figsize=(10, 6))
plt.subplot(2, 1, 1)
plt.plot(force[6:15], label='Force Z (N)', color='blue')
plt.legend()
plt.subplot(2, 1, 2)
plt.plot(torque2force[16:25], label='Torque to Force Ratio', color='green')
plt.xlabel('Time (s)')
plt.legend()
plt.show()

print(np.mean(force[4:14]))
print(np.mean(torque2force[16:25]))