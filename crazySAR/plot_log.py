import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv('crazySAR/log06.csv')

t = df['time']
acc_x = df['acc.x']
acc_y = df['acc.y']
acc_z = df['acc.z'] - 1 # Subtract gravity
norm = np.linalg.norm([acc_x, acc_y, acc_z], axis=0)

plt.figure(figsize=(10, 6))
plt.plot(acc_x, label='acc.x', color='blue')
plt.plot(acc_y, label='acc.y', color='orange')
plt.plot(acc_z, label='acc.z', color='green')
plt.plot(norm, label='norm', color='red')
plt.xlabel('Time (s)')
plt.legend()
plt.show()