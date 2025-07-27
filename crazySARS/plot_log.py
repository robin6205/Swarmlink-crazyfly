import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv('crazySARS/log04.csv')

t = df['time']
eR = df['eR']
ev1 = df['ev1']
ev2 = df['ev2']
# ei = df['ei']

plt.figure(figsize=(10, 6))
plt.plot(t, eR, label='eR', color='blue')
plt.plot(t, ev1, label='ev1', color='orange')
plt.plot(t, ev2, label='ev2', color='green')
# plt.plot(t, ei, label='ei', color='red')
plt.xlabel('Time (s)')
plt.legend()
plt.show()