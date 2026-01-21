import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv('crazySAR/log01.csv')

t = df['ctrlLee2.t']
F_d1 = df['ctrlLee2.F_d1']
F_d2 = df['ctrlLee2.F_d2']
F_d3 = df['ctrlLee2.F_d3']

plt.figure(figsize=(10, 6))
plt.plot(F_d1, label='F_d1')
plt.plot(F_d2, label='F_d2')
plt.plot(F_d3, label='F_d3')
plt.xlabel('Time (s)')
plt.legend()
plt.show()