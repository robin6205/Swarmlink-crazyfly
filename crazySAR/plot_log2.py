import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv('crazySAR/log11.csv')

t = df['time']
eR_geo = df['eR_geo']

plt.figure(figsize=(10, 6))
plt.plot(eR_geo, label='eR_geo', color='blue')
plt.xlabel('Time (s)')
plt.legend()
plt.show()