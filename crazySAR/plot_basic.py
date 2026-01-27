import os
import pandas as pd
import matplotlib.pyplot as plt

CROP_TIME = 25 # seconds

files = sorted(os.listdir('crazySAR/data'))
dfs = [pd.read_csv(f'crazySAR/data/{file}') for file in files]

log_vars = dfs[0].columns[1:]

for log_var in log_vars:
    plt.figure(figsize=(10, 6))
    for i, df in enumerate(dfs):
        plt.plot(df['crazysar.t'][:int(CROP_TIME * 10)], df[log_var][:int(CROP_TIME * 10)], label=f'cf{files[i][-6:-4]}')
    plt.xlabel('Time (s)')
    plt.title(log_var)
    plt.legend()
    plt.show()