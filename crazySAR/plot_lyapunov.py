import numpy as np
import numpy.linalg as la
import pandas as pd
import os
import matplotlib.pyplot as plt

CROP_TIME = 25 # seconds

files = os.listdir('crazySAR/data')
n = len(files) - 1

kR = 5
kv = 5

l_max = 0.3649
B = 0 # TODO
beta = 10/3 # TODO

c2 = np.min([
    np.sqrt(kR),
    (kv - 2*beta*B*(n-1)) / (1 + 2*beta*(n-1)*np.pi*l_max),
    kR*(kv - 2*beta*B*(n-1)) / (0.25*kv**2 + kR*(1 + 2*beta*(n-1)*np.pi*l_max))
])*0.5

V = 0

for file in files:
    df = pd.read_csv(f'crazySAR/data/{file}')

    eR = np.array(df['crazysar.eR_geo'])
    ev = np.array(df[['crazysar.ev1_geo', 'crazysar.ev2_geo']])

    V += 0.5*kR*np.square(eR) + 0.5*la.norm(ev, axis=1)**2 + c2*np.multiply(eR, ev[:, 0])

plt.figure()
plt.plot(df['crazysar.t'][:int(CROP_TIME * 10)], V[:int(CROP_TIME * 10)])
plt.axvline(7.1, color='red', linestyle='--', label='sf')
plt.axvline(15.1, color='red', linestyle='--', label='sf')
plt.show()