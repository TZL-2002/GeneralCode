from __future__ import print_function, division
import struct
import numpy as np

vehId = 1

import pickle
inFile = 'flightrecorder_log_' + str(vehId).zfill(3) + '.pickle'
print('Reading file: <' + inFile + '>')
pickleFile = open(inFile, 'rb')
[vehIdRead, quad, radioCmd, uwbRequest, uwbResponse] = pickle.load(pickleFile)
pickleFile.close()

import matplotlib.pyplot as plt

fig, ax = plt.subplots(3, 1, sharex=True)
ax[0].plot(quad['t'], quad['accelerometer'])
ax[1].plot(quad['t'], quad['rateGyro'])
ax[2].plot(quad['t'][:-1], np.diff(quad['t']))

print(quad['t'])

plt.show()
