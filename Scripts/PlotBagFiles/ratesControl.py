from __future__ import print_function, division

import sys
import matplotlib.pyplot as plt
import numpy as np
from convertToPickle import getData, removeInvalids

time,df,fname = getData(sys.argv)
print('Plotting')

fig = plt.figure()
fig.suptitle(fname)
n = 5  # num sub-plots
fig.add_subplot(n, 1, 1)
for i in range(2, n + 1):
        fig.add_subplot(n, 1, i, sharex=fig.axes[0])    


#Thrust
sumMotorForces = np.zeros_like(df['telemetry__motorForces0'].values)
for j in range(4):
    sumMotorForces += df['telemetry__motorForces'+str(j)].values 


mass = 38e-3  #kg


fig.axes[0].plot(*removeInvalids(time, df['telemetry__accelerometer2'].values), color='b', label='meas z')
fig.axes[0].plot(*removeInvalids(time, df['telemetry__debugVals0'].values), color='c',label='tel cmd')
fig.axes[0].plot(*removeInvalids(time, df['radio_command__debugvals0'].values), color='k', label='radio cmd')
fig.axes[0].plot(*removeInvalids(time, sumMotorForces/mass), color='r', label='motor forces')
fig.axes[0].set_ylabel('Acceleration')
fig.axes[0].legend()

#gyro
for j in range(3):
    fig.axes[1+j].plot(*removeInvalids(time, df['telemetry__rateGyro'+'012'[j]].values), color='b',label='gyro')
    fig.axes[1+j].plot(*removeInvalids(time, df['radio_command__debugvals'+'123'[j]].values), color='k',label='radio cmd')
    if j<2:
        fig.axes[1+j].plot(*removeInvalids(time, df['telemetry__debugVals'+'12'[j]].values), color='c',label='tel cmd')

    fig.axes[1+j].set_ylabel('Rates '+'xyz'[j])

#motor forces
for j in range(4):
    fig.axes[4].plot(*removeInvalids(time, df['telemetry__motorForces'+str(j)].values), color='rgbc'[j], label='mot '+str(j))
fig.axes[4].set_ylabel('Motor forces [N]')

fig.axes[1].legend()
fig.axes[4].legend()
fig.axes[-1].set_xlabel('Time [s]')

plt.show()

