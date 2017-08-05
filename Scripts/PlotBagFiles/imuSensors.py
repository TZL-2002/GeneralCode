from __future__ import print_function, division

import sys
import matplotlib.pyplot as plt
from convertToPickle import getData

time,df,fname = getData(sys.argv)
print('Plotting')

fig = plt.figure() 
fig.suptitle(fname)
n = 2  # num sub-plots
fig.add_subplot(2, 3, 1)
for i in range(2):
    for j in range(3):
        if i==j and i==0:
            fig.add_subplot(2, 3, 1+i*3+j)    
        else:
            fig.add_subplot(2, 3, 1+i*3+j, sharex=fig.axes[0])    

for j in range(3):
    axNo = 0*3+j
    fig.axes[axNo].plot(time, df['telemetry__accelerometer'+'012'[j]].values,'g.', label='imu')
    #fig.axes[axNo].plot(time, df['mocap_output__pos'+'xyz'[j]].values,'r.', label='mocap')
    #fig.axes[axNo].plot(time, df['estimator__pos'+'xyz'[j]].values,'bx', label='est')
    fig.axes[axNo].set_ylabel('Accelerometer'+'xyz'[j])
for j in range(3):
    axNo = 1*3+j
    fig.axes[axNo].plot(time, df['telemetry__rateGyro'+'012'[j]].values,'g.', label='imu')
    fig.axes[axNo].set_ylabel('Gyro '+'xyz'[j])


fig.axes[0].legend()

plt.show()
