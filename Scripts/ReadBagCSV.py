# read the simulation log, and make a couple of plots

import numpy as np
import matplotlib.pyplot as plt
import sys

if len(sys.argv) < 2:
    print('Must provide filename')
    sys.exit()
else:
    fname = sys.argv[1]
        
# read the data:
data = np.genfromtxt(fname, delimiter=',')

t = data[1:, 0]
pos = data[1:, 8:11]
vel = data[1:, 11:14]
attYPR = data[1:, 14:17]
angVel = data[1:, 21:24]

# plot the data:
fig = plt.figure(1)
n = 4  # num sub-plots
fig.add_subplot(n, 1, 1)
for i in range(2, n + 1):
    fig.add_subplot(n, 1, i, sharex=fig.axes[0])

colours = 'rgb'
dim = 'xyz'
angle = 'YPR'
for i in range(3):  # over each spatial axis:
    fig.axes[0].plot(t, pos[:, i], colours[i], label=dim[i])
    fig.axes[1].plot(t, vel[:, i], colours[i], label=dim[i])
    fig.axes[2].plot(t, attYPR[:, i] / np.pi * 180, colours[i], label=angle[i])  # convert to degrees
    fig.axes[3].plot(t, angVel[:, i], colours[i], label=dim[i])
    
for a in fig.axes[0:4]:
    a.legend()
    
fig.axes[-1].set_xlabel('Time [s]')
fig.axes[0].set_ylabel('Position [m]')
fig.axes[1].set_ylabel('Velocity [m/s]')
fig.axes[2].set_ylabel('Attitude [deg]')
fig.axes[3].set_ylabel('AngVel [rad/s]')

tDiff = []
for k in range(len(t)-1):
    tDiff.append(t[k+1] - t[k])

plt.figure(2)
plt.plot(t[:-1], tDiff, 'o')
plt.show()

