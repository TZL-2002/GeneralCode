# read the simulation log, and make a couple of plots
import sys
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.pyplot import axis

sys.dont_write_bytecode = True
# read the data:
fname = '../Logs/topic_telemetry.csv'
data = np.genfromtxt(fname, delimiter=',')

timestp = data[1:, 5]
accelerometer = data[1:, 11:14]
rateGyro = data[1:, 14:17]
pos = data[1:, 17:20]
attitude = data[1:, 20:23]
velocity = data[1:, 23:26]
attYPR = data[1:, 26:29]

# t = np.array([0.0])
# for tmst, k in zip(timestp[2:], range(len(timestp)-2)):
#     t = np.append(t, (tmst - t[k])*10e9)
t = range(len(timestp))
# plot the data:
fig = plt.figure()
n = 4  # num sub-plots
fig.add_subplot(n, 1, 1)
for i in range(2, n + 1):
    fig.add_subplot(n, 1, i, sharex=fig.axes[0])    

colours = 'rgb'
dim = 'xyz'
angle = 'YPR'
for i in range(3):  # over each spatial axis:
    fig.axes[0].plot(t, accelerometer[:, i], colours[i], label=dim[i])
    fig.axes[1].plot(t, rateGyro[:, i], colours[i], label=dim[i])
    fig.axes[2].plot(t, attYPR[:, i] / np.pi * 180, colours[i], label=angle[i])  # convert to degrees
    fig.axes[3].plot(t, attitude[:, i] / np.pi * 180, colours[i], label=angle[i])  # convert to degrees

for a in fig.axes[0:n]:
    a.legend()
    
fig.axes[-1].set_xlabel('Time [s]')
fig.axes[0].set_ylabel('accelerometer [m/s^2]')
fig.axes[1].set_ylabel('rateGyro [rad/s]')
fig.axes[2].set_ylabel('AttitudeYPR [deg]')
fig.axes[3].set_ylabel('Attitude [deg]')

plt.show()
