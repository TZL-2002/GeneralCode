import sys
import numpy as np
import string
import matplotlib.pyplot as plt
from matplotlib.pyplot import axis
sys.dont_write_bytecode = True
# this saves the topic in the bagfile into a csv file in Logs folder named topic_telemetry.csv 
import bag_to_csv

# read the topic telemetry log, and make a couple of plots
# read the data:
fnamelist = ['../Logs/topic_telemetry.csv', '../Logs/topic_estimator.csv', '../Logs/topic_mocap_output.csv',] 
# for simulator
#'../Logs/topic_simulator_truth.csv'
for fname in fnamelist:
    # t = np.array([0.0])
    # for tmst, k in zip(timestp[2:], range(len(timestp)-2)):
    #     t = np.append(t, (tmst - t[k])*10e9)
    # plot the data:
    fig = plt.figure()
    colours = 'rgb'
    dim = 'xyz'
    angle = 'YPR'
    
    data = np.genfromtxt(fname, delimiter=',')
    if string.replace(fname, '../Logs/topic_', '') == 'telemetry.csv':
        timestp = data[1:, 5]
        accelerometer = data[1:, 11:14]
        rateGyro = data[1:, 14:17]
        pos = data[1:, 17:20]
        attitude = data[1:, 20:23]
        velocity = data[1:, 23:26]
        attYPR = data[1:, 26:29]
        
        t = range(len(timestp))
        n = 3  # num sub-plots
        fig.add_subplot(n, 1, 1)
        plt.title('Telemetry')
        for i in range(2, n + 1):
            fig.add_subplot(n, 1, i, sharex=fig.axes[0])
        for i in range(3):  # over each spatial axis:
            fig.axes[0].plot(t, accelerometer[:, i], colours[i], label=dim[i])
            fig.axes[1].plot(t, rateGyro[:, i], colours[i], label=dim[i])
            fig.axes[2].plot(t, attYPR[:, i] / np.pi * 180, colours[i], label=angle[i])  # convert to degrees
    
        for a in fig.axes[0:n]:
            a.legend(loc='best')
        
        fig.axes[-1].set_xlabel('Time [s]')
        fig.axes[0].set_ylabel('accelerometer [m/s^2]')
        fig.axes[1].set_ylabel('rateGyro [rad/s]')
        fig.axes[2].set_ylabel('AttitudeYPR [deg]')
    
    elif string.replace(fname, '../Logs/topic_', '') == 'estimator.csv':
        timestp = data[1:, 5]
        pos = data[1:, 8:11]
        velocity = data[1:, 11:14]
        attYPR = data[1:, 14:17]
        attQuat = data[1:, 17:21]
        angvel = data[1:, 21:24]
        
        t = range(len(timestp))
        n = 3  # num sub-plots
        fig.add_subplot(n, 1, 1)
        plt.title('Estimator')
        for i in range(2, n + 1):
            fig.add_subplot(n, 1, i, sharex=fig.axes[0])
        for i in range(3):  # over each spatial axis:
            fig.axes[0].plot(t, pos[:, i], colours[i], label=dim[i])
            fig.axes[1].plot(t, velocity[:, i], colours[i], label=dim[i])
            fig.axes[2].plot(t, attYPR[:, i] / np.pi * 180, colours[i], label=angle[i])  # convert to degrees
    
        for a in fig.axes[0:n]:
            a.legend(loc='best')
        
        fig.axes[-1].set_xlabel('Time [s]')
        fig.axes[0].set_ylabel('position [m]')
        fig.axes[1].set_ylabel('velocity [m/s]')
        fig.axes[2].set_ylabel('AttitudeYPR [deg]')
        
    elif string.replace(fname, '../Logs/topic_', '') == 'mocap_output.csv':
        timestp = data[1:, 5]
        pos = data[1:, 8:11]
        attYPR = data[1:, 11:14]
        attQuat = data[1:, 11:15]
        
        t = range(len(timestp))
        n = 2  # num sub-plots
        fig.add_subplot(n, 1, 1)
        plt.title('Mocap outputs')
        for i in range(2, n + 1):
            fig.add_subplot(n, 1, i, sharex=fig.axes[0])
        for i in range(3):  # over each spatial axis:
            fig.axes[0].plot(t, pos[:, i], colours[i], label=dim[i])
            fig.axes[1].plot(t, attYPR[:, i] / np.pi * 180, colours[i], label=angle[i])  # convert to degrees
    
        for a in fig.axes[0:n]:
            a.legend(loc='best')
        
        fig.axes[-1].set_xlabel('Time [s]')
        fig.axes[0].set_ylabel('position [m]')
        fig.axes[1].set_ylabel('AttitudeYPR [deg]')
        
    elif string.replace(fname, '../Logs/topic_', '') == 'simulator_truth.csv':
        timestp = data[1:, 5]
        pos = data[1:, 8:11]
        velocity = data[1:, 11:14]
        attYPR = data[1:, 14:17]
        attQuat = data[1:, 17:21]
        angvel = data[1:, 21:24]
        
        t = range(len(timestp))
        n = 3  # num sub-plots
        fig.add_subplot(n, 1, 1)
        plt.title('simulator truth')
        for i in range(2, n + 1):
            fig.add_subplot(n, 1, i, sharex=fig.axes[0])
        for i in range(3):  # over each spatial axis:
            fig.axes[0].plot(t, pos[:, i], colours[i], label=dim[i])
            fig.axes[1].plot(t, velocity[:, i], colours[i], label=dim[i])
            fig.axes[2].plot(t, attYPR[:, i] / np.pi * 180, colours[i], label=angle[i])  # convert to degrees
    
        for a in fig.axes[0:n]:
            a.legend(loc='best')
        
        fig.axes[-1].set_xlabel('Time [s]')
        fig.axes[0].set_ylabel('position [m]')
        fig.axes[1].set_ylabel('velocity [m/s]')
        fig.axes[2].set_ylabel('AttitudeYPR [deg]')
        
plt.show()
