"""
============
3D animation
============

A simple example of an animated plot... In 3D!
"""
import numpy as np
import matplotlib.pyplot as plt
import mpl_toolkits.mplot3d.axes3d as p3
import matplotlib.animation as animation

# read the data:
fname = '../Logs/Simulation.csv'
data = np.genfromtxt(fname, delimiter=',')

t = data[:, 0]
pos = data[:, 1:4]
vel = data[:, 4:7]
attYPR = data[:, 7:10]
angVel = data[:, 10:13]
motForces = data[:, 13:17]

estPos = data[:, 17:20]
estVel = data[:, 20:23]
estAttYPR = data[:, 23:26]
estAngVel = data[:, 26:29]

cmdPos = data[:, 29:32]


def Gen_CF(first_pos, first_att):
    """
    
    """
    arm_dist = 0.05 # cm in x,y directions
    p1 = first_pos + arm_dist * np.array([ 1.0/2**0.5,   1.0/2**0.5, 0.0])
    p2 = first_pos + arm_dist * np.array([ 1.0/2**0.5,  -1.0/2**0.5, 0.0])
    p3 = first_pos + arm_dist * np.array([-1.0/2**0.5,  -1.0/2**0.5, 0.0])
    p4 = first_pos + arm_dist * np.array([-1.0/2**0.5,   1.0/2**0.5, 0.0])
    
    lineData1x = np.empty([-0.1, 0.1])
    lineData1y = np.empty([-0.1, 0.1])
    lineData[:, 0] = np.random.rand(dims)
    for index in range(1, length):
        # scaling the random numbers by 0.1 so
        # movement is small compared to position.
        # subtraction by 0.5 is to change the range to [-0.5, 0.5]
        # to allow a line to move backwards.
        step = ((np.random.rand(dims) - 0.5) * 0.1)
        lineData[:, index] = lineData[:, index - 1] + step

    return lineData


def update_lines(num, dataLines, lines):
    for line, data in zip(lines, dataLines):
        # NOTE: there is no .set_data() for 3 dim data...
        line.set_data(data[0:2, :num])
        line.set_3d_properties(data[2, :num])
    return lines

# Attaching 3D axis to the figure
fig = plt.figure()
ax = p3.Axes3D(fig)

# Fifty lines of random 3-D lines
data = [Gen_RandLine(25, 3) for index in range(50)]

# Creating fifty line objects.
# NOTE: Can't pass empty arrays into 3d version of plot()
lines = [ax.plot(dat[0, 0:1], dat[1, 0:1], dat[2, 0:1])[0] for dat in data]

# Setting the axes properties
ax.set_xlim3d([0.0, 1.0])
ax.set_xlabel('X')

ax.set_ylim3d([0.0, 1.0])
ax.set_ylabel('Y')

ax.set_zlim3d([0.0, 1.0])
ax.set_zlabel('Z')

ax.set_title('3D Test')

# Creating the Animation object
line_ani = animation.FuncAnimation(fig, update_lines, 25, fargs=(data, lines),
                                   interval=50, blit=False)

plt.show()