from __future__ import division, print_function

import numpy as np
import matplotlib.pyplot as plt
from scipy import signal

# Construct the LTI system, for horizontal direction (x - pitch):
#   states are: pos_x, vel_x, pitch_angle, pitch_rate
#   input is: pitch torque 

Ixx = 16e-6 #CF
g  = 9.81
posCtrl_wn   = 1.0
posCtrl_zeta = 0.7
att_timeConst = 0.4
angVel_timeConst = 0.04

def get_cl_eigvals(par):
    posCtrl_wn = par
    #from symbolic script
    Aol = np.matrix([[0, 1, 0, 0], [0, 0, g, 0], [0, 0, 0, 1], [0, 0, 0, 0]])
    Bol = np.matrix([[0], [0], [0], [1/Ixx]])
    K   = np.matrix([[Ixx*posCtrl_wn**2/(angVel_timeConst*att_timeConst*g), 2*Ixx*posCtrl_wn*posCtrl_zeta/(angVel_timeConst*att_timeConst*g), Ixx/(angVel_timeConst*att_timeConst), Ixx/angVel_timeConst]])
    return np.linalg.eigvals(Aol-Bol.dot(K))

#output is position:
# C = np.matrix([[1,0,0,0]])
# D = np.matrix([[0]])
# 
# sys = signal.lti(Aol, Bol, C, D)

fig = plt.figure()
fig.add_subplot(1, 1, 1)

parMin = 1.0
parMax = 5.0

havePrinted = False

for par in np.linspace(parMin, parMax):
    evals = get_cl_eigvals(par)
    if(np.max(np.real(evals))>0 and not havePrinted):
        havePrinted = True
        print("Unstable at par =", par)
    for e in evals:
        fig.axes[0].plot(np.real(e), np.imag(e), 'k.')

fig.axes[0].plot([0,0], fig.axes[0].get_ylim(), 'r-')
# fig.axes[0].set_ylim([0, fig.axes[0].get_ylim()[1]])

plt.show()


# w, mag, phase = signal.bode(sys)
# 
# fig = plt.figure()
# fig.add_subplot(2, 1, 1)
# fig.add_subplot(2, 1, 2, sharex=fig.axes[0])    
# 
# fig.axes[0].semilogx(w, mag)
# fig.axes[0].semilogx(w, mag*0, 'k--')
# fig.axes[1].semilogx(w, phase)
# fig.axes[1].semilogx(w, phase*0-180, 'k--')

plt.show()

