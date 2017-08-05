from __future__ import print_function, division

import sys
import matplotlib.pyplot as plt
from convertToPickle import getData, removeInvalids

from py3dmath import Rotation
import numpy as np

time,df,fname = getData(sys.argv)
print('Plotting')

figAtt = plt.figure()
figAtt.suptitle(fname)
figAtt.add_subplot(3, 1, 1)
for j in range(3):
    if j==0:
        figAtt.add_subplot(3, 1, j+1)    
    else:
        figAtt.add_subplot(3, 1, j+1, sharex=figAtt.axes[0])    

tatts, atts_q0 = removeInvalids(time, df['mocap_output__attq0'].values)
tatts, atts_q1 = removeInvalids(time, df['mocap_output__attq1'].values)
tatts, atts_q2 = removeInvalids(time, df['mocap_output__attq2'].values)
tatts, atts_q3 = removeInvalids(time, df['mocap_output__attq3'].values)

nPoints = tatts.shape[0]
angVelMocap = np.zeros([nPoints,3])
print('Computing rates from mocap:')
for i in range(2,nPoints):
    a0 = Rotation(atts_q0[i-1], atts_q1[i-1], atts_q2[i-1], atts_q3[i-1]) 
    a1 = Rotation(atts_q0[i], atts_q1[i], atts_q2[i], atts_q3[i]) 
    t1 = tatts[i]
    t0 = tatts[i-1]

    angVelMocap[i,:] = ((a0.inverse()*a1).to_rotation_vector()/(t1-t0)).to_list()
    #angVelMocap[i,:] = ((a1*a0.inverse()).to_rotation_vector()/(t1-t0)).to_list() #should be wrong
    

dt = tatts[1:]-tatts[:-1]
print(np.median(dt), np.mean(dt), np.min(dt), np.max(dt))

print('Plotting')
#plot ang velocity
for j in range(3):
    axNo = j
    figAtt.axes[axNo].plot(*removeInvalids(time, df['estimator__angvel'+'xyz'[j]].values),color='b', label='est')
    figAtt.axes[axNo].plot(*removeInvalids(time, df['telemetry__rateGyro'+'012'[j]].values),color='g', label='gyro')
    figAtt.axes[axNo].plot(*removeInvalids(time, df['radio_command__debugvals'+'123'[j]].values),color='r', label='cmd')
    figAtt.axes[axNo].plot(tatts, angVelMocap[:,j], color='c', label='mocapDerivative')
    figAtt.axes[axNo].set_ylabel('AngVel_'+'xyz'[j])

figAtt.axes[0].legend()

plt.show()

