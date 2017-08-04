from __future__ import print_function, division

import sys, os
import pickle
import matplotlib.pyplot as plt

#################################################################
if len(sys.argv) < 2:
    print('Must provide filename')
    sys.exit()

if len(sys.argv) < 2:
    print('Must provide filename')
    sys.exit()


fname = sys.argv[1]
if fname[-4:]=='.bag':
    fname0 = fname[:-4]+'.pickle'
if not fname[-7:]=='.pickle':
    fname0 = fname+'.pickle'
else:
    fname0 = fname

print('Opening ', fname0)

pickleFile = open(fname0, 'rb')
[time,df] = pickle.load(pickleFile)
pickleFile.close()
#################################################################
print('keys are:')

for k in df.keys():
    print(k)
