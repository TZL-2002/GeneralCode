from __future__ import print_function, division

import sys, os
import pickle

def getData(argv):
    if len(argv) < 2:
        print('Must provide filename')
        return None

    fname = argv[1]
    if fname[-1] == '.':
        fname = fname[:-1]

    if fname[-4:]=='.bag':
        fname0 = fname[:-4]+'.pickle'
    elif not fname[-7:]=='.pickle':
        fname0 = fname+'.pickle'
    else:
        fname0 = fname

    print('Opening ', fname0)
    if not os.path.isfile(fname0):
        print('No such file <'+fname0+'>')
        print(' -> create the pickle first!')
        return None


    pickleFile = open(fname0, 'rb')
    [time,df] = pickle.load(pickleFile)
    pickleFile.close()
    return time, df, fname


def removeInvalids(xVec, yVec):
    import numpy as np
    index = np.isnan(yVec)
    return xVec[~index], yVec[~index]


#if run from the interpreter, convert bag to pickle
if __name__ == '__main__':
    import rosbag_pandas, pandas
    if len(sys.argv) < 2:
        print('Must provide filename')

    else:
        for fname in sys.argv[1:]:
            if fname[-4:]=='.bag':
                fname0 = fname[:-4]
            else:
                fname0 = fname

            #find pickle file
            if not os.path.isfile(fname0+'.pickle'):
                if not os.path.isfile(fname):
                    print('File not found: <'+fname+'>')
                    fname += '.bag'
                    if not os.path.isfile(fname):
                        print('File not found: <'+fname+'>')
                        continue


                print('Converting <'+fname+'>')

                df = rosbag_pandas.bag_to_dataframe(fname)

                #extract time in seconds
                time_ms = df.index.view('int64')//pandas.Timedelta(1, unit='ms')
                time_ms -= time_ms[0]
                time = time_ms*1e-3

                pickleFile = open(fname0+'.pickle', 'wb')
                pickle.dump([time,df], pickleFile)
                pickleFile.close()
            else:
                print('Pickle file already exists: ',fname0+'.pickle')


        print('Done.')


