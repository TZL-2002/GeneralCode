from __future__ import print_function, division
import struct
import numpy as np

print('Opening file')
fileName = "flightrecorder.log"

# params from cpp:
typeID_imu = 1

imu = {}
imu['t'] = []
imu['accelerometer'] = []
imu['rateGyro'] = []

with open(fileName, mode='rb') as file:  # b is important -> binary
    vehId = struct.unpack('i', file.read(4))[0]
    print('Vehicle ID =', vehId)
    
    test_uint64 = struct.unpack('Q', file.read(8))[0]
    test_float32 = struct.unpack('f', file.read(4))[0]
    
    target_uint64 = 3141592653589793238
    if not test_uint64 == target_uint64:
        print('Test uint64_t failed. Equals',test_uint64,'instead of',target_uint64)
        
    if np.abs(test_float32-np.pi) > 1e-6:
        print('Test float failed. Equals',test_float32,'instead of',np.pi)
        
 
    while True:
        try:
            # get format strings here: https://docs.python.org/3/library/struct.html#format-characters

            [type, nPackets] = struct.unpack('BB', file.read(2))
            if(type == typeID_imu):
                for p in range(nPackets):
                    imuDat = struct.unpack('Qffffff', file.read(8 + 6 * 4))
                    imu['t'].append(imuDat[0] / 1e6)
                    imu['accelerometer'].append(np.array(imuDat[1:4]))
                    imu['rateGyro'].append(imuDat[4:7])
            else:
                print('Unknown type: ', type)
                

        except :  # whatever reader errors you care about   
            break;


    #convert to convenient np arrays:
    for k in imu.keys():
        imu[k] = np.array(imu[k])

    import pickle
    outFile = 'flightrecorder_log_'+str(vehId).zfill(3)+'.pickle'
    print('Saving to file: <'+outFile+'>')
    pickleFile = open(outFile, 'wb')
    pickle.dump([vehId, imu], pickleFile)
    pickleFile.close()

    print('Complete.')


print(imu['t'])
print(imu['accelerometer'])
print(imu['t'].shape)
    
