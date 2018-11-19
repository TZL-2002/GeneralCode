from __future__ import print_function, division
import struct
import numpy as np

print('Opening file')
fileName = "flightrecorder.log"

# params from cpp:
typeID_quad = 0x00  # always present
quad = {}
quad['t'] = []
quad['accelerometer'] = []
quad['rateGyro'] = []
quad['imuTemp'] = []
quad['baroPress'] = []
quad['battV'] = []
quad['battA'] = []
quad['logicState'] = []
quad['estPos'] = []
quad['estVel'] = []
quad['estAtt'] = []
quad['cmdMotSpeeds'] = []
quad['telDebug'] = []

typeID_radioCmd = 0x01
radioCmd = {}
radioCmd['t'] = []
radioCmd['type'] = []
radioCmd['floats'] = []

typeID_uwbRequest = 0x02
uwbRequest = {}
uwbRequest['t'] = []
uwbRequest['id'] = []

typeID_uwbResponse = 0x04
uwbResponse = {}
uwbResponse['id'] = []
uwbResponse['range'] = []

with open(fileName, mode='rb') as file:  # b is important -> binary
    vehId = struct.unpack('i', file.read(4))[0]
    print('Vehicle ID =', vehId)
    
    test_uint64 = struct.unpack('Q', file.read(8))[0]
    test_float32 = struct.unpack('f', file.read(4))[0]
    
    target_uint64 = 3141592653589793238
    if not test_uint64 == target_uint64:
        print('Test uint64_t failed. Equals', test_uint64, 'instead of', target_uint64)
        
    if np.abs(test_float32 - np.pi) > 1e-6:
        print('Test float failed. Equals', test_float32, 'instead of', np.pi)
 
    while True:
        try:
            # get format strings here: https://docs.python.org/3/library/struct.html#format-characters

            [packetsPresent] = struct.unpack('B', file.read(1))
            # always read the quad logic log:
            quad['t'].append(struct.unpack('I', file.read(4))[0] / 1e3)
            quad['accelerometer'].append(struct.unpack('fff', file.read(3 * 4)))
            quad['rateGyro'].append(struct.unpack('fff', file.read(3 * 4)))
            quad['imuTemp'].append(struct.unpack('f', file.read(4)))
            quad['baroPress'].append(struct.unpack('f', file.read(4)))
            quad['battV'].append(struct.unpack('f', file.read(4)))
            quad['battA'].append(struct.unpack('f', file.read(4)))
            quad['logicState'].append(struct.unpack('B', file.read(1)))
            quad['estPos'].append(struct.unpack('fff', file.read(3 * 4)))
            quad['estVel'].append(struct.unpack('fff', file.read(3 * 4)))
            quad['estAtt'].append(struct.unpack('fff', file.read(3 * 4)))
            quad['cmdMotSpeeds'].append(struct.unpack(4 * 'f', file.read(4 * 4)))
            quad['telDebug'].append(struct.unpack(6 * 'f', file.read(6 * 4)))

            if packetsPresent & typeID_radioCmd:
                radioCmd['t'] = quad['t']
                radioCmd['type'].append(struct.unpack('B', file.read(1)))
                radioCmd['floats'].append(struct.unpack(10 * 'f', file.read(10 * 4)))
            
            if packetsPresent & typeID_uwbRequest:
                uwbRequest['t'] = quad['t']
                uwbRequest['id'].append(struct.unpack('B', file.read(1)))
            
            if packetsPresent & typeID_uwbResponse:
                uwbResponse['t'] = quad['t']
                uwbResponse['id'].append(struct.unpack('B', file.read(1)))
                uwbResponse['range'].append(struct.unpack('f', file.read(4)))

        except :  # whatever reader errors you care about   
            break;

    # convert to convenient np arrays:
    for k in quad.keys():
        quad[k] = np.array(quad[k])

    import pickle
    outFile = 'flightrecorder_log_' + str(vehId).zfill(3) + '.pickle'
    print('Saving to file: <' + outFile + '>')
    pickleFile = open(outFile, 'wb')
    pickle.dump([vehId, quad, radioCmd, uwbRequest, uwbResponse], pickleFile)
    pickleFile.close()

    print('Complete.')
    
