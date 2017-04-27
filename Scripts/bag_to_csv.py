'''
This script saves each topic in a telemetry bagfile(with specific message type) as a csv.
'''
import rosbag, sys, csv
import time
import string

sys.dont_write_bytecode = True

#bagFile = sys.argv[1]
bagFile = '../Logs/2017-04-26-18-59-27.bag'

numberOfFiles = "1"
print "reading only 1 bagfile: " + str(bagFile)

print "reading file " +  "numberOfFiles:"  + bagFile
#access bag
bag = rosbag.Bag(bagFile)
bagContents = bag.read_messages()

#get list of topics from the bag
listOfTopics = []
for topic, msg, t in bagContents:
    if topic not in listOfTopics:
        listOfTopics.append(topic)


for topicName in listOfTopics:
    #Create a new CSV file for each topic
    filename = '../Logs/' + string.replace(topicName, '/', 'topic_') + '.csv'
    with open(filename, 'w+') as csvfile:
        filewriter = csv.writer(csvfile, delimiter = ',')
        firstIteration = True    #allows header row
        for subtopic, msg, t in bag.read_messages(topicName):    # for each instant in time that has data for topicName
            #parse data from this instant, which is of the form of multiple lines of "Name: value\n"
            #    - put it in the form of a list of 2-element lists
            msgString = str(msg)
            msgList = string.split(msgString, '\n')
            instantaneousListOfData = []
            for nameValuePair in msgList:
                splitPair = string.split(nameValuePair, ':')
                for i in range(len(splitPair)):    #should be 0 to 1
                    splitPair[i] = string.strip(splitPair[i])
                instantaneousListOfData.append(splitPair)
            #write the first row from the first element of each pair
            if firstIteration:    # header
                headers = ["rosbagTimestamp"]    #first column header
                for pair in instantaneousListOfData:
                    if subtopic == "/telemetry":
                        if pair[0] == "accelerometer":
                            headers.append("acc0")
                            headers.append("acc1")
                            headers.append("acc2")
                        elif pair[0] == "rateGyro":
                            headers.append("rgyro0")
                            headers.append("rgyro1")
                            headers.append("rgyro2")
                        elif pair[0] == "position":
                            headers.append("pos0")
                            headers.append("pos1")
                            headers.append("pos2")
                        elif pair[0] == "attitude":
                            headers.append("att0")
                            headers.append("att1")
                            headers.append("att2")
                        elif pair[0] == "velocity":
                            headers.append("vel0")
                            headers.append("vel1")
                            headers.append("vel2")
                        elif pair[0] == "attitudeYPR":
                            headers.append("ypr0")
                            headers.append("ypr1")
                            headers.append("ypr2")     
                        else:
                            headers.append(pair[0])
                    elif subtopic == "/mocap_output":
                        headers.append(pair[0])
                    elif subtopic == "/estimator":
                        headers.append(pair[0])
                    else:
                        headers.append(pair[0])
                filewriter.writerow(headers)
                firstIteration = False
            # write the value from each pair to the file
            values = [str(t)]    #first column will have rosbag timestamp
            for pair in instantaneousListOfData:
                if len(pair) > 1:
                    if subtopic == "/telemetry":
                        if pair[0] == "accelerometer" or "rateGyro" or "position" or "attitude" or "velocity" or "attitudeYPR":
                            vecstr = string.split(pair[1], ',')
                            for vs in vecstr:
                                vs = string.strip(vs, '[]')
                                values.append(vs)
                        else:
                            values.append(pair[1])
                    elif subtopic == "/mocap_output":
                        values.append(pair[1])
                    elif subtopic == "/estimator":
                        values.append(pair[1])
                    else:
                        headers.append(pair[1])
            filewriter.writerow(values)
bag.close()
print "Done reading all " + numberOfFiles + " bag files."