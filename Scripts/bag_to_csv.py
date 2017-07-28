'''
This script saves each topic in a bagfile as a csv.
'''
import rosbag, sys, csv
import time
import string
import os #for file management make directory
import shutil #for file management, copy file
#from setuptools.command.easy_install import sys_executable
#from hgext.mq import clone

#verify correct input arguments: 1 or 2
if (len(sys.argv) > 2):
    print "invalid number of arguments:   " + str(len(sys.argv))
    print "should be 2: 'bag2csv.py' and 'bagName'"
    print "or just 1  : 'bag2csv.py'"
    sys.exit(1)
elif (len(sys.argv) == 2):
    listOfBagFiles = [sys.argv[1]]
    numberOfFiles = "1"
    print "reading only 1 bagfile: " + str(listOfBagFiles[0])
else:
    print "bad argument(s): " + str(sys.argv)    #shouldnt really come up
    sys.exit(1)

count = 0
for bagFile in listOfBagFiles:
    count += 1
    print "reading file " + str(count) + " of  " + numberOfFiles + ": " + bagFile
    #access bag
    bag = rosbag.Bag(bagFile)
    bagContents = bag.read_messages()
    bagName = bag.filename
    dirname = bag.filename
    idx = [i for i, letter in enumerate(dirname) if letter == '/']
    bagName = dirname[idx[-1]+1:]
    folder = "../Logs" + "/" + bagName[:-4] 
    print(folder)
    try:    #else already exists
        os.makedirs(folder)
    except:
        pass

    #get list of topics from the bag
    listOfTopics = []
    for topic, msg, t in bagContents:
        if topic not in listOfTopics:
            listOfTopics.append(topic)


    for topicName in listOfTopics:
        #Create a new CSV file for each topic
        print("###################")
        print(topicName)
        print("###################")
        filename = folder + '/' + string.replace(topicName, '/', 'topic_') + '.csv'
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
                    colNum = 0
                    print headers[0], ", column=", colNum
                    for pair in instantaneousListOfData:
                        if len(pair) > 1:
                            if not pair[1].find('['):
                                arrmsg = string.split(pair[1], ',')
                                msgNum = len(arrmsg)
                                for i in range(len(arrmsg)):
                                    colNum += 1
                                    print pair[0]+str(i), ", column=", colNum
                                    h = pair[0]+str(i)
                                    headers.append(h)
                            else:
                                colNum += 1
                                print pair[0], ", column=", colNum
                                headers.append(pair[0])
                            
                    filewriter.writerow(headers)
                    firstIteration = False
                # write the value from each pair to the file
                values = [str(t)]    #first column will have rosbag timestamp
                for pair in instantaneousListOfData:
                    if len(pair) > 1:
                        if not pair[1].find('['):
                            arrmsg = string.split(pair[1], ',')
                            for val in arrmsg:
                                values.append(string.strip(val, '[]'))
                        else:
                            values.append(pair[1])
                        
                filewriter.writerow(values)
    bag.close()
print "Done reading all " + numberOfFiles + " bag files."