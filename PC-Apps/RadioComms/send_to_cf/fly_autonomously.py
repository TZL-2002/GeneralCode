#!/usr/bin/env python

from __future__ import print_function, division
import pygame #for the joystick
import time
import os, subprocess #for running the bridge in the background

import numpy as np # for round

import socket 
UDP_IP = "127.0.0.1"
UDP_PORT = 14555

UPDATE_FREQUENCY_HZ = 50 #HZ

#TODO FIXME: we're hard-coding target ID, and type here.
TARGET_ID = 1
MSG_TYPE_REMOTE_CTRL_ATT  = 3  # should correspond to joystick type in RadioTypes.hpp

RADIO_SCALE = 5  #should match what's in quadcopter logic.


def encode_pos_to_char(val):
    '''Returns a value between 0 and 255, mapping
       input values betweeen -1.0 and 1.0
       '''
    out = np.int(np.round(128+128*val/RADIO_SCALE))
    if out < 0:
        out = 0
    if out > 255:
        out = 255
    return chr(out)
    

def send_des_pos_over_radio(posDes_x, posDes_y, posDes_z):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) # UDP
    while True:
        pygame.event.get()

        flags = 0

        packet = ''
        packet += chr(MSG_TYPE_REMOTE_CTRL_ATT)
        packet += chr(TARGET_ID)
        packet += chr(flags)
        packet += encode_pos_to_char(posDes_x) + encode_pos_to_char(posDes_x) + encode_pos_to_char(posDes_z) + encode_pos_to_char(0)

        # print('Packet = <'+packet+'>')
        sock.sendto(packet, (UDP_IP, UDP_PORT))
#         sock.sendto(str(r).encode('UTF-8'), (UDP_IP, UDP_PORT))
        time.sleep(1.0/UPDATE_FREQUENCY_HZ)

import sys

if __name__ == '__main__':
    pwd = os.getcwd()
    cfbridge_dir = pwd + "/cfbridge"
    if not os.path.isdir(cfbridge_dir):
        print("Error: Can't find cfbridge")
        exit(1)

    try:
        # Start cfbridge running
        os.chdir(cfbridge_dir)
        cmd = ["./build/bridge"]
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, shell=True)

        # Start joystick to radio
        os.chdir(pwd)
        pygame.init()

        if len(sys.argv) < 4:
            print('INsufficient argument count. Must provide desired x, y, z position')

        desPosx = np.float(sys.argv[1])
        desPosy = np.float(sys.argv[2])
        desPosz = np.float(sys.argv[3])
        print('Setting desired position to <{},{},{}>m'.format(desPosx,desPosy,desPosz))
        send_des_pos_over_radio(desPosx,desPosy,desPosz)

    except KeyboardInterrupt:
        p.kill()
        pygame.quit()


