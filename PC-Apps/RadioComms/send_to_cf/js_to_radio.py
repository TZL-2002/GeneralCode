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

#JS axis definitions:
JS_AX_THRUST = 1
JS_AX_YAW    = 0
JS_AX_PITCH  = 4
JS_AX_ROLL   = 3

JS_AX_THRUST_SIGN = -1
JS_AX_YAW_SIGN    =  1
JS_AX_PITCH_SIGN  = -1
JS_AX_ROLL_SIGN   =  1


#TODO FIXME: we're hard-coding target ID, and type here.
TARGET_ID = 1
MSG_TYPE_REMOTE_CTRL_ATT  = 2  # should correspond to joystick type in RadioTypes.hpp

def encode_js_to_char(val):
    '''Returns a value between 0 and 255, mapping
       input values betweeen -1.0 and 1.0
       '''
    out = np.int(np.round(128+128*val))
    if out < 0:
        out = 0
    if out > 255:
        out = 255
    return chr(out)
    


def js_to_radio():
    print('Detected',pygame.joystick.get_count(),'joysticks.')
    joystick = pygame.joystick.Joystick(0)
    print('Name =',joystick.get_name())
    joystick.init()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) # UDP
    while True:
        pygame.event.get()

        t = JS_AX_THRUST_SIGN*joystick.get_axis(JS_AX_THRUST)
        y = JS_AX_YAW_SIGN*joystick.get_axis(JS_AX_YAW)
        p = JS_AX_PITCH_SIGN*joystick.get_axis(JS_AX_PITCH)
        r = JS_AX_ROLL_SIGN*joystick.get_axis(JS_AX_ROLL)
        
        print("t = {0}".format(t))
        print("y = {0}".format(y))
        print("p = {0}".format(p))
        print("r = {0}".format(r))
        
        flags = 0

        packet = ''
        packet += chr(MSG_TYPE_REMOTE_CTRL_ATT)
        packet += chr(TARGET_ID)
        packet += chr(flags)
        packet += encode_js_to_char(t) + encode_js_to_char(y) + encode_js_to_char(p) + encode_js_to_char(r)

        print('Packet = <'+packet+'>')
        sock.sendto(packet.encode('UTF-8'), (UDP_IP, UDP_PORT))
#         sock.sendto(str(r).encode('UTF-8'), (UDP_IP, UDP_PORT))
        time.sleep(1.0/UPDATE_FREQUENCY_HZ)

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
        pygame.joystick.init()
        js_to_radio()

    except KeyboardInterrupt:
        p.kill()
        pygame.quit()


