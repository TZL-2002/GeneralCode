#!/usr/bin/env python

from __future__ import print_function, division
import pygame #for the joystick
import time
import os, subprocess #for running the bridge in the background

import socket 
UDP_IP = "127.0.0.1"
UDP_PORT = 14555

def js_to_radio():
    print('Detected',pygame.joystick.get_count(),'joysticks.')
    joystick = pygame.joystick.Joystick(0)
    print('Name =',joystick.get_name())
    joystick.init()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) # UDP
    while True:
        pygame.event.get()

        v = -joystick.get_axis(1)
        r = -joystick.get_axis(0)

        print("v = {0}".format(v))
        print("r = {0}".format(r))
        print()

        sock.sendto(str(v).encode('UTF-8'), (UDP_IP, UDP_PORT))
        sock.sendto(str(r).encode('UTF-8'), (UDP_IP, UDP_PORT))

        time.sleep(3)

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


