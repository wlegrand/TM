##########################################
# William Legrand  & Vlad Dragan
# Gymnase de Nyon
# TM-Informatique Embarquée - 2025
##########################################

# Functions for the TCP client communication and scan control (2d and 3d)
#
import socket
from struct import pack, unpack
from machine import I2C, Pin, SoftI2C
from time import sleep
from Servo import Servo


#  starts the TCP client
#
def tcp_client(address, port):
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.connect((address, port))
        return s
    except Exception as e:
        return None


# function to perform a LiDAR 2D scan
# from Ph1 to Ph2 in Nph steps and send
# the results to the TCP server
def scan_ph(cmd, Ph1, Ph2, Nph, s, stepper, lidar):

    stepper.step_until_angle(0)
    stepper.step_degrees(Ph1)
    # calculate no of stepper steps for each measurement
    r_step = (int)(0.5 + 2048 * (Ph2-Ph1)/(360*Nph))
    aps = r_step * 360/2048  #

    phr = Ph1
    for i in range(0, Nph):
        stepper.step(r_step)
        phr = phr + aps
        sleep(0.01)
        dis = lidar.getData()
        dpacked = pack('ifff', cmd, phr, 90, dis)
        s.send(dpacked)
    stepper.step(-r_step*Nph/2)
    stepper.step_until_angle(0)

# 3D scan
def scan_3D(cmd, Th1, Th2, Nth, Th_offset, Ph1, Ph2, Nph, s, stepper, servv, lidar):

    th_step = (Th2-Th1)/(Nth-1)
    r_step = (int)(0.5 + 2048 * (Ph2-Ph1)/(360*Nph))
    aps = r_step * 360/2048
    stepper.step_until_angle(0)
    for j in range(0, Nth):
        va = Th1 + th_step * j
        va1 = va + Th_offset
        servv.move(va1)
        stepper.step_degrees(Ph1)
        sleep(0.2)
        phr = Ph1
        for i in range(0, Nph):
            stepper.step(r_step)
            phr = phr + aps
            sleep(0.01)
            dis = lidar.getData()
            dpacked = pack('ifff', cmd, phr, va, dis)  # encode the TCP message
            s.send(dpacked)  # sends the message
        stepper.step(-r_step*Nph/2)
        stepper.step_until_angle(0)

    stepper.step_until_angle(0)
