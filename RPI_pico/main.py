##########################################
# William Legrand  & Vlad Dragan
# Gymnase de Nyon
# TM-Informatique Embarquée - 2025
##########################################
#
# main script to control LiDAR scan system:
# LiDAR reading and two servos for horizontal
# and vertical movement, a small LCD screen and an
# UPS used to power the unit
# It starts a simple web server and can return
# a simple svg plot for a 360-degrees horizontal scan.
# It also connects to a TCP server waits for
# scan requests (2D or 3D) and sends data back to the TCP-Server
#

import struct
import network
from display import *
from func_tcp import *
from time import sleep
import socket
from Servo import Servo
from TFLuna import TFLuna
from PowerMan import PowerMan
from machine import Pin, PWM
import WebFunctions
import stepper


#################################
#    PARAMETERS
######### ID ############
myID = 2
# Wi-Fi ##########credentials
ssid = ''
password = ''
####### TCP SERVER#############
server = '192.168.1.159'
# server='10.10.10.1'
sport = 8008
####### LCD#####################
lcdSDA_pin = 0
lcdSCL_pin = 1
####### LiDAR TF-Luna################
LunaSDA_pin = 12
LunaSCL_pin = 13
# UPS 3S with
powerSDA_pin = 2
powerSCL_pin = 3

######## movement  ##############
# horizontal stepper motor
IN1 = 28
IN2 = 27
IN3 = 26
IN4 = 22
# vertical servo
V_servo_pin = 15

########### Servo calibration ###
Th_offset = -10
Th_ori = 90 + Th_offset  # ~ horizontal position for PT arm
###############################
status_text = ['', '', '', '', '']

global lidar

sleep(4)  # needed to run this script in standalone mode !!
print('START ')
# init UPS
pow = PowerMan(powerSDA_pin, powerSCL_pin)
#
# setup the mini display
########## Init OLED DISPLAY #################
oled = setup_display(lcdSCL_pin, lcdSDA_pin)
show_display(oled, status_text, 'START', 0)
show_display(oled, status_text, 'MyID='+str(myID) + " B:" + pow.read_battery_str(), 1)
sleep(2)

########## Init LiDAR #########################
show_display(oled, status_text, 'Init LiDAR sensor', 0)
sleep(2)
lidar = TFLuna(LunaSDA_pin, LunaSCL_pin)
sleep(2)

# Init Wi-Fi Interface
#
show_display(oled, status_text, 'Connecting to the WiFi...', 0)
wlan = network.WLAN(network.STA_IF)
wlan.active(True)
# Connect to your network
wlan.connect(ssid, password)
# Wait for Wi-Fi connection
connection_timeout = 10
while connection_timeout > 0:
    if wlan.status() >= 3:
        break
    connection_timeout -= 1
    sleep(1)

# Check if connection is successful
if wlan.status() != 3:
    show_display(oled, status_text, 'Failed to connect!', 0)
    raise RuntimeError('Failed to establish a network connection')
else:
    network_info = wlan.ifconfig()
    show_display(oled, status_text, ' '+network_info[0], 4)

############## init and test motors ###
show_display(oled, status_text, 'Init V Servo', 0)
v_serv = Servo(V_servo_pin)  # vertical

# Initialize the stepper motor
stepper_motor = stepper.FullStepMotor.frompins(IN1, IN2, IN3, IN4)
sleep(1)
# Set the current position as position 0
stepper_motor.reset()
sleep(1)

# test servos
show_display(oled, status_text, 'Test Servos', 0)

sleep(0.5)
v_serv.move(Th_ori)
sleep(0.5)
v_serv.move(Th_ori + 30)
sleep(0.5)
v_serv.move(Th_ori - 30)
sleep(0.5)
v_serv.move(Th_ori)

sleep(0.5)
stepper_motor.step_degrees(-90)
sleep(0.5)
stepper_motor.step_degrees(90)
sleep(0.5)
stepper_motor.step_until_angle(0)
sleep(0.5)

# test  lidar & simple scan
show_display(oled, status_text, 'Test Serv & Lidar', 0)
stepper_motor.step_until_angle(0)
ph_step = 10
stepper_motor.step_degrees(-30)
for i in range(0, 6):
    sleep(0.2)
    dis = lidar.getData()
    txt = 'Ph='+str(i*4) + ' d='+str(dis) + 'cm'
    show_display(oled, status_text, txt, 2)
    stepper_motor.step_degrees(ph_step)

stepper_motor.step_until_angle(0)
sleep(1)


def update_status(txt, line):
    show_display(oled, status_text, txt, line)


############ Start mini Web server ############
show_display(oled, status_text, 'Starting Web Server', 0)
WebFunctions.init(myID, lidar, stepper_motor, pow, update_status)
sleep(2)
port = 80
wlan.config(pm=0xA11140)  # disable power save on WiFi ??
addr = socket.getaddrinfo('0.0.0.0', port)[0][-1]
s = socket.socket()
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(addr)
# show_display (oled,status_text,'Start Listen',0);
s.listen(5)
s.setblocking(False)
s.setsockopt(socket.SOL_SOCKET, 20, WebFunctions.client_handler)

############
show_display(oled, status_text, 'Web Server ON', 3)
sleep(1)
show_display(oled, status_text, 'Waiting CMDs', 0)
show_display(oled, status_text, 'MyID='+str(myID) +
             ' B:' + pow.read_battery_str(), 1)
#
# start TCP client
############################################
show_display(oled, status_text, 'Start TCP client', 0)
sleep(1)
s_tcp = tcp_client(server, sport)
if (s_tcp == None):
    show_display(oled, status_text, 'Failed TCP connection', 0)
# simple protocol with the server
# send "LiDAR"+myID  string for the Server to accept
# the connection. The server sends back an ID
# for this unit
s_tcp.send("LiDAR"+str(myID))
rdata = s_tcp.recv(64)
print('received id ')
myIDs = struct.unpack('i', rdata)
myID = myIDs[0]
print('MyId', myID)
WebFunctions.set_id(myID)  # set the new ID to the Web server
show_display(oled, status_text, 'MyID='+str(myID) +
             ' B:' + pow.read_battery_str(), 1)

# Loop forever in receiving cmds from the server

while True:
    data_received = s_tcp.recv(256)
    if data_received:
        rec = struct.unpack('iffiffi', data_received)
        cmd = rec[0]
        th1 = rec[1]
        th2 = rec[2]
        Nth = rec[3]
        ph1 = rec[4]
        ph2 = rec[5]
        Nph = rec[6]
        # print('received cmd', cmd)
        show_display(oled, status_text, 'MyID='+str(myID) +
                     ' B:' + pow.read_battery_str(), 1)
        if (cmd == 101):
            v_serv.move(Th_ori)
            scan_ph(cmd, ph1, ph2, Nph, s_tcp, stepper_motor, lidar)
        if (cmd == 102):
            v_serv.move(Th_ori)
            scan_3D(cmd, th1, th2, Nth, Th_offset, ph1, ph2,
                    Nph, s_tcp, stepper_motor, v_serv,  lidar)
            v_serv.move(Th_ori)
        sleep(1)
