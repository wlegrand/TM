##########################################
# William Legrand  & Vlad Dragan 
# Gymnase de Nyon
# TM-Informatique Embarquée - 2025
##########################################


# main script to control LiNAR scan :
# LiDAR reading and two servos for horizonal 
# and vertical movment.
# It starts a simple web server and can return 
# a simple svg plot for a fuul horizonal scan.
# It also conneects to a TCP server waits for 
# scan requests and sends data back to a TCPserver 
#

import struct
import network
from func import *
from time import sleep
import socket
from Servo import Servo
from TFLuna import TFLuna
from machine import Pin, PWM
import utime
from machine import Pin
import ssd1306
import WebFunctions

#################################
#    PARAMTERS
##### Wi-Fi ##########credentials
ssid = ''
password = ''
#######LCD#####################
lcdSDA_pin =0
lcdSCL_pin =1
#######TF-Luna################
LunaSDA_pin = 12
LunaSCL_pin = 13 
########servos ##############
O_servo_pin =14
V_servo_pin =15
#######TCP SERVER#############
server='192.168.1.159'
port=8008
###########Servo calibration ###
Ph_ori =85 #  ~ horizontal pozition for PT arm
###############################
myIDs = 1

status_text=['','','','','']

global lidar

# setup the mini display

sleep(4)    ## needed to run standalone !!
print('START ')

########## Init OLED DISPLAY #################
oled = setup_display(lcdSCL_pin, lcdSDA_pin )
show_display (oled,status_text,'START',0);
show_display (oled,status_text,'MyID='+str(myIDs),1);
sleep(1)

########## Init LiDAR #########################
show_display (oled,status_text,'Init LiDAR sensor',0);
#sleep(4)
lidar = TFLuna (LunaSDA_pin,LunaSCL_pin)
sleep(1)

########## Init Wi-Fi Interface
#
show_display (oled,status_text,'Connecting to the WiFi...',0);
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
    show_display (oled,status_text,'Failed to connect!',0);
    raise RuntimeError('Failed to establish a network connection')
else:
    network_info = wlan.ifconfig()
    show_display (oled,status_text,' '+network_info[0],4);
    
#######################################

############## init and test servos ###
show_display (oled,status_text,'Init Servos',0);
o_serv = Servo(O_servo_pin)  # horizontal 
v_serv = Servo(V_servo_pin)  #verical 
sleep(1)

show_display (oled,status_text,'Test Servos',0);
v_serv.move(90)
sleep(0.5)
o_serv.move(90)
sleep(0.5)
v_serv.move(45)
sleep(0.5)
v_serv.move(135)
sleep(0.5)
v_serv.move(90)

#############test servo_o & lidar
show_display (oled,status_text,'Test Serv & Lidar',0);
for i in range(0, 46):
    sleep(0.2)
    dis =lidar.getData();
    txt = 'Ph='+str(i*4)+ ' d='+str( dis) +'cm'
    show_display (oled,status_text,txt,2);
    o_serv.move (i*4)

def update_status( txt, line):
    show_display (oled,status_text,txt,line)

show_display (oled,status_text,'Lidar & Servo OK',2);
###########################################
############ Start web server ############

show_display (oled,status_text,'Starting Web Server',0);
WebFunctions.init(lidar, o_serv, update_status)


sleep(2) 
##########
port =80
wlan.config(pm=0xA11140)  ## disable power save on WiFi ??
addr = socket.getaddrinfo('0.0.0.0', port)[0][-1]
show_display (oled,status_text,'Set add',0);
s = socket.socket()
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
show_display (oled,status_text,'Bind sock',0);
s.bind(addr)
show_display (oled,status_text,'Start Listen',0);
s.listen(5)
#srv.setblocking(False)
s.setsockopt(socket.SOL_SOCKET, 20, WebFunctions.client_handler)

############

show_display (oled,status_text,'Web Server ON',3);



################ Wait for ever ....###########
show_display (oled,status_text,'Waiting CMDs',0)
while True:
    sleep(1)
