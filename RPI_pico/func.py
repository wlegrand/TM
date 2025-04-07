##########################################
# William Legrand  & Vlad Dragan 
# Gymnase de Nyon
# TM-Informatique Embarquée - 2025
##########################################

#functions  used by OLED Display 
# and for the TCP client 
#
import socket
import random
from struct import pack, unpack
from machine import I2C, Pin, SoftI2C
from time import sleep
from Servo import Servo
import ssd1306

#function the init de mini dispaly 
def setup_display(lcdSCL_pin, lcdSDA_pin):
  i2c = SoftI2C(scl=Pin(lcdSCL_pin), sda=Pin(lcdSDA_pin))
  oled_width = 128
  oled_height = 64
  oled = ssd1306.SSD1306_I2C(oled_width, oled_height, i2c)
  oled.poweron()
  #oled.poweroff()
  sleep(0.5)
  return oled

# function to display the status 
def show_display ( oled, status_text, text, line ):
  print (text)
  hig=[0,18,30,42,54]
  oled.text(status_text[line],0,hig[line],0)
  status_text[line]=text
  oled.text(status_text[line],0,hig[line],1)
  oled.show()
