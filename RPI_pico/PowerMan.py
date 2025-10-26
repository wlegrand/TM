##########################################
# William Legrand  & Vlad Dragan
# Gymnase de Nyon
# TM-Informatique Embarquée - 2025
##########################################
#
# Class to obtain information from the UPS 3S
# power suplay using I2C protocol with INA219 module
# The class reads to serial voltage and is using a 
# simple lookup table from ChatGPT to convert the Voltage values in 
# percentage of capacity based on linear interpolation 


from machine import Pin, I2C
import time

class PowerMan:
    pin_sda=2
    pin_scl=3
    BUS_V_R = 0x02
    REG_CALIBRATION = 0x05
    # Lookup table to convert volatge to power capacity
    LTv=[12.6, 12, 11.1, 10.2, 9]
    LTp = [100,75, 50, 25, 0]

    def __init__(self, pin_sda, pin_scl):
        print ("init UPS 3S Power module")
        self.pin_sda=pin_sda
        self.pin_scl = pin_scl
        self.address =65
        self.cmd = bytearray([0x5A,0x05,0x00,0x01,0x60])    #Data fetch instruction
        self.i2c = I2C(1, scl=Pin(self.pin_scl), sda=Pin(self.pin_sda), freq=100000)    
        print(self.i2c.scan())    #Scan the address of the current device
        self.buf = bytearray(2)
        self.cal_value = 4096

    
    
    def read_battery_str(self):
        
        a = self.read_battery()
        if (a >0):
            s = "{:.0f}".format(a) +"%"
            return s
        else:
            return "NB"

        
    def read_battery(self):
        try:
            a=(int.from_bytes(self.i2c.readfrom_mem(self.address, 0x02, 2), 'big') >> 3) * 0.004
            print (" V=",a)
           
            x=0
            if ( a >= self.LTv[0]):
                x = self.LTp[0]
            for i in range(1,4):
                if ( a>= self.LTv[i]) :
                    x = self.LTp[i] + ( self.LTp[i-1] - self.LTp[i])*(a-self.LTv[i])/( self.LTv[i-1] - self.LTv[i])

            print("Battery new LT=",x)
            return x
        except:
            print ( " Can not read battery interface")
            return -1