##########################################
# William Legrand  & Vlad Dragan
# Gymnase de Nyon
# TM-Informatique Embarquée - 2025
##########################################

#  TF-Luna CLASS
#  the code for this class was done based on the documentation from :
#  https://www.waveshare.com/wiki/TF-Luna_LiDAR_Range_Sensor
#
#
from machine import Pin, I2C


class TFLuna:
    pin_sda = 12
    pin_scl = 13

    def __init__(self, pin_sda, pin_scl):
        print("init Lidar")
        self.pin_sda = pin_sda
        self.pin_scl = pin_scl
        self.address = 16
        # Data fetch instruction
        self.cmd = bytearray([0x5A, 0x05, 0x00, 0x01, 0x60])
        self.i2c0 = I2C(0, scl=Pin(self.pin_scl),
                        sda=Pin(self.pin_sda), freq=100000)
        #print(self.i2c0.scan())  # Scan the address of the current device

    def getData(self):
        temp = bytes(9)
        self.i2c0.writeto(self.address, self.cmd)
        temp = self.i2c0.readfrom(self.address, 9)
        distance = 0

        if temp[0] == 0x59 and temp[1] == 0x59:
            distance = temp[2] + temp[3] * 256  # DistanceValue
            strengh = temp[4] + temp[5] * 256  # signal strength
            temperature = (temp[6] + temp[7] * 256)/8-256  # Chip temperature
            # print("distance =%5dcm,strengh = %5d,temperature = %5d℃"%(distance,strengh,temperature))
        return distance
