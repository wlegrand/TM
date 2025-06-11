
import struct
from LiDAR import LiDAR
from ServerTCP import TCPServer
from time import sleep
from GuiWin import GuiWin
import random

#import matplotlib.pyplot as plt
#x = [5,7,8,7,2,17,2,9,4,11,12,9,6]
#y = [99,86,87,88,111,86,103,87,94,78,77,85,86]

#plt.scatter(x, y)

serv=TCPServer(
        '',
        8008,
        timeout=86400
    )

serv.start()



itest=0;



def newCMD (cmd,th1,th2,Nth,ph1,ph2,Nph):
    global itest
    print( ' NEW CMD ...',cmd)  
    pdata = struct.pack('iffiffi',cmd,th1,th2,Nth,ph1,ph2,Nph)
    if (cmd==100): # reset the calibration data counter
        for  li in serv.lidars_list:
          li.Ncal=0
          li.deltaPh = (ph2-ph1)/Nph
          li.Iplot=0
        serv.send_all(pdata)
    if (cmd==101):
       simulate2dscan(ph1,ph2,Nph)
       #itest = 1

gui = GuiWin (1,2,None, newCMD)
gui.start()

def config_change():
    gui.updateRadarStatus(serv.lidars_list)

def act_on_new_data():
     gui.updateRadarData(serv.lidars_list)

print( ' dupa gui')  
serv.on_config_change_callback = config_change
serv.on_new_data_callback = act_on_new_data

def simulate2dscan(ph1,ph2,Nph):
    if (len(serv.lidars_list) ==0 ):
     l1 =LiDAR (101)
     serv.lidars_list.append(l1);
    l2=serv.lidars_list[0]
    l2.Ncal=0
    l2.Iplot=0
    gui.updateRadarStatus(serv.lidars_list)
    l2.deltaPh= (ph2-ph1)/Nph
    for i in range (0,Nph):
         th1 = ph1+ (ph2-ph1)*i/Nph
         r = 100.0 + random.randrange(50,200)
         l2.add_calibration(r,th1)
         gui.updateRadarData(serv.lidars_list )
         sleep (0.01)
         

def update():
    print('in main uptae')
    #gui.updateRadar("test")



while True:
    if (itest>0):
        update()
        itest=0
    else:
        sleep(1)
        #print('in while wait' )

   
while True:
    if serv.getNoClients() >0:
        break
    else:
        sleep(10)
        print( 'wait for client ... \n')  

print( 'CLIENT Connected \n')

#serv.send_all(data)

