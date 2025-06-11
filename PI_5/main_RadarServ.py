
import struct
from LiDAR import LiDAR
from ServerTCP import TCPServer
from time import sleep
from RadarGui2 import RadarGui2
import random
from SimLidarData import SimLidarData
from matplotlib import pyplot as plt

SIM_FLAG=1
simLidar =None;


serv=TCPServer(
        '',
        8008,
        timeout=86400
    )

serv.start()

if (SIM_FLAG==1):
    simLidar = SimLidarData()


itest=0;



def newCMD (cmd,th1,th2,Nth,ph1,ph2,Nph):     # cmds from the GUI
    global itest
    print( ' NEW CMD ...',cmd)  
    pdata = struct.pack('iffiffi',cmd,th1,th2,Nth,ph1,ph2,Nph)
    if (cmd==100): # reset the calibration data counter
        for  li in serv.lidars_list:
          li.Ncal=0
          li.deltaPh = (ph2-ph1)/Nph
          li.Iplot=0
        serv.send_all(pdata)
    if (cmd==201) :   # sim sca 2d
        simulate2dscan(ph1,ph2,Nph)
    if (cmd==101):    # scan2D
            for  li in serv.lidars_list:
                li.Ncal=0
                li.deltaPh = (ph2-ph1)/Nph
                li.Iplot=0
                li.Nph = Nph
                li.init_2D(Nph) 
            print(' to do send cmd to all')
            serv.send_all(pdata)

    if (cmd==102):    # scan3D
            n3d = Nph*Nth
            for  li in serv.lidars_list:
                li.init_3D(n3d) 

            serv.send_all(pdata)
    if (cmd==202):    # sim scan3D  
            simulate3dscan(th1,th2,Nth,ph1,ph2,Nph)
      
    if (cmd == 104):
        align_lidars() 
       

gui = RadarGui2 (1,2,None, newCMD) #,None)       

def sim_new_lidar() :
        print('in main simulate new lidar')
        i1=len(serv.lidars_list) 
        i2=i1+1 +100
        lidar= LiDAR(i2)
        lidar.PX =100+ (i1+1)*150
        lidar.PY= 80 +(i1) *80
        lidar.Ph0= i1*30*3.1415/180
        serv.lidars_list.append(lidar)
        gui.updateRadarStatus( serv.lidars_list)

print(" inainte de callback")
gui.setCallBack (sim_new_lidar )

def align_lidars():
    nl = len(serv.lidars_list)
    l0 = serv.lidars_list[0]
    for i in range (1,nl):
        l1 = serv.lidars_list[i]
        l1.translate_X = l1.PX - l0.PX
        l1.translate_Y = l1.PY - l0.PY
    

def config_change():
    gui.updateRadarStatus(serv.lidars_list)

def act_on_new_data(li , f):
     print (' In main act on new data')
     #sleep(1)
     #gui.updateRadarData(serv.lidars_list)
     gui.updateRadarData(li, f)


serv.on_config_change_callback = config_change
serv.on_new_data_callback = act_on_new_data

def simulate2dscan(ph1,ph2,Nph):
    data_update_noti=10
    for  li in serv.lidars_list:
        li.Ncal=0
        li.deltaPh = 3.1415*(ph2-ph1)/(Nph*360)
        li.Nph = Nph
        li.Iplot=0
        iupdate=0
        li.init_2D(Nph)
        for i in range (0,Nph):
            ph = ph1+ (ph2-ph1)*i/Nph
            phr= li.Ph0+ ph*3.1415/180.0
            r = simLidar.ans( li.PX, li.PY, phr,3.14159/2.0,li.DMAX)
            #li.add_calibration(r,phr)
            li.add_2D(r, phr)
            if ( i%data_update_noti ==0):
                gui.updateRadarData(li, 1 )
                sleep (0.05)
        gui.updateRadarData(li, 1 ) 

def simulate3dscan(th1, th2, Nth, ph1,ph2,Nph):
    data_update_noti=360
    N3d = Nth*Nph 
    print ( " in 3 scan th1=",th1, "th2=", th2 )
    for  li in serv.lidars_list:
        li.init_3D( N3d)
        iupdate=0
        for k in range (0,Nth): 
         th = th1 + (th2 -th1)*k/Nth
         thr = th*3.14159/180.0 

         for i in range (0,Nph):
            ph = ph1+ (ph2-ph1)*i/Nph
            phr= li.Ph0+ ph*3.1415/180.0
            r = simLidar.ans( li.PX, li.PY, phr,thr,li.DMAX)
            li.add_3d(r,thr,phr)
            if ( i%data_update_noti ==0):
                #gui.updateRadarData(li ,2 )
                sleep (0.001)
        gui.updateRadarData(li, 2 ) 

def update():
    print('in main uptae')
    #gui.updateRadar("test")


print('starting gui')
gui.self_setup()
#plt.show()
#gui.show()
#gui.run()
