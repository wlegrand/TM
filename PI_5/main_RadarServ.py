##########################################
# William Legrand  & Vlad Dragan
# Gymnase de Nyon
# TM-Informatique Embarquée - 2025
##########################################
# The main script for the LiDAR server
#

import struct
from LiDAR import LiDAR
from ServerTCP import TCPServer
from time import sleep
from RadarGui2 import RadarGui2
from SimLidarData import SimLidarData
from matplotlib import pyplot as plt
import numpy as np
simLidar = None


# Start TCP server class
serv = TCPServer('', 8008, timeout=86400)
serv.start()
# Init the simulation class
simLidar = SimLidarData()

# function to handle cmds from GUI


def newCMD(cmd, th1, th2, Nth, ph1, ph2, Nph):     # cmds from the GUI

    if (cmd == 101):    # scan2D
        for li in serv.lidars_list:
            li.deltaPh = (ph2-ph1)/Nph
            li.Nph = Nph
            li.init_2D(Nph)
        pdata = struct.pack('iffiffi', cmd, th1, th2, Nth, ph1, ph2, Nph)
        serv.send_all(pdata)

    if (cmd == 102):    # scan3D
        n3d = Nph*Nth
        for li in serv.lidars_list:
            li.init_3D(n3d)
        pdata = struct.pack('iffiffi', cmd, th1, th2, Nth, ph1, ph2, Nph)
        serv.send_all(pdata)

    if (cmd == 201):   # sim scan 2d
        simulate2dscan(ph1, ph2, Nph)

    if (cmd == 202):    # sim scan 3D
        simulate3dscan(th1, th2, Nth, ph1, ph2, Nph)

    if (cmd == 105):
        align_TR()
    if (cmd == 106):
        align_M()
    if (cmd == 104):
        align_T()


# Create de GUI class
gui = RadarGui2(None, newCMD, serv.lidars_list)

# simulate a new LiDAR


def sim_new_lidar():
    i1 = len(serv.lidars_list)
    i2 = i1+1 + 100
    lidar = LiDAR(i2)
    lidar.PX = 400 - i1*100
    lidar.PY = 150 + i1 * 80
    lidar.Ph0 = (i1)*30*np.pi/180
    lidar.simulation = 1
    serv.lidars_list.append(lidar)
    gui.updateRadarStatus(serv.lidars_list)


gui.setCallBack(sim_new_lidar)


def reset_align():
    nl = len(serv.lidars_list)
    for i in range(0, nl):
        l1 = serv.lidars_list[i]
        l1.translate_X = 0
        l1.translate_Y = 0
        l1.rotate_P = 0

# align using manual setup values for Lidars Geometry


def align_M():
    reset_align()
    nl = len(serv.lidars_list)
    l0 = serv.lidars_list[0]
    l0.rotate_P = 0
    for i in range(1, nl):
        l1 = serv.lidars_list[i]
        l1.translate_X = l1.PX - l0.PX
        l1.translate_Y = l1.PY - l0.PY
        l1.rotate_P = l1.Ph0 - l0.Ph0
        # print("Lidar=",l1.name," TranslateX=",l1.translate_X , " TranslateY=",l1.translate_Y, "Rotate=",l1.rotate_P *180/np.pi)
        l1.rotate_and_translate()
    l0.rotate_and_translate()
    gui.plot_align(serv.lidars_list)

# align translation using CM


def align_T():
    reset_align()
    nl = len(serv.lidars_list)
    l0 = serv.lidars_list[0]
    mx0, my0 = l0.calc_CM()

    for i in range(1, nl):
        l1 = serv.lidars_list[i]
        mx1, my1 = l1.calc_CM()
        l1.translate_X = mx0 - mx1
        l1.translate_Y = my0-my1
        # print("Lidar=",l1.name," TranslateX=",l1.translate_X , " TranslateY=",l1.translate_Y)
        l1.translateRT()
    gui.plot_align(serv.lidars_list)

# align rotation & translation


def align_TR():

    reset_align()
    nl = len(serv.lidars_list)
    l0 = serv.lidars_list[0]
    mx0, my0 = l0.calc_CM()
    l0.calc_coord_in_CM(mx0, my0)
    l0.CF = np.zeros(l0.C2D)

    for i in range(1, nl):
        l1 = serv.lidars_list[i]
        mx1, my1 = l1.calc_CM()
        l1.calc_coord_in_CM(mx1, my1)
        r, CF = best_shift(l0.PhCMsI, l0.RAsI, l1.PhCMsI, l1.RAsI, l0.C2D)
        l1.CF = CF
        # print ( " Rotation is=", r*180/3.14159)
        l1.rotate_P = r
        mmx, mmy = l1.rotate_and_CM()
        l1.translate_X = mx0 - mmx
        l1.translate_Y = my0 - mmy
        l1.translateRT()

    l0.rotate_P = 0
    l0.rotate_and_CM()
    gui.plot_R_CM(serv.lidars_list)
    gui.plot_aux(serv.lidars_list)
    l0.translate_X = 0
    l0.translate_Y = 0
    gui.plot_align(serv.lidars_list)


def best_shift(P1, R1, P2,  R2, N):
    CF = np.zeros(N)

    for i in range(0, N):
        CF[i] = 0
        for j in range(0, N):
            j2 = i+j
            if (j2 >= N):
                j2 = j2-N
            yr = R2[j]
            CF[i] = CF[i] + (R1[j2]-yr)*(R1[j2]-yr)

    ix = 0
    min = CF[0]
    for i in range(1, N-1):
        if (CF[i] < min):
            min = CF[i]
            ix = i

    r = P1[ix] - P1[0]
    r = ix * 2*3.14159 / (N + 1)
    return r, CF


def config_change():
    gui.updateRadarStatus(serv.lidars_list)


def act_on_new_data(li, f):
    gui.updateRadarData(li, f)


serv.on_config_change_callback = config_change
serv.on_new_data_callback = act_on_new_data


def simulate2dscan(ph1, ph2, Nph):
    for li in serv.lidars_list:
        li.Ncal = 0
        li.deltaPh = np.pi*(ph2-ph1)/(Nph*360)
        li.Nph = Nph
        li.Iplot = 0
        li.init_2D(Nph)
        for i in range(0, Nph):
            ph = ph1 + (ph2-ph1)*i/Nph
            phr = li.Ph0 + ph*np.pi/180.0
            r = simLidar.ans(li.PX, li.PY, phr, np.pi/2.0, li.DMAX)
            i1 = li.add_2D(r, ph)  # Rotation !!!
        gui.updateRadarData(li, 1)


def simulate3dscan(th1, th2, Nth, ph1, ph2, Nph):
    N3d = Nth*Nph
    for li in serv.lidars_list:
        li.init_3D(N3d)
        for k in range(0, Nth):
            th = th1 + (th2 - th1)*k/Nth
            thr = th*3.14159/180.0

            for i in range(0, Nph):
                ph = ph1 + (ph2-ph1)*i/Nph
                phr = li.Ph0 + ph*np.pi/180.0
                r = simLidar.ans(li.PX, li.PY, phr, thr, li.DMAX)
                li.add_3d(r, th, ph)
        gui.updateRadarData(li, 2)
        sleep(0.1)


print('starting gui')
gui.self_setup()
