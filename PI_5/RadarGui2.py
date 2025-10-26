##########################################
# William Legrand  & Vlad Dragan
# Gymnase de Nyon
# TM-Informatique Embarquée - 2025
##########################################

# The GUI based on matplotlib 
#

from time import sleep
from matplotlib import pyplot as plt
from matplotlib.widgets import Button, TextBox
import numpy as np
from LiDAR import LiDAR



class RadarGui2():
    def __init__(self, on_change=None, on_cmds=None, llist=None):

        self.lidarsList = llist
        self.on_change = on_change
        self.on_cmds = on_cmds
        self.sim_new_lidar = None  

        self.clients = []
        self.lidars_list = []
        self.clients_lidars_map = {}

        self.plots3 = [None, None, None, None]
        self.line = None
        self.fig = None
        self.lb1 = None
        self.ax = None
        self.ax1 = None
        self.line1 = None

        self.textBoxNL = None
        self.textBoxP_min = None
        self.textBoxP_max = None
        self.textBoxP_N = None
        self.textBoxT_min = None
        self.textBoxT_max = None
        self.textBoxT_N = None

        self.fig3D = None
        self.ax3D = None

        self.textBoxesX = []
        self.textBoxesY = []
        self.textBoxesZ = []
        self.textBoxesPh = []

        self.mycolorsF = [
            [0.1,  0.1,   0.8, 0.3],
            [0.8,  0.1,   0.1, 0.3],
            [0.1, 0.8, 0.1,  0.3],
            [0.5, 0.1, 0.5,  0.3]
        ]

        self.mycolors = [
            [0.1,  0.1,   0.8],
            [0.8,  0.1,   0.1],
            [0.1, 0.8, 0.1],
            [0.5, 0.1, 0.5]
        ]

    

    def self_setup(self):
        # plt.ion()
        px = 1/plt.rcParams['figure.dpi']  # pixel in inches
        self.fig = plt.figure(1, figsize=(600*px, 800*px))
        self.ax = self.fig.add_subplot(111, projection='polar')
        plt.subplots_adjust(top=0.7)
        box1 = self.fig.add_axes([0.18, 0.95, 0.1, 0.04])
        self.textBoxNL = TextBox(box1, "No of Lidars")
        self.textBoxNL.set_val("0")
        self.textBoxNL.stop_typing
        box1a = self.fig.add_axes([0.40, 0.95, 0.1, 0.04])
        self.textBoxP_min = TextBox(box1a, "Ф-min")
        self.textBoxP_min.set_val("-180")
        box1b = self.fig.add_axes([0.60, 0.95, 0.1, 0.04])
        self.textBoxP_max = TextBox(box1b, "Ф-max")
        self.textBoxP_max.set_val("180")
        box1c = self.fig.add_axes([0.80, 0.95, 0.1, 0.04])
        self.textBoxP_N = TextBox(box1c, "No_Ф")
        self.textBoxP_N.set_val("180")
        box11a = self.fig.add_axes([0.40, 0.90, 0.1, 0.04])
        self.textBoxT_min = TextBox(box11a, "Ө-min")
        self.textBoxT_min.set_val("85")
        box11b = self.fig.add_axes([0.60, 0.90, 0.1, 0.04])
        self.textBoxT_max = TextBox(box11b, "Ө-max")
        self.textBoxT_max.set_val("95")
        box11c = self.fig.add_axes([0.80, 0.90, 0.1, 0.04])
        self.textBoxT_N = TextBox(box11c, "No_Ө")
        self.textBoxT_N.set_val("5")
        box1q = self.fig.add_axes([0.10, 0.85, 0.19, 0.03])
        confLidar_button = Button(box1q, "Conf Lidars")
        box2 = self.fig.add_axes([0.50, 0.85, 0.19, 0.03])
        newLidar_button = Button(box2, "Sim New Lidar")
        box3 = self.fig.add_axes([0.30, 0.85, 0.19, 0.03])
        scan_button = Button(box3, "Scan")
        box3 = self.fig.add_axes([0.30, 0.82, 0.19, 0.03])
        scan3D_button = Button(box3, "Scan3D")
        box4 = self.fig.add_axes([0.50, 0.82, 0.19, 0.03])
        sim_scan = Button(box4, "Sim Scan")
        box4a = self.fig.add_axes([0.50, 0.79, 0.19, 0.03])
        sim_scan3D = Button(box4a, "Sim Scan 3D")
        box4b = self.fig.add_axes([0.10, 0.82, 0.19, 0.03])
        clear_button = Button(box4b, "clear")
        box51 = self.fig.add_axes([0.70, 0.85, 0.19, 0.03])
        align_buttonM = Button(box51, "Align M")
        box5 = self.fig.add_axes([0.70, 0.82, 0.19, 0.03])
        align_buttonT = Button(box5, "Align T")
        box6 = self.fig.add_axes([0.70, 0.79, 0.19, 0.03])
        align_buttonTR = Button(box6, "Align R&T")

        confLidar_button.on_clicked(self.ConfLidars)
        scan_button.on_clicked(self.scan2d)
        clear_button.on_clicked(self.clear_plot)
        newLidar_button.on_clicked(self.sim1)
        scan3D_button.on_clicked(self.scan3D)
        align_buttonM.on_clicked(self.ask_alignM)
        align_buttonTR.on_clicked(self.ask_alignRT)
        align_buttonT.on_clicked(self.ask_alignT)
        sim_scan.on_clicked(self.sim_scan2d)
        sim_scan3D.on_clicked(self.sim_scan3D)
        plt.show()

    def setCallBack(self,  sim_new_lidar):
        self.sim_new_lidar = sim_new_lidar

    def sim1(self, event):
        print('Simulate a  new LIDAR')
        if (self.sim_new_lidar):
            self.sim_new_lidar()
        else:
            print("No callback")

    def clear_plot(self, event):
        self.ax.clear()
        self.fig.canvas.draw()
        nl = len(self.lidarsList)
        for i in range(0, nl):
            l1 = self.lidarsList[i]
            l1.clear()

    def updateRadarStatus(self, lidars_list):
        self.nlidar = len(lidars_list)
        self.textBoxNL.set_val(str(self.nlidar))

    def setup3D(self):
        self.fig3D = plt.figure(2)
        self.ax3D = plt.axes(projection='3d')
        self.ax3D.set_autoscale_on
        plt.show(block=False)

    def updateRadarData(self, lidar, flag):
        # 3D case
        if (flag == 2):
            if (self.fig3D == None):
                self.fig3D = plt.figure(2)
                self.ax3D = plt.axes(projection='3d')

            plt.figure(2)
            ix = int(lidar.name) - 101
            print(" plot 3d lidar =", lidar.name)
            self.plots3[ix], = self.ax3D.plot( lidar.X, lidar.Y, lidar.Z, '.', color=self.mycolorsF[ix])
            self.ax3D.plot(lidar.translate_X, lidar.translate_Y, lidar.PZ, "*", color=self.mycolors[ix])

            self.plots3[ix].set_data(lidar.X, lidar.Y)  # SET VALUES FOR X/Y
            self.plots3[ix].set_3d_properties(lidar.Z)  # SET Z-VALUES

            print(" 3D Data update !")
            return
        # 2 D plot
        plt.figure(1)
        ix = int(lidar.name) - 101
        self.line,  = self.ax.plot( lidar.Ph, lidar.R, '.', color=self.mycolors[ix])
        self.fig.canvas.draw()

    def show(self):
        plt.show(block=False)

    def ask_alignM(self, event):
        self.on_cmds(106, 0, 0, 0, 0, 0, 0)

    def ask_alignT(self, event):
        self.on_cmds(104, 0, 0, 0, 0, 0, 0)

    def ask_alignRT(self, event):
        self.on_cmds(105, 0, 0, 0, 0, 0, 0)

    def updateLidarGeom(self, event):
        nl = len(self.lidarsList)
        for i in range(0, nl):
            l1 = self.lidarsList[i]
            l1.PX = int(self.textBoxesX[i].text_disp.get_text())
            l1.PY = int(self.textBoxesY[i].text_disp.get_text())
            l1.PZ = int(self.textBoxesZ[i].text_disp.get_text())
            l1.Ph0 = float(self.textBoxesPh[i].text_disp.get_text())*np.pi/180

    def ConfLidars(self, event):
        px = 1/plt.rcParams['figure.dpi']  # pixel in inches
        figC = plt.figure(8, figsize=(500*px, 300*px))
        ax = figC.add_subplot(111)
        ax.axis('off')
        nl = 0
        if (self.lidarsList != None):
            nl = len(self.lidarsList)

        self.textBoxesX.clear()
        self.textBoxesY.clear()
        self.textBoxesZ.clear()
        self.textBoxesPh.clear()

        for i in range(0, nl):
            l1 = self.lidarsList[i]
            box1 = figC.add_axes([0.25, 0.80 - i*0.15, 0.07, 0.08])
            self.textBoxesX.append(TextBox(box1, "Lidar " + str(l1.name) + "   Px="))
            box2 = figC.add_axes([0.45, 0.80 - i*0.15, 0.07, 0.08])
            self.textBoxesY.append(TextBox(box2, "   Py="))
            box3 = figC.add_axes([0.65, 0.80 - i*0.15, 0.07, 0.08])
            self.textBoxesZ.append(TextBox(box3, "   Pz="))
            box4 = figC.add_axes([0.85, 0.80 - i*0.15, 0.07, 0.08])
            self.textBoxesPh.append(TextBox(box4, "   PH="))

        for i in range(0, nl):
            l1 = self.lidarsList[i]
            self.textBoxesY[i].set_val(str(l1.PY))
            self.textBoxesX[i].set_val(str(l1.PX))
            self.textBoxesZ[i].set_val(str(l1.PZ))
            self.textBoxesPh[i].set_val("{:.0f}".format(l1.Ph0 * 180/3.14159))

        box5 = figC.add_axes([0.10, 0.91, 0.25, 0.08])
        self.buttonUG = Button(box5, "UPDATE VALUES")
        self.buttonUG.on_clicked(self.updateLidarGeom)
        figC.show()
      

    def plot_R_CM(self, lidar_list):
        px = 1/plt.rcParams['figure.dpi']  # pixel in inches
        figA = plt.figure(5, figsize=(600*px, 600*px))
        axA = figA.add_subplot(111)
        nl = len(lidar_list)

        for i in range(0, nl):
            l1 = lidar_list[i]
            lineA, = axA.plot(l1.PhCMsI, l1.RAsI, ".", color=self.mycolors[i])
        figA.canvas.draw()
        plt.xlabel('ϕ in CM')
        plt.ylabel(', ρ in CM')
        plt.title(label='ρ in CM')
        plt.show()

    def plot_aux(self, lidar_list):
        px = 1/plt.rcParams['figure.dpi']  # pixel in inches
        figA = plt.figure(4, figsize=(600*px, 600*px))
        axA = figA.add_subplot(111)
        nl = len(lidar_list)

        for i in range(1, nl):
            l1 = lidar_list[i]
            lineA, = axA.plot(l1.PhCMsI + 180, l1.CF, ".", color=self.mycolors[i])
          
        plt.xlabel('ϕ  shift')
        plt.ylabel('χ')
        plt.title(label='Best Shift')
        figA.canvas.draw()
        plt.show()

    def plot_align(self, lidar_list):
        px = 1/plt.rcParams['figure.dpi']  # pixel in inches
        figA = plt.figure(3, figsize=(600*px, 600*px))
        axA = figA.add_subplot(111)

        nl = len(lidar_list)
        for i in range(0, nl):
            l1 = lidar_list[i]
            lineA, = axA.plot(l1.XAA, l1.YAA, ".", color=self.mycolors[i])
            lineB, = axA.plot(l1.translate_X, l1.translate_Y, "*", color=self.mycolors[i])
        plt.xlabel(' X [cm]')
        plt.ylabel(' Y [cm]')
        plt.title(label=' Align Lidars')
        figA.canvas.draw()
        plt.show()

    def get_parameters(self):
        pv1 = float(self.textBoxP_min.text_disp.get_text())
        pv2 = float(self.textBoxP_max.text_disp.get_text())
        pv3 = int(self.textBoxP_N.text_disp.get_text())
        tv1 = float(self.textBoxT_min.text_disp.get_text())
        tv2 = float(self.textBoxT_max.text_disp.get_text())
        tv3 = int(self.textBoxT_N.text_disp.get_text())
        return pv1, pv2, pv3, tv1, tv2, tv3

    def scan2d(self, event):
        pv1, pv2, pv3, tv1, tv2, tv3 = self.get_parameters()
        self.on_cmds(101, 0, 0, 0, pv1, pv2, pv3)

    def sim_scan2d(self, event):
        pv1, pv2, pv3, tv1, tv2, tv3 = self.get_parameters()
        self.on_cmds(201, 0, 0, 0, pv1, pv2, pv3)

    def scan3D(self, event):
        pv1, pv2, pv3, tv1, tv2, tv3 = self.get_parameters()
        self.setup3D()
        self.on_cmds(102, tv1, tv2, tv3, pv1, pv2, pv3)

    def sim_scan3D(self, event):
        pv1, pv2, pv3, tv1, tv2, tv3 = self.get_parameters()
        self.setup3D()
        self.on_cmds(202, tv1, tv2, tv3, pv1, pv2, pv3)


