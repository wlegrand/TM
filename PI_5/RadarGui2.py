import array
from math import cos, sin
import random
from time import sleep
#from nicegui import ui
from matplotlib import pyplot as plt
from matplotlib.widgets import Button, TextBox
import numpy as np
from LiDAR import LiDAR

class RadarGui2():
    def __init__(
        self,
        param1,
        param2,
        on_change=None,
        on_cmds =None ):
        #sim_new_lidar = None # for simulations 
        #):

        self.param1 = param1
        self.param2 = param2 

        self.on_change = on_change
        self.on_cmds = on_cmds
        self.sim_new_lidar =None #= sim_new_lidar
   
      
        self.clients = []
        self.lidars_list =[]
        self.clients_lidars_map ={}

        self.plots3 =[None, None, None, None]
        self.test_r = array.array('f',(0 for i in range(0,360)))
        self.test_p = array.array('f',(0 for i in range(0,360)))

        self.line=None
        self.fig=None
        self.lb1 = None
        self.nlidar=0
        self.ax=None
        self.ax1=None
        self.line1=None

        self.textBoxNL = None
        self.textBoxP_min=None
        self.textBoxP_max=None
        self.textBoxP_N=None
        self.textBoxT_min=None
        self.textBoxT_max=None
        self.textBoxT_N=None

        self.ui1=None
        self.ui2=None
        self.ui3=None
        self.ui4=None
        self.ui5=None
        self.ui6=None

        self.fig3D = None;
        self.ax3D = None; 

        self.colors = [
            [0.1,  0.8,   0.1, 0.3],
            [0.4,  0.0,   0.4, 0.3],
            [0.1, 0.1, 0.7,  0.3]
        ]
        self.colorsF = [
            [0.1,  0.8,   0.1, 1],
            [0.4,  0.0,   0.4, 1],
            [0.1, 0.1, 0.7,  1]
        ]
        self.mycolors = [
            [0.1,  0.8,   0.1],
            [0.4,  0.0,   0.4],
            [0.1, 0.1, 0.7 ]
        ]
            
        print( 'SERVEGUI Starting. RadarGui2 ..',self.param1, '\n')
    
        #self.self_setup()

    def self_setup(self):
        #plt.ion() 
       
        px = 1/plt.rcParams['figure.dpi']  # pixel in inches
        self.fig =plt.figure(1,figsize=(600*px, 800*px))
        self.ax = ax = self.fig.add_subplot(212,projection='polar')

        #self.line = self.ax.bar([],[],  width=2, color=self.colors[1])
        #    self.line = self.ax.plot(lidar.Thcal,lidar.Rcal, color=self.mycolors[ix])
        #self.line, = ax.plot([],[])

        #self.ax1 = plt.subplot(212)


        # Text box to input x value
        box1 = self.fig.add_axes([0.15, 0.95, 0.1, 0.04])
        self.textBoxNL = TextBox(box1,"No of Lidars")
        self.textBoxNL.set_val("0");
        self.textBoxNL.stop_typing

        box1a = self.fig.add_axes([0.40, 0.95, 0.1, 0.04])
        self.textBoxP_min = TextBox(box1a,"P-min")
        self.textBoxP_min.set_val("0");

        box1b = self.fig.add_axes([0.60, 0.95, 0.1, 0.04])
        self.textBoxP_max = TextBox(box1b,"P-max")
        self.textBoxP_max.set_val("180");

        box1c = self.fig.add_axes([0.80, 0.95, 0.1, 0.04])
        self.textBoxP_N = TextBox(box1c,"No_P")
        self.textBoxP_N.set_val("180");

        box11a = self.fig.add_axes([0.40, 0.90, 0.1, 0.04])
        self.textBoxT_min = TextBox(box11a,"T-min")
        self.textBoxT_min.set_val("75");

        box11b = self.fig.add_axes([0.60, 0.90, 0.1, 0.04])
        self.textBoxT_max = TextBox(box11b,"T-max")
        self.textBoxT_max.set_val("105");

        box11c = self.fig.add_axes([0.80, 0.90, 0.1, 0.04])
        self.textBoxT_N = TextBox(box11c,"No_T")
        self.textBoxT_N.set_val("10");



        box2 = self.fig.add_axes([0.40, 0.85, 0.19, 0.03])
        newLidar_button = Button(box2, "Sim New Lidar")

        box3 = self.fig.add_axes([0.15, 0.85, 0.19, 0.03])
        scan_button = Button(box3, "Scan")

        box3 = self.fig.add_axes([0.15, 0.82, 0.19, 0.03])
        scan3D_button = Button(box3, "Scan3D")

        box4 = self.fig.add_axes([0.40, 0.82, 0.19, 0.03])
        sim_scan = Button(box4, "Sim Scan")

        box4a = self.fig.add_axes([0.40, 0.79, 0.19, 0.03])
        sim_scan3D = Button(box4a, "Sim Scan 3D")

        box4b = self.fig.add_axes([0.60, 0.85, 0.19, 0.03])
        clear_button = Button(box4b, "clear")

        box5 = self.fig.add_axes([0.60, 0.82, 0.19, 0.03])
        align_button = Button(box5, "Align")
       
      

        #scan_button.on_clicked(self.update1)
        scan_button.on_clicked(self.scan2d)
        clear_button.on_clicked ( self.clear_plot)
        newLidar_button.on_clicked ( self.sim1)

        scan3D_button.on_clicked ( self.scan3D)
        align_button.on_clicked ( self.ask_align)
        sim_scan.on_clicked (self.sim_scan2d)
        sim_scan3D.on_clicked (self.sim_scan3D)
        #plt.show(block=False)
        plt.show()
        

    def setCallBack ( self ,  sim_new_lidar):
      
        self.sim_new_lidar= sim_new_lidar
    
    
    def sim1(self, event):
        print('in sim1')
        if (self.sim_new_lidar):
           self.sim_new_lidar()
        else:
           print("No callback")
    def clear_plot(self, event):
       
         self.ax.clear()
         self.fig.canvas.draw()

    def updateRadarStatus(self,lidars_list):
        self.nlidar = len(lidars_list)
        self.textBoxNL.set_val ( str(self.nlidar))

    def setup3D( self):
         if ( self.fig3D == None):
                self.fig3D = plt.figure(2)
                self.ax3D = plt.axes(projection ='3d')
                plt.show()

    def updateRadarData(self,lidar, flag):
        init=0 
        print ( "update Radar data FLAG =" , flag )
        if ( flag ==2) :
            print ( " back in update Radar data for 3D lidar C3D=" , lidar.C3D )
            if ( self.fig3D == None):
                self.fig3D = plt.figure(2)
                self.ax3D = plt.axes(projection ='3d')
                plt.show()
                #self.ax3D.set_ylim(-600,600) 
                #self.ax3D.set_xlim(-600,600) 
                init =1
       
            plt.figure(2)
            ix = int(lidar.name) -101
            print ( " plot 3d lidar " , lidar.name)
            sleep(0.5)
            if ( self.plots3[ix] == None) :
               print('1111')
               self.plots3[ix], = self.ax3D.plot(lidar.X, lidar.Y, lidar.Z, '.', color=self.colors[ix]) 
               print('aa')
               self.ax3D.plot (lidar.translate_X, lidar.translate_Y, lidar.PZ, "*", color=self.colorsF[ix]) 

               self.fig.canvas.draw() 
               self.fig.canvas.flush_events()   
               #plt.draw()
               #plt.show()
            else :
                print('22')
                self.plots3[ix].set_data(lidar.X,lidar.Y) # SET VALUES FOR X/Y
                print('33')
                self.plots3[ix].set_3d_properties(lidar.Z) # SET Z-VALUES
                
                self.ax3D.relim()
                self.ax3D.autoscale_view()
                #self.ax3D.set_autoscale_on
                print('44')
                self.fig3D.canvas.draw() 
                self.fig3D.canvas.flush_events()   
                plt.draw()
                plt.show()

            
            #if (init==1):
            #   plt.show()
            #else:
            #   self.fig3D.canvas.draw() 
            #    self.fig3D.canvas.flush_events()   
            return
        
        plt.figure(1)
        #if ( lidar.Ncal != lidar.Nph):
        #  
        #else :
        #    print('full data')
        ix = int(lidar.name) -101
        print('plot color ix=',ix)
           
        print(' 2D Plot NP=', lidar.C2D)
        self.line,  = self.ax.plot(lidar.Ph,lidar.R, '.', color=self.mycolors[ix])
        self.fig.canvas.draw() 
        self.fig.canvas.flush_events()   
    
    def ask_align(self , event):

       self.on_cmds(104,0,0,0,0,0,0)
    

    def get_parameters(self):
       pv1 = float(self.textBoxP_min.text_disp.get_text())
       pv2 = float(self.textBoxP_max.text_disp.get_text())
       pv3 = int ( self.textBoxP_N.text_disp.get_text())
       tv1 = float(self.textBoxT_min.text_disp.get_text())
       tv2 = float(self.textBoxT_max.text_disp.get_text())
       tv3 = int ( self.textBoxT_N.text_disp.get_text())
       return pv1, pv2,pv3, tv1,tv2,tv3
    
    def scan2d(self , event):
       pv1, pv2, pv3 , tv1,tv2, tv3 = self.get_parameters()
       self.on_cmds(101,0,0,0,pv1,pv2,pv3)
       print('111')

    def sim_scan2d(self , event):
     
       pv1, pv2, pv3 , tv1,tv2, tv3 = self.get_parameters()
       self.on_cmds(201,0,0,0,pv1,pv2,pv3)
       print('222')

    def scan3D (self, event):
       pv1, pv2, pv3 , tv1,tv2, tv3 = self.get_parameters()
       self.setup3D()
       self.on_cmds(102,tv1,tv2,tv3,pv1,pv2,pv3) 

       print ( "in 3D test")
       #self.fig3D = plt.figure(2)
       #self.ax3D = plt.axes(projection ='3d')
       #plt.show()

    def sim_scan3D (self, event):
       pv1, pv2, pv3 , tv1,tv2, tv3 = self.get_parameters()
       self.setup3D()
       self.on_cmds(202,tv1,tv2,tv3,pv1,pv2,pv3) 

       print ( "in 3D test")
       #self.fig3D = plt.figure(2)
       #self.ax3D = plt.axes(projection ='3d')
       #plt.show()

    def test3Dscan (self, event):
       # send CMD
       pv1 = 70
       pv2 =  110
       pv3 =  10
       pv4 = 0
       pv5 = 360
       pv6 = 90
       self.on_cmds(102,pv1,pv2,pv3,pv4,pv5,pv6) 

       print ( "in 3D test")
       self.fig3D = plt.figure(2)
       self.ax3D = plt.axes(projection ='3d')
 
# defining axes
       z = np.linspace(0, 1, 100)
       x = z * np.sin(25 * z)
       y = z * np.cos(25 * z)
       c = x + y
       self.ax3D.scatter(x, y, z, c = c)
 
    # syntax for plotting
       self.ax3D.set_title('3d Scatter plot geeks for geeks')
       plt.show()

    def update1(self, event):
        print('update')
        #c = self.ax.scatter(self.test_p, self.test_r,  alpha=0.75)
        for j in range(0,360):
           self.test_p[j] = j*3.14159/180
           self.test_r[j] = 0 #00.0 + random.randrange(50,200)

        self.line,  = self.ax.plot(self.test_p,self.test_r, color=self.colors[1])
        #    self.line = self.ax.plot(lidar.Thcal,lidar.Rcal, color=self.mycolors[ix])

       
        Nph = 360
        Nsplit =10
        N1 = 36 #Nph/Nsplit
        l=0
        for j in range(0,Nsplit):
           
            for k in range (0,N1):
                th1 = l*3.1415/180
                r = 100.0 + random.randrange(50,200)
                self.test_r[l] = r
                #self.test_p[l]= th1
                l=l+1

            #self.line.set_ydata(self.test_r)
            self.line.set_ydata(self.test_r)
            self.ax.relim()
            #self.ax.autoscale()

            self.fig.canvas.draw() 
            self.fig.canvas.flush_events()   
            #plt.show()
            sleep(0.1)

            print ( 'in update j',j)


    def update_keep(self):
        print('update')
    
        Nph = 180
        with self.fig:
         for i in range (0,Nph):
          th1 = i*3.1415/180
          r = 100.0 + random.randrange(50,200)
          self.line1[i].set_height(r)
        
         #self.line1.set_ydata(self.y)
         #self.fig.canvas.draw()
          if ( i%20 ==1):
           self.fig.canvas.draw()
           #self.fig.canvas.flush_events()
           #ui.update(self.fig)
           sleep(0.01)
           print(i)

    def show(self):
       print ( " in show")

       plt.show(block=False)
       while True:
        try:
            uinput = input("Type starting X value or 'q' to quit: ")
            if uinput == "q":
                break
        except ValueError:
            print("Please enter a valid number.")
       #plt.show()
        #sleep(100)


if __name__ in {"__main__", "__mp_main__"}:
    r = RadarGui2('1','2',on_change=None,on_cmds=None)
    #r.update1()
    #plt.show()
    sleep(100)
    #r.run()