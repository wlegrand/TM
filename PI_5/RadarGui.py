
import random
from time import sleep
import numpy as np
import tkinter as tk

import matplotlib
matplotlib.use('TkAgg')

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.pyplot as plt


import math
from math import sin, cos
from threading import Thread

from LiDAR import LiDAR

class RadarGui(Thread):
    def __init__(
        self,
        param1,
        param2,
        on_change=None,
        on_cmds=None,
        ):

        self.window=None
        self.param1 = param1
        self.param2 = param2 
        self.on_change = on_change
        self.on_cmds = on_cmds
        Thread.__init__(self)
        self.clients = []
        self.lidars_list =[]
        self.clients_lidars_map ={}

        print( 'RadarGUI Starting...',self.param1, '\n')

        # Windows parameters
        self.tGui_x=800
        self.tGui_y=800
        self.rGui_x =600
        self.rGui_y =600
        self.cGui_x =200
        self.cGui_y = 400

        self.CMD_cali=100
        self.CMD_scan =101
        self.ctr_text1 =None
        self.fig = None
        self.WinR=None
        self.CanR=None

        self.x =[]
        self.y =[]
        self.ax =None
        self.line1 = None

    # run by the Thread object
    def run(self):
        print( 'in run ',self.param1, '\n')
        self.window = tk.Tk()
        self.window.rowconfigure(0, minsize=800, weight=1)
        self.window.columnconfigure(1, minsize=800, weight=1)

        txt_edit = tk.Text(self.window)
        ctrl_frm = tk.Frame(self.window, relief=tk.RAISED, bd=2)
        btn_open = tk.Button(ctrl_frm   , text="Open", command=self.update)
        btn_save = tk.Button(ctrl_frm, text="Save As...", command=self.update)

        btn_open.grid(row=0, column=0, sticky="ew", padx=5, pady=5)
        btn_save.grid(row=1, column=0, sticky="ew", padx=5)

        ctrl_frm.grid(row=0, column=0, sticky="ns")
        #txt_edit.grid(row=0, column=1, sticky="nsew")

        self.fig = plt.figure()
        self.ax = self.fig.add_subplot(111,polar=True)
        #self.line1, = self.ax.plot(self.x, self.y) # Returns a tuple of line objects, thus the comma

        plt.ion()
        Nph = 180
        for i in range (0,Nph):
         th1 = i*3.1415/180
         r = 400.0 #+ random.randrange(50,200)
         self.x.append(th1)
         self.y.append ( r )
        
        color1 = (0.1, # redness
         0.8, # greenness
         0.1, # blueness
         0.5 # transparency
         ) 

        self.line1 = self.ax.bar(self.x,self.y, width=0.01, color=color1)
        

        #plt.show()

        #t = np.arange(0.0,3.0,0.01)
        #s = np.sin(np.pi*t)
        #plt.plot(t,s)

        #canvas = FigureCanvasTkAgg(self.fig, master=self.window)
        #plot_widget = canvas.get_tk_widget()
        #plot_widget.grid(row=0, column=1)

        #plot_widget.grid(row=0, column=0)
        #tk.Button(self.root,text="Update",command=self.update).grid(row=1, column=0)
        self.window.mainloop()
        
    def update(self):
        print('update')
        plt.show()
        Nph = 180
        for i in range (0,Nph):
         th1 = i*3.1415/180
         r = 100.0 + random.randrange(50,200)
         #self.x.append(th1)
         #self.y.append ( r )
         #self.ax.clear()
         #bars = self.ax.bar(self.x,self.y, width=0.01)
         self.line1[i].set_height(r)
        
         #self.line1.set_ydata(self.y)
         #self.fig.canvas.draw()
         if ( i%10 ==1):
          self.fig.canvas.flush_events()
         #sleep(0.01)
         print(i)
        #t= np.arange(0.0,3.0,0.01)
        #s = np.cos(np.pi*t)
        #plt.plot(t,s)
        #d[0].set_ydata(s)for phase in np.linspace(0, 10*np.pi, 500):

        
        
        #for i in range (0, 10):
        #   self.ax.clear()
        #    self.y = np.random.uniform(low=0.5, high=13.3, size=(15,))
        #    self.line1.set_ydata(self.y)
        #    bars = self.ax.bar(self.x,self.y, width=0.4)
        #    self.fig.canvas.draw()
        #    self.fig.canvas.flush_events()
        #    #self.ax.canvas.draw()
        #    sleep(1)
        #    print(i)
    


    def on_start_scan(self):
        print('on on_start_scan')
        #self.on_cmds(self.CMD_scan,tv1,tv2,tv3,pv1,pv2,pv3)
    
    def on_calibration(self):
       print('on cal')
   

    def createGui_Lindar(self):
        with  dpg.window(label="Radar", tag="Radar", width=self.rGui_x, height=self.rGui_y+50, pos=[self.cGui_x, 0]) as self.WinR:  
            dpg.add_button(label="Clear", callback=lambda: dpg.delete_item( item="RadarCan", children_only=True))     
            dpg.add_drawlist(width=self.rGui_x, height=self.rGui_y, parent="Radar",tag="RadarCan") 
            #with dpg.drawlist(width=self.rGui_x, height=self.rGui_y, parent="Radar",tag="RadarCan"):  # or you could use dpg.ad
            Rc = 50
            center =(self.rGui_x/2, self.rGui_y/2+25)
            for i in range(1, 6):
                dpg.draw_circle(center, Rc*i, color=(250, 250, 250, 155), thickness=1)
                

    def triangle ( self, r, ph, dp, scale):
        ph1 = (ph + dp*0.5)*3.1415 /180.0
        ph2 = (ph -dp*0.5) *3.1415/180.0
        r1 = r*scale
        x1 = self.rGui_x/2+r1*cos (ph1)
        y1 = self.rGui_y/2-r1*sin (ph1)
        x2 = self.rGui_x/2+r1*cos (ph2)
        y2 = self.rGui_y/2-r1*sin (ph2)
        t=[ [x1, y1], [x2,y2],[self.rGui_x/2, self.rGui_y/2]]
        return t
    

    def updateRadarStatus(self , lidar_list):
        dpg.set_value(self.ctr_text1,"Connected LiDARs ="+ str( len(lidar_list) ))

    def updateRadarData(self , lidar_list):
        print ( ' in GuiWin update Radar Data')
        lid: LiDAR
        lid = lidar_list[0]
        filc1= color=[80,240,128,15]
        filc2 = color=[60,220,100,100]

        center =(self.rGui_x/2, self.rGui_y/2)
        i2 = lid.Ncal
        i1 = lid.Iplot
        print (" plot in range",i1,i2)
        #with dpg.drawlist(width=self.rGui_x, height=self.rGui_y, parent="Radar",tag="RadarCanD"):  # or you co
        #print("delta ph =",lid.deltaPh)
        for i in range (i1, i2):   
            r =lid.Rcal[i]
            p = lid.Thcal[i]  
            print("plot r,p d delta ph =",r,p,lid.deltaPh)
            t = self.triangle( r, p, lid.deltaPh,1)
            dpg.draw_triangle(t[0], t[1], t[2], color=filc1, fill=filc1, parent="RadarCan")
            #dpg.draw_triangle(t[0], t[1], t[2], color=filc1, fill=filc1)
        lid.Iplot=i2
   
    def updateRadar(self , lidar):
        print ( ' in GuiWin update Radar')
        filc= color=[100,250,128,100]
        center =(self.rGui_x/2, self.rGui_y/2)
        #with dpg.get_iit(label="Radar"):
        #with dpg.get_i
        dpg.set_value(self.ctr_text1," New TEXT")
       
        for i in range (0, 360):
            rx = 100  + i/3
            th1 = (i-0.5)*3.14/180
            th2 = (i+0.5)*3.14/180
            x1 = self.rGui_x/2+rx*cos (th1)
            y1 = self.rGui_x/2+rx* sin(th1)
            x2 = self.rGui_x/2+rx*cos (th2)
            y2 = self.rGui_x/2+ rx* sin(th2)
            dpg.draw_triangle(center, (x1,y1), (x2,y2), color=[0,0,0,0], fill=filc, parent="Radar")


if __name__ == "__main__":
    RadarGui(
        '1',
        '2',
        on_change=None,
        on_cmds=None
    ).start()