##########################################
# William Legrand  & Vlad Dragan
# Gymnase de Nyon
# TM-Informatique Embarquée - 2025
##########################################
#
# Class to keep the information for a LiDAR system
#
import array

import numpy as np


class LiDAR():
    def __init__(self, name, ):
        self.name = name
        self.PX = 100  # default Lidar X position (in cm)
        self.PY = 100  # Y
        self.PZ = 100  # Z
        self.Ph0 = 0    # default value for the orizantal Ph angle
        self.Nph = 180  # defalt no of steps to measure in horizontal plane
        self.Nth = 90  # defalt no of steps to measure in verical plane
        self.DMAX = 1200  # max distance the Lidar can measure (in cm )

        # for alignment
        self.translate_X = 0
        self.translate_Y = 0

        self.rotate_P = 0

        # arrays to keep data measured in 2D scan
        self.R = None
        self.Ph = None

        # arrays used for the 3 scan
        self.X = None
        self.Y = None
        self.Z = None

        # arrays to store the 2D measurements transformed in CM
        # used in the alignment algorithm and graphical representation
        self.XA = None
        self.YA = None
        self.RA = None
        self.PhCM = None

        # arrays to store X & Y after the alignment - used to show
        # the results
        self.XAA = None
        self.YAA = None

        # arrays used for the  best shift and to find the rotation angle
        self.CF = None
        self.RAsI = None
        self.PhCMsI = None
        self.simulation = 0

    # add a new 2D measurement

    def add_2D(self, r, pg):
        p = pg*np.pi/180

        self.R[self.C2D] = r
        self.Ph[self.C2D] = p

        print("name=", self.name, " Pd=", pg, "P=", p)
        self.C2D = self.C2D+1
        ans = 0
        if (self.C2D % 10 == 0):
            ans = 1
        if (self.C2D == self.N2D):
            ans = 1
        return ans

    def clear(self):
        # reset alignment values
        self.rotate_P = 0
        self.translate_X = 0
        self.translate_Y = 0

    def calc_CM(self):
        # calculate CM and the perimeter
        sx = 0
        sy = 0
        sm = 0

        x0 = self.R[0] * np.cos(self.Ph[0])
        y0 = self.R[0] * np.sin(self.Ph[0])
        self.XAA[0] = x0
        self.YAA[0] = y0

        for i in range(1, self.C2D):
            x1 = self.R[i] * np.cos(self.Ph[i])
            y1 = self.R[i] * np.sin(self.Ph[i])
            self.XAA[i] = x1
            self.YAA[i] = y1
            dx = np.sqrt((x1-x0) * (x1-x0) + (y1-y0)*(y1-y0))
            sx = sx + 0.5*(x1+x0)*dx
            sy = sy+0.5*(y1+y0)*dx
            sm = sm + dx
            # print ( "i=",i,"x0=",x0, " y0=",y0 , " x1=", x1, "y1=", y1, "dx=",dx, "sm=",sm)
            x0 = x1
            y0 = y1

        mx = sx/sm
        my = sy/sm
        print("Lidar =", self.name, " XMC=", mx, " YMC=", my, "Perimeter=", sm)
        return mx, my

    def calc_coord_in_CM(self, mx, my):
        # calculate coordinates in the CM &
        #  the index for the max angle
        ix = 0
        vmin = 0
        for i in range(0, self.C2D):
            self.XA[i] = self.R[i] * np.cos(self.Ph[i]) - mx
            self.YA[i] = self.R[i] * np.sin(self.Ph[i]) - my
            self.RA[i] = np.sqrt(self.XA[i]*self.XA[i] + self.YA[i]*self.YA[i])
            self.PhCM[i] = np.arctan2(self.YA[i], self.XA[i])
            if (self.PhCM[i] < vmin):
                vmin = self.PhCM[i]
                ix = i
            # print("name=",self.name, "i=",i,"PhCM=", self.PhCM[i], "RA=", self.RA[i])

        # shift the coordinates to have the PhCM in increasing order

        print("shift =", ix)

        # aux arrays to store the shifted values
        RAs = np.zeros(self.C2D)
        PhCMs = np.zeros(self.C2D)

        for i in range(0, self.C2D):
            i2 = i + ix
            if (i2 >= self.C2D):
                i2 = i2 - self.C2D
            RAs[i] = self.RA[i2]
            PhCMs[i] = self.PhCM[i2]

        deltaP = 2*np.pi/(self.C2D+1)
        for i in range(0, self.C2D):
            xp = deltaP*(i - self.C2D/2)
            self.PhCMsI[i] = xp * 180/np.pi  # in degrees for graphics
            # interpolate R in CM on a uniform grid
            self.RAsI[i] = np.interp(xp, PhCMs, RAs)

    def rotate_and_CM(self):
        # rotate the data in CM with a rotation angle self.rotate_P and than
        # calculate again the CM
        sx = 0
        sy = 0
        sm = 0

        for i in range(0, self.C2D):
            x1 = self.R[i] * np.cos(self.Ph[i])  # + self.translate_X
            y1 = self.R[i] * np.sin(self.Ph[i])  # + self.translate_Y
            self.XAA[i] = x1*np.cos(self.rotate_P) - y1 * np.sin(self.rotate_P)
            self.YAA[i] = x1*np.sin(self.rotate_P) + y1 * np.cos(self.rotate_P)

        x0 = self.XAA[0]
        y0 = self.YAA[0]
        for i in range(1, self.C2D):
            x1 = self.XAA[i]
            y1 = self.YAA[i]
            d = np.sqrt((x1-x0) * (x1-x0) + (y1-y0)*(y1-y0))
            sx = sx + d * (x0+x1)*0.5
            sy = sy + d * (y0+y1)*0.5
            sm = sm + d
            x0 = x1
            y0 = y1

        mmx = sx/sm
        mmy = sy/sm

        print("name=", self.name, "mmx", mmx, "mmy", mmy)
        return mmx, mmy

    def translateRT(self):
        for i in range(0, self.C2D):
            self.XAA[i] = self.XAA[i] + self.translate_X
            self.YAA[i] = self.YAA[i] + self.translate_Y

    def rotate_and_translate(self):
        for i in range(0, self.C2D):
            x1 = self.R[i] * np.cos(self.Ph[i])
            y1 = self.R[i] * np.sin(self.Ph[i])
            x2 = x1*np.cos(self.rotate_P) - y1 * np.sin(self.rotate_P)
            y2 = x1*np.sin(self.rotate_P) + y1 * np.cos(self.rotate_P)
            self.XAA[i] = x2 + self.translate_X
            self.YAA[i] = y2 + self.translate_Y

    # init 2D scan ; allocate the arrays

    def init_2D(self, Nph):

        self.R = np.zeros(Nph)
        self.Ph = np.zeros(Nph)
        self.XA = np.zeros(Nph)
        self.YA = np.zeros(Nph)
        self.XAA = np.zeros(Nph)
        self.YAA = np.zeros(Nph)
        self.RA = np.zeros(Nph)
        self.PhCM = np.zeros(Nph)
        # self.RAs = np.zeros(Nph)
        self.RAsI = np.zeros(Nph)
        # self.PhCMs = np.zeros(Nph)
        self.PhCMsI = np.zeros(Nph)
        self.N2D = Nph
        self.C2D = 0

    # init the 3D scan
    def init_3D(self, N):
        self.X = np.zeros(N)
        self.Y = np.zeros(N)
        self.Z = np.zeros(N)
        self.N3D = N
        self.C3D = 0
    # add a new 3D scan measurement and
    # use the alignment parameters ( translation and rotation ) to
    # transform data

    def add_3d(self, r, thg, phg):
        th = thg*np.pi/180
        ph = phg*np.pi/180

        sint = np.sin(th)
        cost = np.cos(th)
        self.Z[self.C3D] = r * cost + self.PZ
        x1 = r * sint * np.cos(ph)  
        y1 = r * sint * np.sin(ph)  
        
        
        x2 = x1*np.cos(self.rotate_P) - y1*np.sin(self.rotate_P)
        y2 = x1*np.sin(self.rotate_P) + y1*np.cos(self.rotate_P)

        self.X[self.C3D] = x2 + self.translate_X
        self.Y[self.C3D] = y2 + self.translate_Y

        self.C3D = self.C3D+1

        # if ( self.C3D % 20 == 0) :
        #   print ( "Lidar", self.name, " Received =", self.C3D, " Total=", self.N3D)
        if (self.C3D == self.N3D):
            return 1
        else:
            return 0
