import array

import numpy as np

class LiDAR():
   def __init__(
            self,
            name,
            ):
      self.name = name
      self.PX = 100
      self.PY = 100
      self.PZ = 100
      self.Ph0 =0
      self.Nph =180
      self.Nth = 90
      self.DMAX=1200

      self.translate_X =0
      self.translate_Y =0 

      self.Ncal=0
      self.NcalMAX = 400
      self.Iplot=0
      self.deltaPh =2
   
      self.Rcal=array.array('f',(0 for i in range(0,self.NcalMAX)))
      self.Thcal= array.array('f',(0 for i in range(0,self.NcalMAX)))

      self.X = None
      self.Y = None
      self.Z = None
   
      self.R = None
      self.Ph = None
   
   
   def add_calibration (self,radius , theta):
      self.Rcal[self.Ncal] = radius
      self.Thcal[self.Ncal] = theta
      self.Ncal =self.Ncal+1

   def get_Ncal(self):
      return self.Ncal
    
   def add_2D( self, r, p ):
      self.R[self.C2D] =r
      self.Ph[self.C2D] =p
      self.C2D = self.C2D+1

   
   def init_2D(self, Nph):
      self.R = np.zeros(Nph)
      self.Ph = np.zeros(Nph)
      self.C2D =0

   def init_3D( self, N):
      self.X = np.zeros(N)
      self.Y = np.zeros(N)
      self.Z = np.zeros(N)
      self.N3D = N;
      self.C3D=0
   def add_3d (self, r, th, ph):

      self.Z[self.C3D]  =r *np.sin(3.14159/2-th) +self.PZ;
      self.X[self.C3D] = r *np.cos(3.14159/2-th) * np.cos(ph) +self.translate_X
      self.Y[self.C3D] = r *np.cos(3.14159/2- th) * np.sin(ph) +self.translate_Y
      #print ("add r=", r, 'th=',th, "x=",self.X[self.C3D], "z=", self.Z[self.C3D])
      self.C3D = self.C3D+1
      if ( self.C3D == self.N3D):
         return 1
      else :
         return 0
   
if __name__ == "__main__":
    l = LiDAR("cucu")
    print (l.name)
    print(l.get_Ncal())
