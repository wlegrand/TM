from math import cos, sin, sqrt
from shapely.geometry import LineString, Point, Polygon

class SimLidarData():
    def __init__(
        self
        ):

        self.polygon = Polygon([(0, 50),(50,50),(50,0), (600, 0), (600, 400), (400, 400), (400, 250),(300, 250),(300,400),(200,350),(0,400)])
        self.polygon_ext = LineString(list(self.polygon.exterior.coords))
    def ans ( self,x0, y0, phi, the, D):                # simulate the lidar answer 
        point_det =Point(x0,y0) # point for the detector
        point_max = Point(x0+D*cos(phi), y0+D*sin(phi))
        segment = LineString([point_det, point_max])
        intersections = self.polygon_ext.intersection(segment)
        #print( intersections)
        if intersections.is_empty:
            print ( " In simulation NO intersection ")
            return D
        Dmin=D
        if ( intersections.geom_type == 'Point' ):
            Dmin= sqrt((x0-intersections.x)*(x0-intersections.x) + (y0-intersections.y)*(y0-intersections.y))
        if ( intersections.geom_type == 'MultiPoint' ):
            for p in intersections.geoms:
                d= sqrt((x0-p.x)*(x0-p.x) + (y0-p.y)*(y0-p.y))
                if ( d< Dmin):
                    Dmin=d
        qdis = Dmin/sin(the)
      
        return qdis


if __name__ == "__main__":
   
    test = SimLidarData()
    N =180
    for i in range (0, N) :
        phi = i *3.1415 /(N)
        d =test.ans( 200,200,phi, 0, 12000)
        print ( 'i=',i , '  Phi=',phi*180/3.1415, 'd=',d)