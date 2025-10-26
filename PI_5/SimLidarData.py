##########################################
# William Legrand  & Vlad Dragan
# Gymnase de Nyon
# TM-Informatique Embarquée - 2025
##########################################
#
# A simple class to simulate the LiDAR reading
#

from math import cos, sin, sqrt
from shapely.geometry import LineString, Point, Polygon


class SimLidarData():
    def __init__(self):
        # define a simple polygon 
        # self.polygon = Polygon([(0, 50),(50,50),(50,0), (600, 0), (600, 400), (400, 400), (400, 250),(300, 250),(300,400),(200,350),(0,400)])
        # self.polygon = Polygon([(0, 0),(500,0),(500,500), (0, 500), (0,0) ])
        self.polygon = Polygon([(0, 50), (50, 50), (50, 0), (550, 0), (550, 50), (
            600, 50), (600, 300), (500, 400), (100, 400), (0, 300), (0, 50)])
        self.polygon_ext = LineString(list(self.polygon.exterior.coords))

    def ans(self, x0, y0, phi, the, D):                # simulate the lidar answer
        # x0,y0 position of the LiDAR 
        # phi, the the angles 
        # D the max distance the LiDAR can measure 
        point_det = Point(x0, y0)  # point for the detector
        point_max = Point(x0+D*cos(phi), y0+D*sin(phi))
        segment = LineString([point_det, point_max])
        intersections = self.polygon_ext.intersection(segment)
        # print( intersections)
        if intersections.is_empty:
            print(" In simulation NO intersection ")
            return D
        Dmin = D
        if (intersections.geom_type == 'Point'):
            Dmin = sqrt((x0-intersections.x)*(x0-intersections.x) +
                        (y0-intersections.y)*(y0-intersections.y))
        if (intersections.geom_type == 'MultiPoint'): # if multipoint take the one that is closer 
            for p in intersections.geoms:
                d = sqrt((x0-p.x)*(x0-p.x) + (y0-p.y)*(y0-p.y))
                if (d < Dmin):
                    Dmin = d
        qdis = Dmin/sin(the)

        return qdis
