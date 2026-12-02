 
from mapUtilities import *
from a_star import *
import csv
 
POINT_PLANNER=0; TRAJECTORY_PLANNER=1
 
class planner:
    def __init__(self, type_, mapName="sim_house", heuristic="euclidean"):
 
        self.type = type_
        self.mapName = mapName
        self.heuristic = heuristic
 
    
    def plan(self, startPose, endPose):
        
        if self.type==POINT_PLANNER:
            return self.point_planner(endPose)
        
        elif self.type==TRAJECTORY_PLANNER:
            self.costMap=None
            self.initTrajectoryPlanner()
            return self.trajectory_planner(startPose, endPose)
 
 
    def point_planner(self, endPose):
        return endPose
 
    def initTrajectoryPlanner(self):
 
 
        # TODO PART 5 Create the cost-map, the laser_sig is 
        # the standard deviation for the gausiian for which
        # the mean is located on the occupant grid. 
 
        # Initialize the map using the specified map name
        self.m_utilites = mapManipulator(self.mapName, laser_sig=0.30)
 
        # Generate the cost map from the occupancy grid
        self.costMap = self.m_utilites.make_likelihood_field()
 
            # Treat unknown and occupied cells as non-traversable
        self.costMap[self.m_utilites.image_array < 240] = 1.0
 
 
    def trajectory_planner(self, startPoseCart, endPoseCart):
 
 
        # This is to convert the cartesian coordinates into the 
        # the pixel coordinates of the map image, remmember,
        # the cost-map is in pixels. You can by the way, convert the pixels
        # to the cartesian coordinates and work by that index, the a_star finds
        # the path regardless. 
        startPose=self.m_utilites.position_2_cell(startPoseCart)
        endPose=self.m_utilites.position_2_cell(endPoseCart)
 
        
        # TODO PART 5 convert the cell pixels into the cartesian coordinates
 
        # Generate the pixel path using A*
        pixelPath = search(self.costMap, startPose, endPose, self.heuristic)
 
        # Check whether a complete path was found
        if not pixelPath or pixelPath[-1] != endPose:
            print("No complete path found!")
            return None
 
        # Convert pixel coordinates into Cartesian coordinates
        Path = list(map(self.m_utilites.cell_2_position, pixelPath))
 
        # TODO PART 5 return the path as list of [x,y]
        out = [list(point) for point in Path]
 
        # Logging: save the planned x,y path so it can be plotted later
        with open(f"path_{self.heuristic}_{round(endPoseCart[0],1)}_{round(endPoseCart[1],1)}.csv", "w") as f:
            csv.writer(f).writerows([["x", "y"]] + out)
 
        return out
 
 
 
 
if __name__=="__main__":
 
    m_utilites=mapManipulator()
    
    map_likelihood=m_utilites.make_likelihood_field()
 
    # you can use this part of the code to test your 
    # search algorithm regardless of the ros2 hassles
    
 