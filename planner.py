from math import exp

# Type of planner
POINT_PLANNER=0; TRAJECTORY_PLANNER=1


NUM_POINTS = 50

class planner:
    def __init__(self, type_):

        self.type=type_

    
    def plan(self, goalPoint=[-1.0, -1.0]):
        
        if self.type==POINT_PLANNER:
            return self.point_planner(goalPoint)
        
        elif self.type==TRAJECTORY_PLANNER:
            return self.trajectory_planner("sigmoid")


    def point_planner(self, goalPoint):
        x = goalPoint[0]
        y = goalPoint[1]
        return x, y

    # TODO Part 6: Implement the trajectories here
    def trajectory_planner(self, trajectory = "parabola"):
        path_plan = []
        if trajectory == "parabola":

            for i in range(NUM_POINTS):
                x = (1.5*i)/(NUM_POINTS - 1)
                y = x**2
                path_plan.append([x, y])
        elif trajectory == "sigmoid":
            for i in range(NUM_POINTS):
                x = (2.5*i)/(NUM_POINTS - 1)
                y = 2/(1+exp(-2 * x)) - 1
                path_plan.append([x, y])
        else:
            for i in range(NUM_POINTS):
                x = (1.5*i)/(NUM_POINTS - 1)
                y = x
                path_plan.append([x, y])

        return path_plan