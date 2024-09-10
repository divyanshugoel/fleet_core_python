import numpy as np
import matplotlib.pyplot as plt

class SAT():
    def __init__(self, robotDimension, robotSafety):
        
        frontSafety, rearSafety, leftSafety, rightSafety = robotSafety
        self.mRobotShape = np.array([[robotDimension[0]/2 + frontSafety, 0],                        # right
                            [robotDimension[0]/2 + frontSafety, robotDimension[1]/2 + leftSafety],  # right top corner
                            [0, robotDimension[1]/2 + leftSafety],                                  # top
                            [-robotDimension[0]/2 - rearSafety, robotDimension[1]/2 + leftSafety],  # left top corner
                            [-robotDimension[0]/2 - rearSafety, 0],                                 # left
                            [-robotDimension[0]/2 - rearSafety, -robotDimension[1]/2 - rightSafety],# left bottom corner
                            [0, -robotDimension[1]/2 - rightSafety],                                # bottom
                            [robotDimension[0]/2 + frontSafety, -robotDimension[1]/2 - rightSafety] # right bottom corner
                            ]).T 
        
        radius = 0.3 #max(frontSafety+robotDimension[0]/2, rearSafety+robotDimension[0]/2, 
                    #leftSafety+robotDimension[1]/2, rightSafety+robotDimension[1]/2)/1.5
        
        self.mRobotShapeRotating = np.array([[radius, 0],                         # right
                                        [radius/np.sqrt(2), radius/np.sqrt(2)],   # right top corner
                                        [0, radius],                              # top
                                        [-radius/np.sqrt(2), radius/np.sqrt(2)],  # left top corner
                                        [-radius, 0],                             # left
                                        [-radius/np.sqrt(2), -radius/np.sqrt(2)], # left bottom corner
                                        [0, -radius],                             # bottom
                                        [radius/np.sqrt(2), -radius/np.sqrt(2)]   # right bottom corner
                                        ]).T
    
    def mtRotationMatrix(self, theta):
        return np.array([[np.cos(theta), -np.sin(theta)], 
                         [np.sin(theta), np.cos(theta)]])

    def checkCollision(self, rect1, rect2):
        
        xMin1, xMax1, yMin1, yMax1 = rect1
        xMin2, xMax2, yMin2, yMax2 = rect2
    
        if (xMin2 <= xMax1 and xMin1 <= xMax2) and (yMin2 <= yMax1 and yMin1 <= yMax2):
            return True
        
        return False 
    
    def test(self):
        shape1 = self.mRobotShape + np.array([[0], [0]])
        shape2 = self.mRobotShape + np.array([[-2], [2.0]]) 

        rotation1 = self.mtRotationMatrix(120*np.pi/180.0)
        shape1 = [[-47.89605167, -47.18363034, -47.6528653,  -48.36528663],
 [ 16.64719234,  17.24498482,  17.80419726,  17.20640478]] #rotation1 @ shape1 

        rotation2 = self.mtRotationMatrix(120*np.pi/180.0)
        shape2 = [[-46.85936867, -46.14694734, -46.6161823,  -47.32860363], 
                  [ 15.50252153,  16.10031401,  16.65952645,  16.06173397]]
#rotation2 @ shape2 

        rect1 = [min(shape1[0,:]), max(shape1[0,:]), min(shape1[1,:]), max(shape1[1,:])]
        rect2 = [min(shape2[0,:]), max(shape2[0,:]), min(shape2[1,:]), max(shape2[1,:])]
        
        print(self.checkCollision(rect1, rect2))
        # Plotting the rectangles
        fig, ax = plt.subplots()
        
        rect1_patch = plt.Polygon(shape1.T, closed=True, edgecolor='r', fill=None)
        rect2_patch = plt.Polygon(shape2.T, closed=True, edgecolor='b', fill=None)
        
        ax.add_patch(rect1_patch)
        ax.add_patch(rect2_patch)
        
        ax.set_xlim([-10, 10])
        ax.set_ylim([-10, 10])
        ax.set_aspect('equal', 'box')
        
        plt.grid(True)
        plt.show()

# Initialize the SAT class and test
sat = SAT([1.0, 1.0], [0.1, 0.8, 0.1, 0.6])
sat.test()
