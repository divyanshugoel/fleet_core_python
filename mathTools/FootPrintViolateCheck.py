# Copyright 2022 Addverb Technologies.
import numpy as np

class mtFootPrintViolateCheck():
    def __init__(self, graph, params, nodeSafety):
        
        self.mParams = params
        self.mRobotTypes = self.mParams["robotTypes"]
        
        self.mGraph = graph
        self.mNodeExistDict = self.mGraph.mNodeExistDict
        self.mEdgeExistDict = self.mGraph.mEdgeExistDict
        self.mNodeObjectList = self.mGraph.mNodeObjectList
        self.mNodeAdjacencyDict = self.mGraph.mNodeAdjacencyDict

        self.mVariableNodeSafetyDict = nodeSafety

        self.mFootPrintCheckedDict = {}
        self.mFootPrintViolatedLib = {}
        self.mNodeMotionDict = {}
        self.mMergeNodeLib = {}
        
    def mtMakeRectangularFootPrint(self, robotDimension, robotSafety):
        frontSafety, rearSafety, leftSafety, rightSafety = robotSafety
        if len(robotDimension)== 2:

            robotShape = np.array([                       
                                [robotDimension[0]/2 + frontSafety, robotDimension[1]/2 + rightSafety],  # right top corner
                                [-robotDimension[0]/2 - rearSafety, robotDimension[1]/2 + rightSafety],  # right bottom corner
                                [-robotDimension[0]/2 - rearSafety, -robotDimension[1]/2 - leftSafety],# left bottom corner
                                [robotDimension[0]/2 + frontSafety, -robotDimension[1]/2 - leftSafety] # left top corner
                                ]).T
        if len(robotDimension)== 4:

            robotShape = np.array([                       
                                [robotDimension[0]/2 + frontSafety, robotDimension[3]/2 + rightSafety],  # right top corner
                                [-robotDimension[1]/2 - rearSafety, robotDimension[3]/2 + rightSafety],  # right bottom corner
                                [-robotDimension[1]/2 - rearSafety, -robotDimension[2]/2 - leftSafety],# left bottom corner
                                [robotDimension[0]/2 + frontSafety, -robotDimension[2]/2 - leftSafety] # left top corner
                                ]).T
        return robotShape
    
    def mtMakeRotatingShape(self, robotDimension, robotRadius):
        radius = robotRadius
        if radius <= 0:
            if len(robotDimension) == 2:
                radius = np.sqrt(robotDimension[0]**2 + robotDimension[1]**2)/2
            if len(robotDimension) == 4:
                radius = np.sqrt((robotDimension[0]+robotDimension[1])**2 + (robotDimension[2]+robotDimension[3])**2)/2

        robotShapeRotating = np.array([[radius, 0],                         # right
                                        [radius/np.sqrt(2), radius/np.sqrt(2)],   # right top corner
                                        [0, radius],                              # top
                                        [-radius/np.sqrt(2), radius/np.sqrt(2)],  # left top corner
                                        [-radius, 0],                             # left
                                        [-radius/np.sqrt(2), -radius/np.sqrt(2)], # left bottom corner
                                        [0, -radius],                             # bottom
                                        [radius/np.sqrt(2), -radius/np.sqrt(2)]   # right bottom corner
                                        ]).T
        return robotShapeRotating
    
    def mtRotationMatrix(self, theta):
        return np.array([[np.cos(theta), -np.sin(theta)], 
                         [np.sin(theta), np.cos(theta)]])
    
    from .footPrintLib.MotionSeparable import mtShapelySeparable
    from .footPrintLib.RunChecker import mtRunShapelyChecker
    
    