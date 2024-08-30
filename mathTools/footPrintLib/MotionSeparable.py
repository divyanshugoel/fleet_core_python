# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from sklearn import svm
import numpy as np
from shapely.geometry import Polygon
import PolygonCollision
if TYPE_CHECKING:
    from mathTools.FootPrintViolateCheck import mtFootPrintViolateCheck

def mtShapelySeparable(self: 'mtFootPrintViolateCheck', motionOne, motionTwo):
    """Check if two straight/rotating motions collide or not

    Args:
        motionNamePair (list): Node0->Node1, Node2->Node3 

    Returns:
        list: Colliding positions and shapes
    """
    # Get start node of motions
    motionOneFromNode = self.mNodeObjectList[self.mNodeExistDict[motionOne[0]]]
    motionOneToNode = self.mNodeObjectList[self.mNodeExistDict[motionOne[1]]]
    
    # Get end node of motions
    motionTwoFromNode = self.mNodeObjectList[self.mNodeExistDict[motionTwo[0]]]
    motionTwoToNode = self.mNodeObjectList[self.mNodeExistDict[motionTwo[1]]]

    # If start and end node are same, then consider rotating motion
    # Otherwise take the angle made by the line joining the two nodes
    if motionOne[0] == motionOne[1]:
        if motionOne[2] == "R":
            rotatedShapeOne = self.mRobotShapeRotating
        else:
            rotationMatrixOne = self.rotationMatrix(np.radians(motionOne[2]))
            rotatedShapeOne = rotationMatrixOne @ self.mRobotShape 
    else:
        thetaOne = np.arctan2(motionOneToNode.mY - motionOneFromNode.mY, 
                              motionOneToNode.mX - motionOneFromNode.mX)
        rotationMatrixOne = self.rotationMatrix(thetaOne)
        rotatedShapeOne = rotationMatrixOne @ self.mRobotShape 

    if motionTwo[0] == motionTwo[1]:
        if motionTwo[2] == "R":
            rotatedShapeTwo = self.mRobotShapeRotating
        else:
            rotationMatrixTwo = self.rotationMatrix(np.radians(motionTwo[2]))
            rotatedShapeTwo = rotationMatrixTwo @ self.mRobotShape
    else:
        thetaTwo = np.arctan2(motionTwoToNode.mY - motionTwoFromNode.mY, 
                              motionTwoToNode.mX - motionTwoFromNode.mX)        
        rotationMatrixTwo = self.rotationMatrix(thetaTwo)
        rotatedShapeTwo = rotationMatrixTwo @ self.mRobotShape


    # sample points on the connecting line
    numPoints = 2
    motionOneX = np.linspace(motionOneFromNode.mX, motionOneToNode.mX, numPoints)
    motionOneY = np.linspace(motionOneFromNode.mY, motionOneToNode.mY, numPoints)

    motionTwoX = np.linspace(motionTwoFromNode.mX, motionTwoToNode.mX, numPoints)
    motionTwoY = np.linspace(motionTwoFromNode.mY, motionTwoToNode.mY, numPoints)

    motionOne = np.array([])
    motionTwo = np.array([])
    for cnt in range(numPoints):
        tempMotionOne = np.array([motionOneX[cnt], motionOneY[cnt]]).reshape(1, 2) + rotatedShapeOne.T
        tempMotionTwo = np.array([motionTwoX[cnt], motionTwoY[cnt]]).reshape(1, 2) + rotatedShapeTwo.T
        
        if motionOne.size == 0:
            motionOne = tempMotionOne
        else:
            motionOne = np.vstack((motionOne, tempMotionOne))
        
        if motionTwo.size == 0:
            motionTwo = tempMotionTwo
        else:
            motionTwo = np.vstack((motionTwo, tempMotionTwo))

    rectangle1 = Polygon(tempMotionOne)
    rectangle2 = Polygon(tempMotionTwo)
    footPrintOverlapped = rectangle1.intersects(rectangle2)
  
    tempOne = np.vstack((np.linspace(motionOneFromNode.mX, motionOneToNode.mX, numPoints), 
                            np.linspace(motionOneFromNode.mY, motionOneToNode.mY, numPoints))).T
    tempTwo = np.vstack((np.linspace(motionTwoFromNode.mX, motionTwoToNode.mX, numPoints), 
                            np.linspace(motionTwoFromNode.mY, motionTwoToNode.mY, numPoints))).T
    if footPrintOverlapped:
        return [tempOne, tempTwo, rotatedShapeOne.T, rotatedShapeTwo.T]
    return []
