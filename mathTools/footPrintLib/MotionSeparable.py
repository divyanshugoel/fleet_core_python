# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from sklearn import svm
import numpy as np
from shapely.geometry import Polygon
import PolygonCollision
if TYPE_CHECKING:
    from mathTools.FootPrintViolateCheck import mtFootPrintViolateCheck

def mtShapelySeparable(self: 'mtFootPrintViolateCheck', motionOne, motionTwo):
    """Check if two nodes with a footprint collides 

    Args:
        motionNamePair (list): Node0->Node1, Node2->Node3 

    Returns:
        list: Colliding positions and shapes
    """
    # Get start node of motions
    motionOneNode = self.mNodeObjectList[self.mNodeExistDict[motionOne[0]]]
    
    # Get end node of motions
    motionTwoNode = self.mNodeObjectList[self.mNodeExistDict[motionTwo[0]]]

    if motionOne[2] == "R":
        rotatedShapeOne = self.mRobotShapeRotating
    else:
        rotationMatrixOne = self.rotationMatrix(np.radians(float(motionOne[2])))
        rotatedShapeOne = rotationMatrixOne @ self.mRobotShape 

    if motionTwo[2] == "R":
        rotatedShapeTwo = self.mRobotShapeRotating
    else:
        rotationMatrixTwo = self.rotationMatrix(np.radians(float(motionTwo[2])))
        rotatedShapeTwo = rotationMatrixTwo @ self.mRobotShape

    motionOnePos = np.array([[motionOneNode.mX, motionOneNode.mY]])
    motionTwoPos = np.array([[motionTwoNode.mX, motionTwoNode.mY]])

    tempMotionOne = motionOnePos + rotatedShapeOne.T
    tempMotionTwo = motionTwoPos + rotatedShapeTwo.T

    rectangle1 = Polygon(tempMotionOne)
    rectangle2 = Polygon(tempMotionTwo)
    footPrintOverlapped = rectangle1.intersects(rectangle2)
  
    if footPrintOverlapped:
        return [motionOnePos , motionTwoPos, rotatedShapeOne.T, rotatedShapeTwo.T]
    return []
