# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from sklearn import svm
import numpy as np
from shapely.geometry import Polygon
import PolygonCollision
if TYPE_CHECKING:
    from mathTools.FootPrintViolateCheck import mtFootPrintViolateCheck

def mtShapelySeparable(self: 'mtFootPrintViolateCheck', motionOne, shapeOne, motionTwo, shapeTwo):
    """Check if two nodes with a footprint collides 

    Args:
        motionNamePair (list): Node0->Node1, Node2->Node3 

    Returns:
        list: Colliding positions and shapes
    """

    motionOneNode = self.mNodeObjectList[self.mNodeExistDict[motionOne[0]]]
    motionTwoNode = self.mNodeObjectList[self.mNodeExistDict[motionTwo[0]]]

    if motionOne[2] != "Rotation":
        rotationMatrixOne = self.mtRotationMatrix(np.radians(float(motionOne[2])))
        rotatedShapeOne = rotationMatrixOne @ shapeOne
    else:
        rotatedShapeOne = shapeOne

    if motionTwo[2] != "Rotation":
        rotationMatrixTwo = self.mtRotationMatrix(np.radians(float(motionTwo[2])))
        rotatedShapeTwo = rotationMatrixTwo @ shapeTwo
    else:
        rotatedShapeTwo = shapeTwo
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
