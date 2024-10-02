# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
import itertools
import copy
import json  # Import json module
import random

if TYPE_CHECKING:
    from mathTools.FootPrintViolateCheck import mtFootPrintViolateCheck

def mtRunShapelyChecker(self: 'mtFootPrintViolateCheck'):
    """Initialize variables and run footprint
    """
    # Populate motion dictionary
    keysAtNode = {}
    robotShapes = {}
    for robotIdx, robotType in enumerate(self.mRobotTypes):
        for nodeName in self.mNodeExistDict:
            keysAtNode.setdefault(nodeName, []).append([nodeName, robotType, "Rotation", "Normal"])

            outgoingYaws = self.mGraph.mNodeAdjacencyDict[nodeName]["outgoing"]["yaw"]
            for outYaw in outgoingYaws:
                keysAtNode.setdefault(nodeName, []).append([nodeName, robotType, str(outYaw), "Normal"])
                keysAtNode.setdefault(nodeName, []).append([nodeName, robotType, str(outYaw), "Extended"])

            incomingYaws = self.mGraph.mNodeAdjacencyDict[nodeName]["incoming"]["yaw"]
            for inYaw in incomingYaws:
                keysAtNode.setdefault(nodeName, []).append([nodeName, robotType, str(inYaw), "Normal"])
                keysAtNode.setdefault(nodeName, []).append([nodeName, robotType, str(inYaw), "Extended"])
                
        robotDimension = self.mParams[robotType]["robotDimension"]
        robotSafety = self.mParams[robotType]["robotSafety"]
        robotExtendedSafety = self.mParams[robotType]["robotExtendedSafety"]
        robotRadius = self.mParams[robotType]["robotRadius"]
        robotShapes[robotType] = {}
        robotShapes[robotType]["Rotation"] = self.mtMakeRotatingShape(robotDimension, robotRadius)
        robotShapes[robotType]["Rectangular"] = self.mtMakeRectangularFootPrint(robotDimension, robotSafety)
        robotShapes[robotType]["RectangularExtended"] = self.mtMakeRectangularFootPrint(robotDimension, robotExtendedSafety)

    # Take a motion and check if neighbouring motions are violating or not
    checks = 0
    for node in self.mNodeObjectList:
        nodePos = np.array([node.mX, node.mY])
        neigbhouringNodeIndices = self.mGraph.mNodeQuadTree.query_ball_point(x=nodePos, r=7)
        motionsAtNode = keysAtNode[node.mName]
        for idx in neigbhouringNodeIndices:
            neighbourNode = self.mNodeObjectList[idx]
            motionsAtNeighbourNode = keysAtNode[neighbourNode.mName]
            
            if neighbourNode.mName == node.mName:
                continue

            for motionPair in itertools.product(motionsAtNode, motionsAtNeighbourNode):
                motionPairCombinedTuple = tuple(list(motionPair[0]) + list(motionPair[1]))
                if motionPairCombinedTuple in self.mFootPrintViolatedLib:
                    continue
                
                if motionPair[0][2] == "Rotation":
                    shapeNode = robotShapes[motionPair[0][1]]["Rotation"]
                else:
                    if motionPair[0][3] == "Normal" or motionPair[0][0] in self.mParams["nodesWithOnlyNormalSafety"]:
                        shapeNode = robotShapes[motionPair[0][1]]["Rectangular"]
                    else:
                        shapeNode = robotShapes[motionPair[0][1]]["RectangularExtended"]

                if motionPair[1][2] == "Rotation":
                    shapeNeighbourNode = robotShapes[motionPair[1][1]]["Rotation"]
                else:
                    if motionPair[1][3] == "Normal" or motionPair[1][0] in self.mParams["nodesWithOnlyNormalSafety"]:
                        shapeNeighbourNode = robotShapes[motionPair[1][1]]["Rectangular"]
                    else:
                        shapeNeighbourNode = robotShapes[motionPair[1][1]]["RectangularExtended"]

                overlappingPos = self.mtShapelySeparable(motionPair[0], shapeNode, motionPair[1], shapeNeighbourNode)
                self.mFootPrintCheckedDict[motionPairCombinedTuple] = True
                
                if len(overlappingPos) != 0:
                    self.mFootPrintViolatedLib[motionPairCombinedTuple] = overlappingPos

            checks+=1
    
    # Convert dictionary keys to strings
    stringKeyedDict = {str(key): True for key, value in self.mFootPrintViolatedLib.items()}

    # Dump the dictionary to a JSON file
    with open('footPrintLib.json', 'w') as json_file:
        json.dump(stringKeyedDict, json_file, indent=4)
    return self.mFootPrintViolatedLib