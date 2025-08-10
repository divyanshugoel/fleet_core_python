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
                keysAtNode.setdefault(nodeName, []).append([nodeName, robotType, str(outYaw), "footprint"])
                keysAtNode.setdefault(nodeName, []).append([nodeName, robotType, str(outYaw), "Normal"])
                keysAtNode.setdefault(nodeName, []).append([nodeName, robotType, str(outYaw), "Extended"])
                keysAtNode.setdefault(nodeName, []).append([nodeName, robotType, str(outYaw), "LoadedFootprint"])

            incomingYaws = self.mGraph.mNodeAdjacencyDict[nodeName]["incoming"]["yaw"]
            for inYaw in incomingYaws:
                keysAtNode.setdefault(nodeName, []).append([nodeName, robotType, str(inYaw), "footprint"])
                keysAtNode.setdefault(nodeName, []).append([nodeName, robotType, str(inYaw), "Normal"])
                keysAtNode.setdefault(nodeName, []).append([nodeName, robotType, str(inYaw), "Extended"])
                keysAtNode.setdefault(nodeName, []).append([nodeName, robotType, str(inYaw), "LoadedFootprint"])
                
        robotDimension = self.mParams[robotType]["robotDimension"]
        robotSafety = self.mParams[robotType]["robotSafety"]
        robotReducedSafety = self.mParams[robotType]["robotReducedSafety"]
        robotExtendedSafety = self.mParams[robotType]["robotExtendedSafety"]
        robotRadius = self.mParams[robotType]["robotRadius"]

        robotLoadedFootprint = self.mParams[robotType]["robotLoadedDimension"]

        robotShapes[robotType] = {}
        robotShapes[robotType]["Rotation"] = self.mtMakeRotatingShape(robotDimension, robotRadius)
        robotShapes[robotType]["RectangularRobotFootprint"] = self.mtMakeRectangularFootPrint(robotDimension, [0, 0, 0, 0])
        robotShapes[robotType]["RectangularNormalSafety"] = self.mtMakeRectangularFootPrint(robotDimension, robotSafety)
        robotShapes[robotType]["RectangularReducedSafety"] = self.mtMakeRectangularFootPrint(robotDimension, robotReducedSafety)
        robotShapes[robotType]["RectangularExtendedSafety"] = self.mtMakeRectangularFootPrint(robotDimension, robotExtendedSafety)
        robotShapes[robotType]["RectangularLoadedFootprint"] = self.mtMakeRectangularFootPrint(robotDimension, robotLoadedFootprint)

    tempFootPrintViolatedLib = {}
    tempFootPrintViolatedLib[("nodeA", "agentTypeA", "yawA", "safetyTypeA", "nodeB", "agentTypeB", "yawB", "safetyTypeB")] = "(Note A, Note B)"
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
                
                nodeA, agentTypeA, yawA, safetyTypeA = motionPair[0]
                nodeB, agentTypeB, yawB, safetyTypeB = motionPair[1]
                notesA, notesB = "(A: ", "B: )"

                if yawA == "Rotation":
                    shapeNode = robotShapes[agentTypeA]["Rotation"]
                    notesA = "(A: Rotation"
                else:
                    if safetyTypeA == "footprint" or nodeA in self.mParams["nodesWithNoSafety"] or node.mHasPredock:
                        shapeNode = robotShapes[agentTypeA]["RectangularRobotFootprint"]
                        notesA = "(A: Robot Footprint"
                    elif nodeA in self.mVariableNodeSafetyDict.keys():
                        agentTypeADimension = self.mParams[agentTypeA]["robotDimension"]
                        shapeNode = self.mtMakeRectangularFootPrint(agentTypeADimension, self.mVariableNodeSafetyDict[nodeA])
                        notesA = "(A: Robot Custom Node Safety"
                    elif nodeA in self.mParams["nodesWithReducedSafety"] or node.mType in {"charge", "chargeDock"}:
                        shapeNode = robotShapes[agentTypeA]["RectangularReducedSafety"]
                        notesA = "(A: Reduced Safety"
                    elif safetyTypeA == "Normal" or nodeA in self.mParams["nodesWithOnlyNormalSafety"]:
                        shapeNode = robotShapes[agentTypeA]["RectangularNormalSafety"]
                        notesA = "(A: Normal Safety"
                    elif safetyTypeA == "LoadedFootprint":
                        shapeNode = robotShapes[agentTypeA]["RectangularLoadedFootprint"]
                        notesA = "(A: Loaded Footprint"
                    else:
                        shapeNode = robotShapes[agentTypeA]["RectangularExtendedSafety"]
                        notesA = "(A: Extended Safety"

                if yawB == "Rotation":
                    shapeNeighbourNode = robotShapes[agentTypeB]["Rotation"]
                    notesB = "B: Rotation)"
                elif safetyTypeB == "LoadedFootprint":
                    shapeNeighbourNode = robotShapes[agentTypeB]["RectangularLoadedFootprint"]
                    notesB = "B: Loaded Footprint)"
                else:
                    shapeNeighbourNode = robotShapes[agentTypeB]["RectangularRobotFootprint"]
                    notesB = "B: Robot Footprint)"

                overlappingPos = self.mtShapelySeparable(motionPair[0], shapeNode, motionPair[1], shapeNeighbourNode)
                self.mFootPrintCheckedDict[motionPairCombinedTuple] = True
                
                if len(overlappingPos) != 0:
                    self.mFootPrintViolatedLib[motionPairCombinedTuple] = overlappingPos
                    tempFootPrintViolatedLib[motionPairCombinedTuple] = notesA + ", " + notesB

            checks+=1
    
    # Convert dictionary keys to strings
    stringKeyedDict = {str(key): value for key, value in tempFootPrintViolatedLib.items()}

    # Dump the dictionary to a JSON file
    with open('config/footPrintLib.json', 'w') as json_file:
        json.dump(stringKeyedDict, json_file, indent=4)
    return self.mFootPrintViolatedLib
