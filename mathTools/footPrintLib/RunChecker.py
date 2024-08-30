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
    tStart = time()
    # Populate motion dictionary
    self.mNodeMotionDict = {}
    keysAtNode = {}
    for nodeName in self.mNodeExistDict:
        self.mNodeMotionDict[nodeName, nodeName, "R"] = True
        keysAtNode.setdefault(nodeName, []).append([nodeName, nodeName, "R"])

        outgoingYaws = self.mGraph.mNodeAdjacencyDict[nodeName]["outgoing"]["yaw"]
        for outYaw in outgoingYaws:
            self.mNodeMotionDict[nodeName, nodeName, outYaw] = True
            keysAtNode.setdefault(nodeName, []).append([nodeName, nodeName, outYaw])

        incomingYaws = self.mGraph.mNodeAdjacencyDict[nodeName]["incoming"]["yaw"]
        for inYaw in incomingYaws:
            self.mNodeMotionDict[nodeName, nodeName, inYaw] = True
            keysAtNode.setdefault(nodeName, []).append([nodeName, nodeName, inYaw])

    # Take a motion and check if neighbouring motions are violating or not
    checks = 0
    for node in self.mNodeObjectList:
        nodePos = np.array([node.mX, node.mY])
        neigbhouringNodeIndices = self.mGraph.mNodeQuadTree.query_ball_point(x=nodePos, r=8)
        motionsAtNode = keysAtNode[node.mName]
        for idx in neigbhouringNodeIndices:
            neighbourNode = self.mNodeObjectList[idx]
            motionsAtNeighbourNode = keysAtNode[neighbourNode.mName]
            
            for motionPair in itertools.product(motionsAtNode, motionsAtNeighbourNode):
                motionPairCombinedTuple = tuple(list(motionPair[0]) + list(motionPair[1]))
                if motionPairCombinedTuple in self.mFootPrintViolatedLib:
                    continue

                overlappingPos = self.mtShapelySeparable(motionPair[0], motionPair[1])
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