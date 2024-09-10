# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
import itertools
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
    
def mtBuildFootPrintConstraints(self: 'mtConflictResolver'):
    """Build footprint constraints
    Returns:
        bool: True or False
    """
    tStart = time()
    
    constraints = []
    for motionPair in itertools.combinations(self.mNodeMotionDict.keys(), 2):
        if (motionPair[0] + motionPair[1] not in self.mFootPrintViolatedLib and
            motionPair[1] + motionPair[0] not in self.mFootPrintViolatedLib):
            continue
        
        agentIList = self.mNodeMotionDict[motionPair[0]]
        agentJList = self.mNodeMotionDict[motionPair[1]]

        nodeIName = motionPair[0][0]
        nodeJName = motionPair[1][0]
        
        if len(agentIList) == 1 and len(agentJList) == 1:
            if agentJList[0] == agentIList[0]:
                continue

        for i in agentIList:
            alreadyReservedCount = int(self.mtAlreadyReserved(nodeIName, i))
            tempRowOne = np.zeros(self.mNumDecisionVariables)
            tempRowOne[self.mAgentNodeIndexDict[i, nodeIName]] = 1
            for k in agentJList:
                if k != i:
                    tempRowOne[self.mAgentNodeIndexDict[k, nodeJName]] = 1
                    alreadyReservedCount += int(self.mtAlreadyReserved(nodeJName, k))
                if alreadyReservedCount >= 2:
                    break
            if alreadyReservedCount < 2:
                constraints.append(tempRowOne)

        for i in agentJList:
            alreadyReservedCount = int(self.mtAlreadyReserved(nodeJName, i))
            tempRowOne = np.zeros(self.mNumDecisionVariables)
            tempRowOne[self.mAgentNodeIndexDict[i, nodeJName]] = 1
            for k in agentIList:
                if k != i:
                    tempRowOne[self.mAgentNodeIndexDict[k, nodeIName]] = 1
                    alreadyReservedCount += int(self.mtAlreadyReserved(nodeIName, k))
                if alreadyReservedCount >= 2:
                    break
            if alreadyReservedCount < 2:
                constraints.append(tempRowOne)

    if constraints:
        self.mAFootPrintConstraints = np.vstack(constraints)
        self.mBFootPrintConstraints = np.ones((len(constraints), 1))
        success = True
    else:
        self.mAFootPrintConstraints = np.empty((0, self.mNumDecisionVariables))
        self.mBFootPrintConstraints = np.empty((0, 1))
        success = False

    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Footprint constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mAFootPrintConstraints)}")
    return success