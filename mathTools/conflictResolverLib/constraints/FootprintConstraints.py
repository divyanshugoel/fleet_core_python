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
    def writeConstraint(constraints: 'set', agentIList, agentJList, nodeIName, nodeJName):
        for i in agentIList:
            for j in agentJList:
                if i == j:
                    continue
                if self.mtAlreadyReserved(nodeIName, i) and self.mtAlreadyReserved(nodeJName, j):
                    continue
                temp = self.mNumDecisionVariables * [0]
                temp[self.mAgentNodeIndexDict[i, nodeIName]] = 1
                temp[self.mAgentNodeIndexDict[j, nodeJName]] = 1
                constraints.add(tuple(temp))

    # Original footprint constraints
    tStart = time()
    constraintsSet = set()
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

        writeConstraint(constraintsSet, agentIList, agentJList, nodeIName, nodeJName)

    # Force footprint constraints
    for nodePair in self.mForcedFootPrintNodesSet:
        nodeIName, nodeJName = nodePair
        
        if nodeIName not in self.mUniquePathNodeDict or nodeJName not in self.mUniquePathNodeDict:
            continue
        agentIList = np.asarray(self.mUniquePathNodeDict[nodeIName], dtype=int)[:, 1]
        agentJList = np.asarray(self.mUniquePathNodeDict[nodeJName], dtype=int)[:, 1]
        for i in agentIList:
            for j in agentJList:
                if i != j:
                    constr = self.mNumDecisionVariables * [0]
                    constr[self.mAgentNodeIndexDict[i, nodeIName]] = 1
                    constr[self.mAgentNodeIndexDict[j, nodeJName]] = 1
                    constraintsSet.add(tuple(constr))


    if constraintsSet:
        # Convert the set of tuples back to a NumPy array
        constraints = np.array(list(constraintsSet))
        self.mAFootPrintConstraints = constraints
        self.mBFootPrintConstraints = np.ones((len(constraints), 1))

    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Footprint constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mAFootPrintConstraints)}")
    
    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)
    return len(self.mAFootPrintConstraints)
