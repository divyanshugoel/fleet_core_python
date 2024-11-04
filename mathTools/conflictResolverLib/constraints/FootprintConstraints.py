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
                constraints.add(tuple(tempRowOne))

    def writeFlowConstraint(constraints: 'set', agentIList, agentJList, nodeIName, nodeJName, nodeKName, nodeLName):
        for i in agentIList:
            alreadyReservedCount = int(self.mtAlreadyReserved(nodeIName, i))
            tempRowOne = np.zeros(self.mNumDecisionVariables)
            tempRowOne[self.mAgentNodeIndexDict[i, nodeIName]] = 1
            for k in agentJList:
                pathJ = self.mShortestPathsNames[k]
                if k != i and  nodeLName in pathJ:
                    tempRowOne[self.mAgentNodeIndexDict[k, nodeJName]] = 1
                    alreadyReservedCount += int(self.mtAlreadyReserved(nodeJName, k))
                if alreadyReservedCount >= 2:
                    break
            pathI = self.mShortestPathsNames[i]
            if alreadyReservedCount < 2 and nodeKName in pathI:
                constraints.add(tuple(tempRowOne))
                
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
        writeConstraint(constraintsSet, agentJList, agentIList, nodeJName, nodeIName)

    # Force footprint constraints
    for nodePair in self.mForceFootPrintNodesSet:
        nodeIName, nodeJName, nodeKName, nodeLName = nodePair
        
        if nodeIName not in self.mUniquePathNodeDict or nodeJName not in self.mUniquePathNodeDict:
            continue
        
        agentIList = np.asarray(self.mUniquePathNodeDict[nodeIName], dtype=int)[:, 1]
        agentJList = np.asarray(self.mUniquePathNodeDict[nodeJName], dtype=int)[:, 1]
        if nodeKName == 'None':
            writeConstraint(constraintsSet, agentIList, agentJList, nodeIName, nodeJName)
            writeConstraint(constraintsSet, agentJList, agentIList, nodeJName, nodeIName)
        else:
            writeFlowConstraint(constraintsSet, agentIList, agentJList, nodeIName, nodeJName, nodeKName, nodeLName)            
            

    if constraintsSet:
        # Convert the set of tuples back to a NumPy array
        constraints = np.array(list(constraintsSet))
        self.mAFootPrintConstraints = constraints
        self.mBFootPrintConstraints = np.ones((len(constraints), 1))

    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Footprint constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mAFootPrintConstraints)}")
    return len(self.mAFootPrintConstraints)
