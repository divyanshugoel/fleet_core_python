# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
    
def mtBuildBidirectionalConstraints(self: 'mtConflictResolver'):
    """Build bidirectional constraints

    Returns:
        bool: True or False
    """
    tStart = time()

    constraints = []
    rowIndex = 0
    
    for i in range(self.mNumAgents):
        for j in range(self.mNumAgents):
            
            if i == j:
                continue

            agentPath = self.mShortestPathsNames[i]
            agentCompetitorPath = self.mShortestPathsNames[j]
         
            commonFlow, opposing = self.mtGetOpposingPath(agentPath, agentCompetitorPath)
            if opposing == -100:
                continue

            agentEntryPoint = commonFlow[0]
            agentCompetitorEntryPoint = commonFlow[-1]

            agentAlreadyReserved = self.mtAlreadyReserved(agentEntryPoint, i)
            agentCompetitorAlreadyReserved = self.mtAlreadyReserved(agentCompetitorEntryPoint, j)
            
            if agentAlreadyReserved and agentCompetitorAlreadyReserved:
                continue
            
            tempRow = np.zeros(self.mNumDecisionVariables)                
            tempRow[self.mAgentNodeIndexDict[i, agentEntryPoint]] = 1
            tempRow[self.mAgentNodeIndexDict[j, agentCompetitorEntryPoint]] = 1
            
            constraints.append(tempRow)
            rowIndex += 1

    if constraints:
        self.mABidirectionalConstraints = np.vstack(constraints)
        self.mBBidirectionalConstraints = np.ones((len(self.mABidirectionalConstraints), 1))

    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Bidirectional constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mABidirectionalConstraints)}")

    return len(self.mABidirectionalConstraints) != 0
