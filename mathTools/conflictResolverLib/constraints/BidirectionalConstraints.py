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
    for i in range(self.mNumAgents):
        for j in range(self.mNumAgents):
            
            if i == j:
                continue

            # Get each agent's path
            agentPath = self.mShortestPathsNames[i]
            agentCompetitorPath = self.mShortestPathsNames[j]
         
            # Get common nodes and whether the agents are coming towards each other
            commonFlow, opposing = self.mtGetOpposingPath(agentPath, agentCompetitorPath)
            
            # Continue if they are not opposing
            if opposing == -100:
                continue

            # Obtain the entry nodes of each agent
            agentEntryPoint = commonFlow[0]
            agentCompetitorEntryPoint = commonFlow[-1]

            # Check if they have already reserved those nodes
            agentAlreadyReserved = self.mtAlreadyReserved(agentEntryPoint, i)
            agentCompetitorAlreadyReserved = self.mtAlreadyReserved(agentCompetitorEntryPoint, j)
            
            # Continue if both have reserved the nodes already
            if agentAlreadyReserved and agentCompetitorAlreadyReserved:
                continue
            
            # Otherwise add constraints
            tempRow = np.zeros(self.mNumDecisionVariables)                
            tempRow[self.mAgentNodeIndexDict[i, agentEntryPoint]] = 1
            tempRow[self.mAgentNodeIndexDict[j, agentCompetitorEntryPoint]] = 1
            
            constraints.append(tempRow)

    if constraints:
        self.mABidirectionalConstraints = np.vstack(constraints)
        self.mBBidirectionalConstraints = np.ones((len(self.mABidirectionalConstraints), 1))

    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Bidirectional constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mABidirectionalConstraints)}")

    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)
    return len(self.mABidirectionalConstraints) != 0
