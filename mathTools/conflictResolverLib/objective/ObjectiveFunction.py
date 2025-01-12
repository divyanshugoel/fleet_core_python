# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
    
def mtBuildObjectiveFunction(self: 'mtConflictResolver'):
    """Build objective function

    Returns:
        bool: True or False
    """
    tStart = time()
    linCostAgentTemp = []

    # weight for each agent's path
    for i in range(self.mNumAgents):
        linCostAgentTemp.append((self.mDecayWeight ** np.arange(0, len(self.mShortestPaths[i])).reshape(-1, 1)))

    # Use block before goal
    if self.mUseBlockBeforeGoal:
        for i in range(self.mNumAgents):
            for j in range(i + 1, self.mNumAgents):
                agentPath = self.mShortestPaths[i]
                agentCompetitorPath = self.mShortestPaths[j]

                goalSame = agentPath[-1] == agentCompetitorPath[-1]
                if goalSame:
                    if len(agentPath) > len(agentCompetitorPath):
                        linCostAgentTemp[i][-2] = -1000
                        linCostAgentTemp[i][-1] = -1000
                    elif len(agentCompetitorPath) > len(agentPath):
                        linCostAgentTemp[j][-2] = -1000
                        linCostAgentTemp[j][-1] = -1000     
                    
    # stack all costs
    self.mLinCost = np.vstack(linCostAgentTemp)    
    
    # keep a high weight of merging nodes
    if self.mMergeNodeWeight > 0:
        for node, childs in self.mPathNodeGraph.items():
            if len(childs) >= 2:
                indices = np.asarray(self.mUniquePathNodeDict[node], dtype=int)[:, 0]
                agents = np.asarray(self.mUniquePathNodeDict[node], dtype=int)[:, 1]
                value = np.asarray([[max(1, self.mMergeNodeWeight / (1 + self.mAgentNodeIndexDict[ida, node]))] for ida in agents])
                self.mLinCost[indices] = value

    # set weights for zone decision variables
    if len(self.mLinCost) != self.mNumDecisionVariables:
        self.mLinCost = np.vstack((self.mLinCost, 1*np.ones([self.mNumAgentZoneDecisionVariables, 1])))

    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Objective function build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mLinCost)}")
    
    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)
    return True
