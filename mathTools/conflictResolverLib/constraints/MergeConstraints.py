# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
    
def mtBuildMergeConstraints(self: 'mtConflictResolver'):
    """Build merge constraints

    Returns:
        bool: True or False
    """
    
    tStart = time()
    constraints = []
    indiciesToZero = []
    rowIndex = 0
    # print("---------------------------------------------------------------------")
    for i in range(self.mNumAgents):
        for j in range(self.mNumAgents):
            if i == j:
                continue
            
            agentEntryPoint, agentCompetitorEntryPoint, opposing = \
                self.mtGetMergingNodes(i, j)
            
            if opposing == -100:
                continue
        
            agentAlreadyReserved = self.mtAlreadyReserved(agentEntryPoint, i)
            agentCompetitorAlreadyReserved = self.mtAlreadyReserved(agentCompetitorEntryPoint, j)
            
            if agentAlreadyReserved and agentCompetitorAlreadyReserved:
                continue
            
            tempRow = np.zeros(self.mNumDecisionVariables)                
          
            if opposing == 0:
                if agentAlreadyReserved:
                    tempRow[self.mAgentNodeIndexDict[j, agentCompetitorEntryPoint]] = 1       
                    # print("Agent {} Node {} [Reserved] vs Agent {} Node {} [Zero]".format(agentEntryPoint, self.mListOfAgentIds[i], agentCompetitorEntryPoint, self.mListOfAgentIds[j])) 
                else:
                    tempRow[self.mAgentNodeIndexDict[i, agentEntryPoint]] = 1
                    # print("Agent {} Node {} [Zero] vs Agent {} Node {} [?]".format(agentEntryPoint, self.mListOfAgentIds[i], agentCompetitorEntryPoint, self.mListOfAgentIds[j]))
                indiciesToZero.append(rowIndex)
            
            if opposing == 1:
                if agentCompetitorAlreadyReserved:
                    # print("Agent {} Node {} [Zero] vs Agent {} Node {} [Reserved]".format(agentEntryPoint, self.mListOfAgentIds[i], agentCompetitorEntryPoint, self.mListOfAgentIds[j]))
                    tempRow[self.mAgentNodeIndexDict[i, agentEntryPoint]] = 1
                else:
                    tempRow[self.mAgentNodeIndexDict[j, agentCompetitorEntryPoint]] = 1
                    # print("Agent {} Node {} [?] vs Agent {} Node {} [Zero]".format(agentEntryPoint, self.mListOfAgentIds[i], agentCompetitorEntryPoint, self.mListOfAgentIds[j]))
                indiciesToZero.append(rowIndex)

            if opposing == -1:
                # print("Agent {}, {} Node {} [?] vs Agent {}, {} Node {} [?]".format(self.mListOfAgentIds[i], self.mListOfAgentTypes[i], agentEntryPoint, self.mListOfAgentIds[j], self.mListOfAgentTypes[j], agentCompetitorEntryPoint))
                tempRow[self.mAgentNodeIndexDict[i, agentEntryPoint]] = 1
                tempRow[self.mAgentNodeIndexDict[j, agentCompetitorEntryPoint]] = 1

            constraints.append(tempRow)
            rowIndex += 1
            
    if constraints:
        self.mAMergeConstraints = np.vstack(constraints)
        self.mBMergeConstraints = np.ones((len(self.mAMergeConstraints), 1))
        self.mBMergeConstraints[indiciesToZero] = 0
    
    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Merge constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mAMergeConstraints)}")   
    
    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)

    if len(self.mAMergeConstraints) != 0:
        return True
    return False
