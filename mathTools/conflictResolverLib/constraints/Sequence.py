# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
    
def mtBuildSequenceConstraints(self: 'mtConflictResolver'):
    """Build sequence constraints

    Returns:
        bool: True or False
    """
    tStart = time()
    self.mASequence = np.zeros([int(np.sum(np.maximum(np.ones(self.mNumAgents), 
                            self.mNumDecisionVariablesPerAgent - np.ones(self.mNumAgents)))), 
                            self.mNumDecisionVariables])
    
    k = 0
    agentIndex = 0
    for i in range(len(self.mASequence)):
        if self.mNumDecisionVariablesPerAgent[agentIndex] == 1:
            self.mASequence[i][k] = 0
            agentIndex += 1
            k += 1
            continue
        
        self.mASequence[i][k] = 1
        self.mASequence[i][k+1] = -1
        k += 1

        if k == np.sum(self.mNumDecisionVariablesPerAgent[:agentIndex+1]) - 1:
            k += 1
            agentIndex += 1

    constraints = []
    for key, value in self.mForceSequenceNodes.items():
        agentId = key[2]
        node = key[0]
        succNode = key[1]

        tempRow = np.zeros([1, self.mNumDecisionVariables])
        tempRow[0][self.mAgentNodeIndexDict[agentId, node]] = 1
        tempRow[0][self.mAgentNodeIndexDict[agentId, succNode]] = -1
        constraints.append(tempRow)

    if constraints:
        # tempMatrix = np.vstack(constraints)
        self.mASequence = np.vstack((self.mASequence, *constraints))

    self.mBSequence = np.zeros([len(self.mASequence), 1])

    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Sequence constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mASequence)}")
    return True
