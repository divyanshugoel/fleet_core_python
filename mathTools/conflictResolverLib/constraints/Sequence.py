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
    
    # Pre-allocate the A-matrix for necessary sequence constraints
    self.mASequence = np.zeros([int(np.sum(np.maximum(np.ones(self.mNumAgents), 
                            self.mNumDecisionVariablesPerAgent - np.ones(self.mNumAgents)))), 
                            self.mNumDecisionVariables])
    
    # Tracks the index of each agent's node within the vector of decision variables
    k = 0

    # Tracks for the agent we have to put sequence constraints
    agentIndex = 0

    # This loop is simply putting +1, -1 at each apt rows
    for i in range(len(self.mASequence)):
        
        # Here if the agent has only one node, we do not want the pattern of +1, -1
        if self.mNumDecisionVariablesPerAgent[agentIndex] == 1:
            self.mASequence[i][k] = 0
            agentIndex += 1
            k += 1
            continue
        
        self.mASequence[i][k] = 1
        self.mASequence[i][k+1] = -1
        k += 1

        # We want to move to the next agent
        if k == np.sum(self.mNumDecisionVariablesPerAgent[:agentIndex+1]) - 1:
            k += 1
            agentIndex += 1

    # Force sequence constraints
    constraints = []
    for key, value in self.mForceSequenceNodes.items():
        agentId = key[2]
        nodeAfterRotation = key[0]
        rotationNode = key[1]

        tempRow = np.zeros([1, self.mNumDecisionVariables])
        tempRow[0][self.mAgentNodeIndexDict[agentId, rotationNode]] = -1
        tempRow[0][self.mAgentNodeIndexDict[agentId, nodeAfterRotation]] = 1
        constraints.append(tempRow)

    # Stack the necessary sequence constraints and force sequence constraints
    if constraints:
        self.mASequence = np.vstack((self.mASequence, *constraints))

    self.mBSequence = np.zeros([len(self.mASequence), 1])

    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Sequence constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mASequence)}")

    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)
    return True
