# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
    
def mtBuildInitialBoundaryConstraints(self: 'mtConflictResolver'):
    """Build initial boundary constraints

    Returns:
        bool: True or False
    """
    tStart = time()
    
    # Pre-allocate mBInitialBoundary as a column vector of ones
    self.mBInitialBoundary = np.ones((self.mNumAgents, 1))
    
    # Pre-allocate mAInitialBoundary as a zero matrix with the appropriate size
    self.mAInitialBoundary = np.zeros((self.mNumAgents, self.mNumDecisionVariables))

    # Aptly set the element corresponding to the first node of each agent
    nAgents = 0
    for i in range(self.mNumAgents):
        self.mAInitialBoundary[i, nAgents] = 1
        nAgents += self.mNumDecisionVariablesPerAgent[i]

    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Boundary constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mAInitialBoundary)}")
    
    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)
    return True
