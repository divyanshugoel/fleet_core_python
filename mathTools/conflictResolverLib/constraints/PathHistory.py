# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
import scipy as sp
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
    
def mtBuildPathHistoryConstraints(self: 'mtConflictResolver'):
    """Build path history constraints

    Returns:
        bool: True or False
    """
    tStart = time()

    # Collect all blocks first
    blocks = [np.ones((1, nAgent)) for nAgent in self.mNumDecisionVariablesPerAgent]
    
    # Build the block diagonal matrix once
    self.mAPathHistory = sp.linalg.block_diag(*blocks)

    if len(self.mAPathHistory[0]) != self.mNumDecisionVariables:
        zerosBlock = np.zeros([len(self.mAPathHistory), self.mNumDecisionVariables - len(self.mAPathHistory[0])])
        self.mAPathHistory = np.hstack((self.mAPathHistory, zerosBlock))
    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Path history constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mAPathHistory)}")

    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)    
    return True
