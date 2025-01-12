# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
    
def mtBuildCollisionAvoidanceConstraints(self: 'mtConflictResolver'):
    """Build collision avoidance constraints

    Returns:
        bool: True or False
    """
    tStart = time()
    self.mACollisionAvoidance = np.zeros([len(self.mUniquePathNodeDict), 
                                          self.mNumDecisionVariables])
    i = 0
    for nodeName in self.mUniquePathNodeDict:
        indices = np.asarray(self.mUniquePathNodeDict[nodeName], dtype=int)[:, 0]
        self.mACollisionAvoidance[i][indices] = 1
        i += 1

    self.mBCollisionAvoidance = np.ones([len(self.mACollisionAvoidance), 1])
    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Collision constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mACollisionAvoidance)}")
    
    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)

    if len(self.mACollisionAvoidance) != 0:
        return True
    return False
