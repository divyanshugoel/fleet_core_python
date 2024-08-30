# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
    
def mtBuildCyclicDeadlockAvoidanceConstraints(self: 'mtConflictResolver'):
    """Build cyclic deadlock avoidance constraints

    Returns:
        bool: True or False
    """
    tStart = time()
    self.mACyclicAvoidance = np.zeros([len(self.mCycles), 
                                          self.mNumDecisionVariables])
    self.mBCyclicAvoidance = np.zeros([len(self.mCycles), 1])

    i = 0
    for cycle in self.mCycles:
        for nodeName in cycle:
            self.mACyclicAvoidance[i][list(map(int, self.mUniquePathNodeDict[nodeName]))] = 1
        self.mBCyclicAvoidance[i][0] = len(cycle) - 1
        i += 1

    
    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Collision constraints build time: {round((tEnd-tStart) * 1000, 2)} ms")

    return True