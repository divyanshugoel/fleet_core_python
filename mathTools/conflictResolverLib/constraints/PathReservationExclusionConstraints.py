# Copyright 2024 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver

def mtIsSubPath(self: 'mtConflictResolver', path, subPath):
    """Checks if subPath is a sub path of path

    Returns:
        bool: True or False
    """

    for i, node in enumerate(path):
        try:
            j = subPath.index(node)
        except ValueError:
            continue
        
        for k in range(j, len(subPath)):
            if path[i] != subPath[k]:
                return False
            i += 1
            if(i == len(path)):
                return True
        
        return True
    
    return False


def mtBuildPathReservationExclusionConstraints(self: 'mtConflictResolver'):
    """Build path exclusion constraints

    Returns:
        bool: True or False
    """

    tStart = time()
    APathExclusionConstraints = []

    for paths in self.mForcedPathsList:

        path1 = paths[0]
        path2 = paths[1]

        for i in range(self.mNumAgents):
            for j in range(self.mNumAgents):
                if i == j:
                    continue

                globalPath1 = self.mGlobalPaths[i]
                globalPath2 = self.mGlobalPaths[j]

                if self.mtIsSubPath(globalPath1, path1) and self.mtIsSubPath(globalPath2, path2):

                    for node1 in path1:
                        for node2 in path2:
                            if (i, node1) in self.mAgentNodeIndexDict and (j, node2) in self.mAgentNodeIndexDict:
                                if self.mtAlreadyReserved(node1, i) and self.mtAlreadyReserved(node2, j):
                                    continue
                                constr = self.mNumDecisionVariables * [0]
                                constr[self.mAgentNodeIndexDict[i, node1]] = 1
                                constr[self.mAgentNodeIndexDict[j, node2]] = 1
                                APathExclusionConstraints.append(constr)



    
    bPathExclusionConstraints = len(APathExclusionConstraints) * [1]

    self.mAPathExclusionConstraints = np.array(APathExclusionConstraints)
    self.mBPathExclusionConstraints = np.array(bPathExclusionConstraints).reshape(-1, 1)

    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Path Reservation-Exclusion constraints build time: {round((tEnd - tStart) * 1000, 2)} s, Size path exclusion: {np.shape(self.mAPathExclusionConstraints)}")
    
    return len(APathExclusionConstraints)



