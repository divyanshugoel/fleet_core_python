# Copyright 2024 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import datetime
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver

def mtIsSubPath(self: 'mtConflictResolver', path, subPath):
    """Checks if subPath is a sub path of path

    Returns:
        bool: True or False
    """
    for i, node in enumerate(path):

        if node == subPath[0]:
            for j in range(len(subPath)):
                if i >= len(path):
                    return False
                if path[i] != subPath[j]:
                    return False
                i += 1
            return True
    return False
            


def mtBuildPathReservationExclusionConstraints(self: 'mtConflictResolver'):
    """Build path exclusion constraints

    Returns:
        bool: True or False
    """

    tStart = time()
    APathExclusionConstraints = []
    
    for k, paths in enumerate(self.mForcedPathsList):

        path1 = paths[0]
        path2 = paths[1]

        for i in range(self.mNumAgents):
            globalHybridPath1 = self.mGlobalHybridPaths[i]
            if path1[0] not in globalHybridPath1:
                continue
            for j in range(self.mNumAgents):
                globalHybridPath2 = self.mGlobalHybridPaths[j]
                if i == j:
                    continue
                if path2[0] not in globalHybridPath2:
                    continue

                if self.mtIsSubPath(globalHybridPath1, path1) and self.mtIsSubPath(globalHybridPath2, path2):
                    for node1 in path1:
                        for node2 in path2:
                            # if (i, node1) in self.mAgentNodeIndexDict and (j, node2) in self.mAgentNodeIndexDict:
                            #     if self.mtAlreadyReserved(node1, i) and self.mtAlreadyReserved(node2, j):
                            #         continue
                            #     constr = self.mNumDecisionVariables * [0]
                            #     constr[self.mAgentNodeIndexDict[i, node1]] = 1
                            #     constr[self.mAgentNodeIndexDict[j, node2]] = 1
                            #     APathExclusionConstraints.append(constr)

                            isZone1 = (node1[0] == 'Z')
                            isZone2 = (node2[0] == 'Z')
                            varIndex1 = -1
                            varIndex2 = -1

                            if isZone1 and (i, node1) in self.mAgentZoneIndexDict:
                                varIndex1 = self.mAgentZoneIndexDict[i, node1]
                            elif (i, node1) in self.mAgentNodeIndexDict:
                                varIndex1 = self.mAgentNodeIndexDict[i, node1]
                            
                            if isZone2 and (j, node2) in self.mAgentZoneIndexDict:
                                varIndex2 = self.mAgentZoneIndexDict[j, node2]
                            elif (j, node2) in self.mAgentNodeIndexDict:
                                varIndex2 = self.mAgentNodeIndexDict[j, node2]
                            
                            
                            if (varIndex1 == -1 or varIndex2 == -1):
                                continue

                            constr = self.mNumDecisionVariables * [0]
                            constr[varIndex1] = 1
                            constr[varIndex2] = 1

                            APathExclusionConstraints.append(constr)

    bPathExclusionConstraints = len(APathExclusionConstraints) * [1]

    self.mAPathExclusionConstraints = np.array(APathExclusionConstraints)
    self.mBPathExclusionConstraints = np.array(bPathExclusionConstraints).reshape(-1, 1)

    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Path Reservation-Exclusion constraints build time: {round((tEnd - tStart) * 1000, 2)} ms, Size path exclusion: {np.shape(self.mAPathExclusionConstraints)}")
    
    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)
    return len(APathExclusionConstraints)



