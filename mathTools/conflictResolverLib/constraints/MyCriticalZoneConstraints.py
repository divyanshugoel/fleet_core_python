# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
    
def mtBuildMyCriticalZoneConstraints(self: 'mtConflictResolver'):
    """Build critical zone constraints

    Returns:
        bool: True or False
    """
    tStart = time()
    ACriticalZoneConstraints = []
    for zoneName, zoneData in self.mZoneDict.items():
        if len(zoneData["agents"]) < 2:
            continue
        criticalNodes = list(zoneData["listOfNodeNames"])
        for i in range(len(criticalNodes) - 1):
            nodeName1 = criticalNodes[i]
            for j in range(i+1, len(criticalNodes)):
                nodeName2 = criticalNodes[j]
                if nodeName1 not in self.mUniquePathNodeDict.keys() or nodeName2 not in self.mUniquePathNodeDict.keys():
                    continue
                for varIndexI, agentI in self.mUniquePathNodeDict[nodeName1]:
                    for varIndexJ, agentJ in self.mUniquePathNodeDict[nodeName2]:
                        if agentI == agentJ:
                            continue
                        constr = self.mNumDecisionVariables * [0]
                        constr[varIndexI] = 1
                        constr[varIndexJ] = 1
                        ACriticalZoneConstraints.append(constr)
    
    bCriticalZoneConstraints = len(ACriticalZoneConstraints) * [1]

    self.mACriticalZoneConstraints = np.array(ACriticalZoneConstraints)
    self.mBCriticalZoneConstraints = np.array(bCriticalZoneConstraints).reshape(-1, 1)
    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"My Critical zone constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mACriticalZoneConstraints)}")


    return len(ACriticalZoneConstraints)    