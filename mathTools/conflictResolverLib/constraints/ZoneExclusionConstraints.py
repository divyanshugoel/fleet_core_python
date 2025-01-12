# Copyright 2024 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver

def mtBuildZoneExclusionConstraints(self: 'mtConflictResolver'):
    """Build zone exclusion constraints

    Returns:
        bool: True or False
    """
    tStart = time()
    AZoneExclusionConstraints = []
    for zoneName, zoneData in self.mZoneDict.items():
        constr = self.mNumDecisionVariables * [0]
        for i, id in enumerate(self.mListOfAgentIds):
            if (i, zoneName) not in self.mAgentZoneIndexDict:
                continue
            constr[self.mAgentZoneIndexDict[i, zoneName]] = 1
        AZoneExclusionConstraints.append(constr)
    
    # Forced-Zones Constraints
    for zonePair in self.mForcedZonesSet:
        zoneName1 = zonePair[0]
        zoneName2 = zonePair[1]
        if zoneName1 not in self.mZoneDict.keys() or zoneName2 not in self.mZoneDict.keys():
            continue
        zone1Agents = self.mZoneDict[zoneName1]['agents']
        zone2Agents = self.mZoneDict[zoneName2]['agents']

        for i in zone1Agents:
            for j in zone2Agents:
                if i == j:
                    continue

                constr = self.mNumDecisionVariables * [0]
                constr[self.mAgentZoneIndexDict[i, zoneName1]] = 1
                constr[self.mAgentZoneIndexDict[j, zoneName2]] = 1
                AZoneExclusionConstraints.append(constr)

    
    bZoneExclusionConstraints = len(AZoneExclusionConstraints) * [1]

    self.mAZoneExclusionConstraints = np.array(AZoneExclusionConstraints)
    self.mBZoneExclusionConstraints = np.array(bZoneExclusionConstraints).reshape(-1, 1)
    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Zone Exclusion constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mAZoneExclusionConstraints)}")
    
    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)
    return len(AZoneExclusionConstraints)
