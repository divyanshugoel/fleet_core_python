# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
    
def mtBuildCriticalZoneConstraints(self: 'mtConflictResolver'):
    """Build critical zone constraints

    Returns:
        bool: True or False
    """
    tStart = time()

    occupancyConstraints = []
    zoneCapacity = []
    for zoneName in self.mZoneDict:
        zoneData = self.mZoneDict[zoneName]
        
        capacity = zoneData["zoneCapacity"] - len(zoneData["allocatedAgents"])        
        tempRow = np.zeros(self.mNumDecisionVariables)                
        for agent in zoneData["unallocatedAgents"]:
            path = self.mShortestPathsNames[agent]
            node = next((element for element in path if element in zoneData["listOfNodeNames"]), None)
            if node != None:
                tempRow[self.mAgentNodeIndexDict[agent, node]] = 1
          
        occupancyConstraints.append(tempRow)
        zoneCapacity.append(max(0,capacity))

    if len(occupancyConstraints):
        self.mACriticalZoneConstraints = np.vstack(occupancyConstraints)
        np_array = np.array(zoneCapacity)
        self.mBCriticalZoneConstraints = np_array.reshape(-1,1)  
    
    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Critical zone constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mACriticalZoneConstraints)}")

    return len(self.mACriticalZoneConstraints)