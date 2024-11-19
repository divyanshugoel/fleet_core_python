# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
    
def mtBuildMyNOccupancyConstraints(self: 'mtConflictResolver'):
    """Build N-Occupancy constraints
    
    Returns:
        bool: True or False
    """
    tStart = time()
    ANOccupancyConstraints = []
    BNOccupancyConstraints = []
    for zoneName, zoneData in self.mZoneDict.items():
        capacity = zoneData["capacity"]
        if len(zoneData["agents"]) < capacity:
            continue
        zoneNodes = list(zoneData["listOfNodeNames"])

        # Find the agents that have already reserved nodes in the zone.
        agentsAlreadyReserved = []
        # Find the agents that can potentially reserve nodes in the zone.
        agentsCanReserve = []
        for idx in zoneData["agents"]:
            agentPath = self.mShortestPathsNames[idx]
            for i in range(self.mBPathHistoryLower[idx][0]):
                if agentPath[i] in zoneNodes:
                    agentsAlreadyReserved.append(idx)
                    break
            if len(agentsAlreadyReserved) == 0 or agentsAlreadyReserved[-1] != idx:
                agentsCanReserve.append(idx)
        numAgentsCanReserve = capacity - len(agentsAlreadyReserved)
        if numAgentsCanReserve < 0:
            numAgentsCanReserve = 0
        constr = self.mNumDecisionVariables * [0]
        for idx in agentsCanReserve:
            # Find the entry node for this agent into the zone.
            for nodeName in self.mShortestPathsNames[idx]:
                if nodeName in zoneNodes:
                    constr[self.mAgentNodeIndexDict[idx, nodeName]] = 1
                    break
        ANOccupancyConstraints.append(constr)
        BNOccupancyConstraints.append(numAgentsCanReserve)
        
    self.mANOccupancyConstraints = np.array(ANOccupancyConstraints)
    self.mBNOccupancyConstraints = np.array(BNOccupancyConstraints).reshape(-1, 1)

    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"My N-Occupancy zone constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mANOccupancyConstraints)}")
    
    return len(ANOccupancyConstraints)

