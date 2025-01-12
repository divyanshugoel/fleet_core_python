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
    agentZoneMapConstraints = []
    for zoneName in self.mZoneDict:
        zoneData = self.mZoneDict[zoneName]
        
        # only add constraints if this zone can have more than two agents
        if len(zoneData["agents"]) < 1:
            continue
        
        alreadyInZoneCount = {}
        tempAgentZoneMapConstraints = []
        for agent, zoneIndex in zip(zoneData["agents"], zoneData["indices"]):
            # Map the agent's zone nodes with its zone decision variable
            path = self.mShortestPathsNames[agent]
            agentZoneNodes = set(path).intersection(zoneData["listOfNodeNames"])
        
            tempRow = np.zeros([1, self.mNumDecisionVariables])
            for node in agentZoneNodes:
                tempRow[0][self.mAgentNodeIndexDict[agent, node]] = 1.0
                if self.mtAlreadyReserved(node, agent):
                    alreadyInZoneCount[agent] = True

            tempRow[0][zoneIndex] = -len(agentZoneNodes)
            tempAgentZoneMapConstraints.append(tempRow)
            
        # If more that one agents is already in the zone, do not add any constraints
        if len(alreadyInZoneCount.keys()) > 1:
            continue

        agentZoneMapConstraints.extend(tempAgentZoneMapConstraints) 
        tempRow = np.zeros([1, self.mNumDecisionVariables])
        tempRow[0][zoneData["indices"]] = 1
        occupancyConstraints.append(tempRow)

    if len(occupancyConstraints):
        self.mBCriticalZoneConstraints = np.vstack((np.ones([len(occupancyConstraints), 1]), np.zeros([len(agentZoneMapConstraints), 1])))
        allConstraints = occupancyConstraints + agentZoneMapConstraints
        self.mACriticalZoneConstraints = np.vstack(allConstraints)
    
    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Critical zone constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mACriticalZoneConstraints)}")
    
    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)
    return len(self.mACriticalZoneConstraints)
